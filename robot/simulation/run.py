"""Run the robot simulation."""

import argparse, json, math, time
import tomllib
from pathlib import Path
import numpy as np
import mujoco
from robot.paths import ROOT
from robot import servo_properties
from robot.simulation.progress import CourseProgress, foot_geometries

LEGS = ["FL", "RL", "FR", "RR"]


def load_gait_parameters(path=None):
    """Load gait settings from TOML or JSON."""
    path = Path(path) if path is not None else ROOT / "reference/b91_gait.toml"
    if path.suffix == ".toml":
        with path.open("rb") as stream:
            return tomllib.load(stream)
    return json.loads(path.read_text())


class Robot:
    def __init__(self, params=None, ramp=False, model_path=None, find_corridor=False):
        self.dashboard_control = None
        self.find_corridor = find_corridor
        self.p = load_gait_parameters() | (params or {})
        self.m = mujoco.MjModel.from_xml_path(
            str(model_path or ROOT / "models" / ("robot_b10_course.xml" if ramp else "robot_b10.xml"))
        )
        self.d = mujoco.MjData(self.m)
        cfg = json.loads((ROOT / "reference/b10_kinematics.json").read_text())
        self.revision = cfg["cad_revision"]
        self.camera_qa = self.m.joint("camera_cradle").qposadr[0]
        self.camera_da = self.m.joint("camera_cradle").dofadr[0]
        self.camera_actuator = self.m.actuator("camera_tilt").id
        self.camera_limit = cfg["servos"]["Parallax"]["stall_Nm"] / 2
        self.camera_speed = math.radians(cfg["servos"]["Parallax"]["free_speed_deg_s"] * 2)
        self.names = [l + "_" + s for l in LEGS for s in ["yaw", "pitch"]]
        js = [self.m.joint(n).id for n in self.names]
        self.qa = self.m.jnt_qposadr[js]
        self.da = self.m.jnt_dofadr[js]
        self.joint_ranges = self.m.jnt_range[js].copy()
        self.course = (
            json.loads((ROOT / "reference/b91_course.json").read_text()) if ramp else None
        )
        self.ai = [self.m.actuator(n).id for n in self.names]
        ratings = np.array([servo_properties(cfg, n) for n in self.names])
        self.limit = ratings[:, 0]
        self.speed = np.radians(ratings[:, 1])
        if not np.allclose(
            self.m.actuator_ctrlrange[self.ai],
            np.column_stack((-self.limit, self.limit)),
            rtol=1e-8,
            atol=1e-10,
        ):
            raise ValueError(
                "Hardware torque limits differ from XML; run python robot.py build"
            )
        self.command_period = 1 / cfg["servo_command_hz"]
        self.m.geom_friction[:, 0] = self.p.get("friction", 0.8)
        self.target = np.zeros(8)
        self.torque = np.zeros(8)
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        if self.course:
            self.d.qpos[:2] = self.course.get("start_xy_m", [0, 0])
        self.d.qpos[self.qa[1::2]] = self.p["pitch_stance"]
        mujoco.mj_forward(self.m, self.d)
        self.target = np.tile([0.0, self.p["pitch_stance"]], 4)
        self.command_target = self.target.copy()
        self.torque.fill(0)
        self.next_command_time = 0.0
        self.next_ir_time = 0.0
        self.ir_distances_m = np.full(2, np.nan)
        self._sample_ir()
        from robot.simulation.dashboard_control import DashboardControl
        if self.dashboard_control:
            self.dashboard_control.close()
        self.dashboard_control = DashboardControl(self)

    def close(self):
        if self.dashboard_control:
            self.dashboard_control.close()
            self.dashboard_control = None

    def step(self, walk=True):
        self.dashboard_control.step(walk)

    def step_targets(self, target, *, camera_target=None):
        self.target = np.asarray(target, dtype=float).copy()
        p = self.p
        if self.target.shape != (8,) or not np.isfinite(self.target).all():
            raise ValueError("Expected eight finite joint targets")
        self.target = np.clip(self.target, self.joint_ranges[:, 0], self.joint_ranges[:, 1])
        if self.d.time + 1e-10 >= self.next_command_time:
            self.command_target = self.target.copy()
            self.next_command_time += self.command_period
        v = self.d.qvel[self.da]
        req = p["kp"] * (self.command_target - self.d.qpos[self.qa]) - p["kd"] * v
        available = self.limit.copy()
        motoring = req * v > 0
        available[motoring] *= np.maximum(
            0, 1 - np.abs(v[motoring]) / self.speed[motoring]
        )
        self.torque = np.clip(req, -available, available)
        self.d.ctrl[self.ai] = self.torque
        if camera_target is None:
            camera_target = 0
        velocity = self.d.qvel[self.camera_da]
        # Apply camera servo damping through the joint.
        requested = 2.3 * (camera_target - self.d.qpos[self.camera_qa])
        available_camera = self.camera_limit
        if requested * velocity > 0:
            available_camera *= max(0, 1 - abs(velocity) / self.camera_speed)
        self.d.ctrl[self.camera_actuator] = np.clip(requested, -available_camera, available_camera)
        mujoco.mj_step(self.m, self.d)
        self._sample_ir()

    def _sample_ir(self):
        if self.d.time + 1e-10 >= self.next_ir_time:
            # IR range: 4–30 cm. Sample every 16.5 ms.
            raw = np.array(
                [self.d.sensor(n).data[0] for n in ["ir_left", "ir_right"]]
            )
            self.ir_distances_m = np.where((raw >= 0.04) & (raw <= 0.30), raw, np.nan)
            self.next_ir_time += 0.0165

    def tilt(self):
        return math.degrees(
            math.acos(
                np.clip(
                    self.d.xmat[self.m.body("platform").id].reshape(3, 3)[2, 2], -1, 1
                )
            )
        )


def evaluate(p=None, seconds=15, walk=True, ramp=False, initial_y_m=0.0, initial_yaw_rad=0.0,
             observer=None, find_corridor=False):
    if not math.isfinite(seconds) or seconds <= 2:
        raise ValueError("Evaluation duration must exceed the 2-second settling period")
    if find_corridor and (not ramp or not walk):
        raise ValueError('Corridor search needs a ramp course and walking enabled.')
    terrain = json.loads((ROOT / "reference/b91_course.json").read_text())
    surfaces = terrain.get("surface_geoms", terrain["required_surfaces"])
    obstacles = terrain["obstacle_geoms"]
    r = Robot(p, ramp, find_corridor=find_corridor)
    try:
        if initial_y_m or initial_yaw_rad:
            r.d.qpos[1] += initial_y_m
            r.d.qpos[3:7] = [math.cos(initial_yaw_rad / 2), 0, 0, math.sin(initial_yaw_rad / 2)]
            mujoco.mj_forward(r.m, r.d)
        progress = CourseProgress(r.m, terrain) if ramp else None
        feet = foot_geometries(r.m)
        start = None
        tilt = 0
        sat = 0
        n = 0
        bad = 0
        rampcontact = False
        corridor_collision = False
        wall_ids = {i for i in range(r.m.ngeom) if (r.m.geom(i).name or '').startswith('corridor_wall')}
        while r.d.time < seconds:
            r.step(walk)
            if r.d.time >= 2:
                if start is None:
                    start = r.d.qpos[:3].copy()
                tilt = max(tilt, r.tilt())
                sat += int(np.count_nonzero(np.abs(r.torque) > 0.95 * r.limit))
                n += 1
                if progress and progress.completed_at is None and not r.dashboard_control.ramp_completed:
                    progress.update(r.d, r.tilt())
                for c in r.d.contact:
                    if find_corridor and (c.geom1 in wall_ids or c.geom2 in wall_ids):
                        corridor_collision = True
                    names = [
                        mujoco.mj_id2name(r.m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
                        for g in [c.geom1, c.geom2]
                    ]
                    if any(x in surfaces for x in names):
                        rampcontact = True
                    if any(x in (["floor"] + obstacles) for x in names) and not any(
                        int(g) in feet for g in (c.geom1, c.geom2)
                    ):
                        bad += 1
                        break
            if not np.isfinite(r.d.qpos).all():
                raise RuntimeError("Non-finite physics state")
            if observer:
                observer(r, progress)
            if r.dashboard_control and not r.dashboard_control.walking.active:
                break
            if find_corridor and r.tilt() > 45:
                break
            if progress and progress.completed_at is not None and not find_corridor:
                break
        delta = r.d.qpos[:3] - start
        result = dict(
            revision=r.revision,
            parameters=r.p,
            duration_s=float(r.d.time),
            requested_duration_s=seconds,
            initial_y_m=initial_y_m,
            initial_yaw_rad=initial_yaw_rad,
            walk=walk,
            ramp=ramp,
            forward_m=float(delta[0]),
            sideways_m=float(delta[1]),
            final_height_m=float(r.d.qpos[2]),
            max_tilt_deg=tilt,
            fallen=bool(tilt > 45),
            nonfoot_ground_fraction=bad / max(n, 1),
            stall_saturation_fraction=sat / max(8 * n, 1),
            ramp_contact=rampcontact,
            total_mass_kg=float(sum(r.m.body_mass)),
            torque_limits_Nm=r.limit.tolist(),
            warnings=int(sum(w.number for w in r.d.warning)),
            feedback_source="Dashboard controller with simulated camera, IMU and IR",
            navigation=(r.dashboard_control.walking.navigation.report()
                        if r.dashboard_control.walking.navigation else None),
        )
        if progress:
            result.update(progress.report())
        control = r.dashboard_control
        result['controller_stop_reason'] = control.walking.message
        result['ramp_completed'] = control.ramp_completed
        if find_corridor:
            result['corridor_search'] = (control.search_report or
                                         (control.walking.navigation.report()
                                          if control.walking.profile == 'corridor_search' else None))
            result['corridor_found'] = bool(control.search_report and control.search_report['succeeded'])
            result['corridor_completed'] = control.corridor_completed
            result['corridor_collision'] = corridor_collision
            result['final_position_m'] = r.d.qpos[:3].tolist()
        return result
    finally:
        r.close()


def main():
    ap = argparse.ArgumentParser(epilog="For the IR corridor, run: python robot.py walk --corridor")
    ap.add_argument("--test", action="store_true")
    ap.add_argument("--hold", action="store_true")
    ap.add_argument("--ramp", action="store_true")
    ap.add_argument('--find-corridor', action='store_true',
                    help='Continue after the ramp, search for the corridor and walk through it')
    ap.add_argument("--seconds", type=float, help="duration (default: 650 with search, 240 on ramp, 20 on flat)")
    ap.add_argument('--speed', type=float, default=1.0,
                    help='Viewer speed multiplier (default: 1; use 2 for twice real time)')
    ap.add_argument("--render")
    ap.add_argument(
        "--sensors", action="store_true",
        help="show the onboard camera and ideal accelerometer/gyroscope readings",
    )
    ap.add_argument("--video", help="save a headless MP4 evaluation at 2x playback speed")
    ap.add_argument("--params")
    args = ap.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0:
        ap.error('--speed must be a positive number')
    if args.video and args.render:
        ap.error("Choose either --video or --render")
    if args.sensors and (args.test or args.video or args.render):
        ap.error("--sensors requires the interactive simulation")
    if args.find_corridor and (not args.ramp or args.hold or args.render):
        ap.error('--find-corridor needs --ramp and walking enabled')
    if args.seconds is None:
        args.seconds = 650 if args.find_corridor else 240 if args.ramp else 20
    try:
        p = load_gait_parameters(args.params)
    except (OSError, ValueError) as error:
        ap.error(str(error))
    if args.test or args.video:
        recording = None
        if args.video:
            from robot.simulation.recording import Recording
            recording = Recording(Path(args.video))
        try:
            result = evaluate(p, args.seconds, not args.hold, args.ramp, observer=recording,
                              find_corridor=args.find_corridor)
        finally:
            if recording:
                recording.close()
        name = "b10_" + ('ramp_to_corridor' if args.find_corridor else
                         "ramp" if args.ramp else "hold" if args.hold else "walk")
        (ROOT / "results").mkdir(exist_ok=True)
        (ROOT / "results" / f"{name}.json").write_text(json.dumps(result, indent=2))
        print(f"Simulation finished at {result['duration_s']:.1f}s. Fallen: {result['fallen']}. Warnings: {result['warnings']}.")
        print(f"Results: results/{name}.json")
        if args.ramp and not args.hold and not result["ramp_completed"]:
            raise SystemExit(1)
        if args.find_corridor and not result['corridor_completed']:
            raise SystemExit(1)
        return
    r = Robot(p, args.ramp, find_corridor=args.find_corridor)
    course = json.loads((ROOT / "reference/b91_course.json").read_text())
    progress = CourseProgress(r.m, course) if args.ramp else None
    if args.render:
        from PIL import Image

        for _ in range(1000):
            r.step(False)
        renderer = mujoco.Renderer(r.m, height=900, width=1280)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = r.d.qpos[:3]
        cam.distance = 0.6
        cam.azimuth = 135
        cam.elevation = -25
        opt = mujoco.MjvOption()
        opt.geomgroup[3] = 0
        renderer.update_scene(r.d, camera=cam, scene_option=opt)
        Path(args.render).parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(renderer.render()).save(args.render)
        renderer.close()
        r.close()
        return
    from mujoco import viewer

    with viewer.launch_passive(r.m, r.d) as v:
        v.cam.lookat[:] = course["camera_lookat"] if args.ramp else [0, 0, 0.08]
        v.cam.distance = course["camera_distance"] if args.ramp else 0.65
        v.cam.azimuth = 100 if args.ramp else 135
        v.cam.elevation = -38
        v.opt.geomgroup[3] = 0
        sensors = None
        try:
            if args.sensors:
                from robot.simulation.sensors import SensorOverlay

                sensors = SensorOverlay(r, v)
            started = time.perf_counter()
            next_frame = 0.0
            while v.is_running():
                t = time.perf_counter()
                finished = not r.dashboard_control.walking.active
                advancing = r.d.time < args.seconds and not finished
                if advancing:
                    r.step(not args.hold)
                    if progress and progress.completed_at is None and not r.dashboard_control.ramp_completed:
                        progress.update(r.d, r.tilt())
                if r.d.time >= next_frame or not advancing:
                    if not args.ramp:
                        v.cam.lookat[:2] = r.d.qpos[:2]
                    if sensors:
                        sensors.update(t)
                    v.sync()
                    # Change playback speed, not the physics timestep.
                    delay = r.d.time / args.speed - (time.perf_counter() - started)
                    time.sleep(max(0, delay) if advancing else 1 / 30)
                    next_frame = r.d.time + args.speed / 30
        finally:
            if sensors:
                sensors.close()
            r.close()


if __name__ == "__main__":
    main()
