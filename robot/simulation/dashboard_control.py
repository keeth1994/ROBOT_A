
import math

import mujoco
import numpy as np

from dashboard.robot_dashboard.walking import JOINTS, Walking
from robot.gait import rocker_targets
from robot.navigation.camera_calibration import servo_to_cradle_deg
from robot.navigation.controller import Navigation


class DashboardControl:
    def __init__(self, robot):
        self.robot = robot
        self.walking = Walking(
            crest_position=(robot.course or {}).get("crest_position", "first")
        )
        self.ramp_completed = False
        self.corridor_completed = False
        self.search_report = None
        self.session = 1
        self.started = float(robot.d.time)
        self.elapsed = self.gait_time = 0.0
        self.next_frame = self.next_update = self.started
        self.sequence = 0
        self.camera_frame = None
        self.adjustment = {"ready": 0}
        self.target = robot.command_target.copy()
        self.imu = Navigation()
        self.renderer = mujoco.Renderer(robot.m, height=240, width=320)
        self.options = mujoco.MjvOption()
        self.options.geomgroup[3] = 0
        self.options.sitegroup[:] = 0
        self.options.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = False
        self.start_profile("course" if robot.course else "walk")
        self.camera_angle = self.walking.camera_target(self.started)
        if self.camera_angle is None:
            self.camera_angle = self.walking.camera_settings["forward_servo_deg"]
        angle = math.radians(
            servo_to_cradle_deg(self.camera_angle, self.walking.camera_settings)
        )
        for name, ratio in [
            ("camera_cradle", 1),
            ("camera_input", -0.5),
            ("upper_rocker", -0.5),
            ("camera_link", 0.5),
        ]:
            robot.d.qpos[robot.m.joint(name).qposadr[0]] = angle * ratio
        mujoco.mj_forward(robot.m, robot.d)

    def start_profile(self, profile):
        self.session += 1
        self.started = float(self.robot.d.time)
        self.elapsed = self.gait_time = 0.0
        self.imu = Navigation()
        self.settings = self.walking.start_settings(profile)
        self.settings.update(
            corridor=profile in ("corridor", "corridor_search"),
            search=profile == "corridor_search",
        )
        self.walking.begin(self.status(), self.session, self.started, profile)
        self.adjustment = {"ready": 0}
        self.target = np.tile([0.0, self.settings["pitch_stance"]], 4)

    def status(self):
        robot = self.robot
        distances = [
            float(robot.d.sensor(name).data[0]) for name in ("ir_left", "ir_right")
        ]
        volts = [
            100 if distance < 0.04 or distance > 0.30 else min(3300, 120 / distance)
            for distance in distances
        ]
        result = dict(
            servoReady=True,
            faulted=False,
            motionProtocol=2,
            externalActive=True,
            motionSession=self.session,
            orientationValid=self.imu.initialized,
            imuAgeMs=0,
            orientation=[self.imu.roll, self.imu.pitch, self.imu.heading],
            irMillivolts=volts,
            irAgeMs=0,
            joints=[dict(name=name, channel=i) for i, name in enumerate(JOINTS)],
        )
        if hasattr(self, "camera_angle"):
            desired = math.radians(
                servo_to_cradle_deg(self.camera_angle, self.walking.camera_settings)
            )
            moving = abs(robot.d.qpos[robot.camera_qa] - desired) > math.radians(2)
            result["cameraPitch"] = dict(angle=self.camera_angle, moving=moving)
        return result

    def step(self, walk):
        robot = self.robot
        now = float(robot.d.time)
        self.imu.imu(
            now - self.started,
            robot.d.sensor("imu_acceleration").data,
            robot.d.sensor("imu_angular_velocity").data,
        )
        if now - self.started <= 2:
            self.imu.heading = 0.0
        if now >= self.next_frame:
            self.renderer.update_scene(
                robot.d, camera="project_camera", scene_option=self.options
            )
            self.sequence += 1
            self.camera_frame = (self.sequence, now, self.renderer.render().copy())
            self.next_frame = now + 0.1
        if now >= self.next_update and self.walking.active:
            self.walking.last_confirmed_frame = now
            self.adjustment = self.walking.frame(self.status(), now, self.camera_frame)
            self.advance_course()
            if self.walking.crest_sequence and self.walking.crest_sequence.requested:
                params, self.settings = self.walking.transition_settings()
                self.session += 1
                self.walking.resume_gait(self.session, now, params)
                self.elapsed = self.gait_time = 0.0
                self.started = now
                self.imu = Navigation()
                self.adjustment["ready"] = 0
            self.next_update = now + 0.05
        requested = self.walking.camera_target(now)
        if requested is not None:
            self.camera_angle = requested
        if (
            walk
            and self.walking.active
            and self.adjustment.get("ready")
            and now - self.started >= 2
        ):
            dt = robot.m.opt.timestep
            self.elapsed += dt
            self.gait_time += dt * self.adjustment["speed"]
            heading = (
                self.adjustment["heading"]
                + self.imu.heading
                - self.adjustment["heading_reference"]
            )
            self.target = rocker_targets(
                self.settings,
                self.elapsed,
                self.gait_time,
                heading,
                self.adjustment["lateral"],
                robot.joint_ranges,
                self.adjustment.get("forward", 1),
            )
        camera = math.radians(
            servo_to_cradle_deg(self.camera_angle, self.walking.camera_settings)
        )
        robot.step_targets(self.target, camera_target=camera)

    def advance_course(self):
        if self.walking.active:
            return
        navigation = self.walking.navigation
        if self.walking.profile == "course" and navigation.ramp_finished:
            self.ramp_completed = True
            if self.robot.find_corridor:
                self.start_profile("corridor_search")
        elif self.walking.profile == "corridor_search":
            self.search_report = navigation.report()
            if navigation.succeeded and self.robot.find_corridor:
                self.start_profile("corridor")
                self.walking.navigation.finish_on_missing_walls = True
        elif self.walking.profile == "corridor":
            self.corridor_completed = navigation.exit_complete

    def close(self):
        self.renderer.close()
