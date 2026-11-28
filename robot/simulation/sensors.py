import math
import mujoco
from robot.navigation.debug import navigation_debug_image


class SensorOverlay:
    def __init__(self, robot, viewer):
        self.robot = robot
        self.viewer = viewer
        self.options = mujoco.MjvOption()
        self.options.geomgroup[3] = 0
        self.options.sitegroup[:] = 0
        self.options.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = False
        self.next_frame = 0.0

    def update(self, now):
        if now < self.next_frame:
            return
        self.next_frame = now + 1 / 15
        control = self.robot.dashboard_control
        navigation = control.walking.navigation
        if control.walking.profile == 'corridor_search':
            panel = navigation.debug_image()
        elif control.walking.profile == 'course':
            panel = navigation_debug_image(navigation.estimate, self.robot.d.time)
        else:
            control.renderer.update_scene(self.robot.d, camera="project_camera", scene_option=self.options)
            panel = control.renderer.render()
        self.viewer.set_images((mujoco.MjrRect(10, 10, panel.shape[1], panel.shape[0]), panel))
        acceleration = self.robot.d.sensor("imu_acceleration").data
        gyro = self.robot.d.sensor("imu_angular_velocity").data
        vector = lambda values: "  ".join(f"{v:+8.3f}" for v in values)
        labels = "Ideal IMU (local X Y Z)\nAcceleration (m/s^2)\nGyroscope (rad/s)"
        values = f"t = {self.robot.d.time:.2f} s\n{vector(acceleration)}\n{vector(gyro)}"
        labels += "\nLeft IR (cm)\nRight IR (cm)"
        values += "\n" + "\n".join(
            f"{distance * 100:.1f}" if math.isfinite(distance) else "out of range"
            for distance in self.robot.ir_distances_m
        )
        if navigation:
            n = navigation.estimate
            labels += "\nEstimated heading (deg)\nEstimated lateral (mm)\nCamera age (s)"
            seen = control.camera_frame[1] if control.camera_frame else None
            age = self.robot.d.time - seen if seen is not None else float('inf')
            values += f"\n{math.degrees(n.heading):+.2f}\n{n.lateral * 1000:+.1f}\n{age:.2f}"
            labels += "\nNavigation status"
            values += "\n" + control.walking.message
        self.viewer.set_texts((
            mujoco.mjtFontScale.mjFONTSCALE_100,
            mujoco.mjtGridPos.mjGRID_TOPRIGHT,
            labels,
            values,
        ))

    def close(self):
        pass
