# contains all the PID and controller data

import math
import numpy as np


class BalanceController:

    def __init__(self):

        # Balance PID gains
        self.Kp = 15.0
        self.Ki = 0.0
        self.Kd = 1.0

        # Velocity PI gains
        self.Kp_v = 1.0
        self.Ki_v = 0.02

        # Setpoints
        self.velocity_setpoint = 0.0
        self.tilt_setpoint = 0.0

        # Integral states
        self.balance_integral = 0.0
        self.velocity_integral = 0.0

        # Limits
        self.max_torque = 2.0
        self.max_tilt = math.radians(50)


    def velocity_control(self, velocity, dt):

        error = self.velocity_setpoint - velocity

        self.velocity_integral += error * dt
        self.velocity_integral = np.clip(
            self.velocity_integral, -1.0, 1.0
        )

        output = (
            self.Kp_v * error
            + self.Ki_v * self.velocity_integral
        )

        return np.clip(
            -output, -self.max_tilt, self.max_tilt
        )


    def balance_control(self, tilt, tilt_rate, dt):

        error = self.tilt_setpoint - tilt

        self.balance_integral += error * dt
        self.balance_integral = np.clip(
            self.balance_integral, -1.0, 1.0
            # anti-windup
        )

        output = (
            self.Kp * error
            + self.Ki * self.balance_integral
            - self.Kd * tilt_rate
        )

        return np.clip(
            output, -self.max_torque, self.max_torque
        )

    # rewrite for easier understanding 
    def control_callback(self, model, data):

        dt = model.opt.timestep

        # Read IMU sensors
        quat = data.sensor("imu_quat").data
        gyro = data.sensor("imu_gyro").data
        velocity = data.sensor("imu_vel").data

        # Quaternion to X-axis tilt
        w, x, y, z = quat

        tilt = math.atan2(
            2 * (w*x + y*z),
            1 - 2 * (x*x + y*y)
        )

        tilt_rate = gyro[0]
        forward_velocity = velocity[1]

        # Outer velocity loop
        self.tilt_setpoint = self.velocity_control(
            forward_velocity, dt
        )

        # Inner balance loop
        torque = self.balance_control(
            tilt, tilt_rate, dt
        )

        # Apply motor torque
        data.actuator("robstride05_wheel_1").ctrl[0] = torque
        data.actuator("robstride05_wheel_2").ctrl[0] = -torque