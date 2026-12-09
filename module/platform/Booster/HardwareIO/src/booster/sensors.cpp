/*
 * MIT License
 *
 * Copyright (c) 2026 NUbots
 *
 * This file is part of the NUbots codebase.
 * See https://github.com/NUbots/NUbots for further info.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <booster/robot/b1/b1_api_const.hpp>

#include "HardwareIO.hpp"

#include "message/platform/RawSensors.hpp"

namespace module::platform::Booster {

    namespace b1_booster = ::booster::robot::b1;
    using message::platform::RawSensors;

    void HardwareIO::battery_handler(const void* msg) {
        const auto* bat_msg = static_cast<const booster_interface::msg::BatteryState*>(msg);
        std::lock_guard<std::mutex> lock(battery_mutex);
        battery.soc     = bat_msg->soc();
        battery.voltage = bat_msg->voltage();
        battery.current = bat_msg->current();
    }

    void HardwareIO::button_event_handler(const void* msg) {
        const auto* btn_msg = static_cast<const booster_interface::msg::ButtonEventMsg*>(msg);
        const bool pressed  = (btn_msg->event() == booster_interface::msg::PRESS_DOWN
                              || btn_msg->event() == booster_interface::msg::LONG_PRESS_START
                              || btn_msg->event() == booster_interface::msg::LONG_PRESS_HOLD);

        std::lock_guard<std::mutex> lock(buttons_mutex);
        switch (btn_msg->button()) {
            case 0: buttons.left = pressed; break;
            case 1: buttons.middle = pressed; break;
            case 2: buttons.right = pressed; break;
            default: break;
        }
    }

    void HardwareIO::fill_servo(RawSensors::Servo& servo, const booster_interface::msg::MotorState& motor) {
        servo.torque_enabled       = (motor.mode() != 0);
        servo.present_position     = motor.q();
        servo.present_velocity     = motor.dq();
        servo.present_acceleration = motor.ddq();
        servo.present_torque       = motor.tau_est();
        servo.temperature          = static_cast<float>(motor.temperature());
        servo.packet_loss          = motor.lost();
        servo.error                = motor.reserve()[0];
        servo.comm_freq            = motor.reserve()[1];
    }

    void HardwareIO::low_state_handler(const void* msg) {
        const auto* low_msg = static_cast<const booster_interface::msg::LowState*>(msg);

        auto sensors       = std::make_unique<RawSensors>();
        sensors->timestamp = NUClear::clock::now();

        // IMU
        const auto& imu            = low_msg->imu_state();
        sensors->accelerometer.x() = imu.acc()[0];
        sensors->accelerometer.y() = imu.acc()[1];
        sensors->accelerometer.z() = imu.acc()[2];
        sensors->gyroscope.x()     = imu.gyro()[0];
        sensors->gyroscope.y()     = imu.gyro()[1];
        sensors->gyroscope.z()     = imu.gyro()[2];
        sensors->imu_rpy.x()       = imu.rpy()[0];
        sensors->imu_rpy.y()       = imu.rpy()[1];
        sensors->imu_rpy.z()       = imu.rpy()[2];

        // Read joint-space feedback from the serial chain (the SDK converts the parallel ankle
        // mechanism for us). Indices match the JointIndex enum directly; the ankles occupy the
        // slots the enum labels kCrank{Up,Down}{Left,Right}.
        const auto& serial = low_msg->motor_state_serial();

        auto fill_serial = [&](RawSensors::Servo& servo, b1_booster::JointIndexK1 idx) {
            auto i = static_cast<size_t>(idx);
            if (i < serial.size()) {
                fill_servo(servo, serial[i]);
            }
        };

        fill_serial(sensors->servo.head_pan, b1_booster::JointIndexK1::kHeadYaw);
        fill_serial(sensors->servo.head_tilt, b1_booster::JointIndexK1::kHeadPitch);
        fill_serial(sensors->servo.l_shoulder_pitch, b1_booster::JointIndexK1::kLeftShoulderPitch);
        fill_serial(sensors->servo.l_shoulder_roll, b1_booster::JointIndexK1::kLeftShoulderRoll);
        fill_serial(sensors->servo.l_elbow, b1_booster::JointIndexK1::kLeftElbowPitch);
        fill_serial(sensors->servo.l_elbow_yaw, b1_booster::JointIndexK1::kLeftElbowYaw);
        fill_serial(sensors->servo.r_shoulder_pitch, b1_booster::JointIndexK1::kRightShoulderPitch);
        fill_serial(sensors->servo.r_shoulder_roll, b1_booster::JointIndexK1::kRightShoulderRoll);
        fill_serial(sensors->servo.r_elbow, b1_booster::JointIndexK1::kRightElbowPitch);
        fill_serial(sensors->servo.r_elbow_yaw, b1_booster::JointIndexK1::kRightElbowYaw);

        fill_serial(sensors->servo.l_hip_pitch, b1_booster::JointIndexK1::kLeftHipPitch);
        fill_serial(sensors->servo.l_hip_roll, b1_booster::JointIndexK1::kLeftHipRoll);
        fill_serial(sensors->servo.l_hip_yaw, b1_booster::JointIndexK1::kLeftHipYaw);
        fill_serial(sensors->servo.l_knee, b1_booster::JointIndexK1::kLeftKneePitch);
        fill_serial(sensors->servo.l_ankle_pitch, b1_booster::JointIndexK1::kCrankUpLeft);   // L ankle pitch
        fill_serial(sensors->servo.l_ankle_roll, b1_booster::JointIndexK1::kCrankDownLeft);  // L ankle roll
        fill_serial(sensors->servo.r_hip_pitch, b1_booster::JointIndexK1::kRightHipPitch);
        fill_serial(sensors->servo.r_hip_roll, b1_booster::JointIndexK1::kRightHipRoll);
        fill_serial(sensors->servo.r_hip_yaw, b1_booster::JointIndexK1::kRightHipYaw);
        fill_serial(sensors->servo.r_knee, b1_booster::JointIndexK1::kRightKneePitch);
        fill_serial(sensors->servo.r_ankle_pitch, b1_booster::JointIndexK1::kCrankUpRight);   // R ankle pitch
        fill_serial(sensors->servo.r_ankle_roll, b1_booster::JointIndexK1::kCrankDownRight);  // R ankle roll

        // Battery SoC, voltage and current (updated by battery_handler)
        {
            std::lock_guard<std::mutex> lock(battery_mutex);
            sensors->battery = battery;
        }

        // Buttons (updated by button_event_handler)
        {
            std::lock_guard<std::mutex> lock(buttons_mutex);
            sensors->buttons.left   = buttons.left;
            sensors->buttons.middle = buttons.middle;
            sensors->buttons.right  = buttons.right;
        }

        emit(std::move(sensors));
    }

}  // namespace module::platform::Booster
