/*
 * MIT License
 *
 * Copyright (c) 2009 NUbots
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
#include <chrono>
#include <string>
#include <vector>

#include "HardwareIO.hpp"

#include "utility/actuation/K1Joints.hpp"

namespace module::platform::Booster {

    namespace b1_booster = ::booster::robot::b1;
    using utility::actuation::k1::SDK_ORDER;
    using utility::input::ServoID;

    void HardwareIO::send_servo_targets() {
        // Wait until every servo has a target to send
        if (!std::all_of(SDK_ORDER.begin(), SDK_ORDER.end(), [&](const auto& id) {
                return servo_targets.targets[id].has_value();
            })) {
            return;
        }

        const auto now = NUClear::clock::now();

        booster_interface::msg::LowCmd low{};
        low.cmd_type(booster_interface::msg::SERIAL);
        std::vector<booster_interface::msg::MotorCmd> motors(SDK_ORDER.size());
        for (size_t joint = 0; joint < SDK_ORDER.size(); ++joint) {
            const ServoID::Value id = SDK_ORDER[joint];
            const auto& move        = *servo_targets.targets[id];
            const auto& target      = move.target;

            // Interpolate from the start of the movement to the target
            float position = target.position;
            if (move.start_time < now && now < target.time) {
                const double progress = std::chrono::duration<double>(now - move.start_time).count()
                                        / std::chrono::duration<double>(target.time - move.start_time).count();
                position = move.start_position + static_cast<float>(progress) * (target.position - move.start_position);
            }
            servo_targets.sent_positions[id] = position;

            // A servo with its torque off has no position control
            const bool enabled = target.torque > 0.0f;
            auto& motor        = motors[joint];
            motor.mode(1);
            motor.q(position);
            motor.dq(0.0f);
            motor.tau(0.0f);
            motor.kp(enabled ? target.gain : 0.0f);
            motor.kd(enabled ? target.kd : 0.0f);
            motor.weight(0.0f);
        }
        low.motor_cmd(std::move(motors));

        if (low_cmd_channel == nullptr || !low_cmd_channel->Write(&low)) {
            log<WARN>("Failed to write LowCmd to rt/joint_ctrl");
        }
    }

}  // namespace module::platform::Booster
