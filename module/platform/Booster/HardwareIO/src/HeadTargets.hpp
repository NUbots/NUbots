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
#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <booster/idl/b1/LowCmd.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <cmath>
#include <vector>

#include "message/actuation/Limbs.hpp"
#include "message/booster/BoosterLowCmd.hpp"

#include "utility/input/ServoID.hpp"

namespace module::platform::Booster {

    constexpr double FIRMWARE_PITCH_MAX = 1.0;    // RotateHead RPC
    constexpr double SERIAL_PITCH_MAX   = 0.855;  // K1 head joint upper limit

    // Override only requested axes. The caller supplies the measured or packet position for each other axis.
    inline bool apply_head_target(const message::actuation::Head& head, Eigen::Vector2d& angles, double pitch_max) {
        using utility::input::ServoID;
        const auto yaw       = head.servos.find(ServoID::HEAD_YAW);
        const auto pitch     = head.servos.find(ServoID::HEAD_PITCH);
        const bool has_yaw   = yaw != head.servos.end() && std::isfinite(yaw->second.position);
        const bool has_pitch = pitch != head.servos.end() && std::isfinite(pitch->second.position);
        if (has_yaw) {
            angles.x() = std::clamp(double(yaw->second.position), -0.785, 0.785);
        }
        if (has_pitch) {
            angles.y() = std::clamp(double(pitch->second.position), -0.3, pitch_max);
        }
        return has_yaw || has_pitch;
    }

    // Only the producer of a whole-body packet can delegate its head joints. Keep every PD gain and
    // all non-head motors exactly as supplied (in particular during a kick or get-up).
    inline void apply_serial_head_target(const message::booster::BoosterLowCmd& cmd,
                                         const message::actuation::Head& head,
                                         std::vector<booster_interface::msg::MotorCmd>& motors) {
        using booster::robot::b1::JointIndexK1;
        constexpr auto yaw_index   = static_cast<std::size_t>(JointIndexK1::kHeadYaw);
        constexpr auto pitch_index = static_cast<std::size_t>(JointIndexK1::kHeadPitch);
        if (!cmd.use_head_task || cmd.cmd_type != message::booster::BoosterLowCmd::CmdType::SERIAL
            || motors.size() <= std::max(yaw_index, pitch_index)) {
            return;
        }
        auto& yaw   = motors[yaw_index];
        auto& pitch = motors[pitch_index];
        Eigen::Vector2d target(yaw.q(), pitch.q());
        if (apply_head_target(head, target, SERIAL_PITCH_MAX)) {
            yaw.q(static_cast<float>(target.x()));
            pitch.q(static_cast<float>(target.y()));
        }
    }
}  // namespace module::platform::Booster
