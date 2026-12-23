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
#ifndef UTILITY_ACTUATION_K1JOINTS_HPP
#define UTILITY_ACTUATION_K1JOINTS_HPP

#include <array>
#include <cstddef>
#include <nuclear>

#include "message/actuation/ServoCommand.hpp"

#include "utility/input/ServoID.hpp"

namespace utility::actuation::k1 {

    using utility::input::ServoID;

    /// @brief Number of joints in the Booster K1's low-level command and state
    constexpr std::size_t JOINT_COUNT = ServoID::NUMBER_OF_SERVOS;

    /**
     * @brief The servo at each index of the Booster SDK's serial joint order (JointIndexK1): head x2, left arm x4,
     * right arm x4, left leg x6, right leg x6. The ankle pitch/roll
     * occupy the slots the SDK labels kCrank{Up,Down}{Left,Right}.
     */
    constexpr std::array<ServoID::Value, JOINT_COUNT> SDK_ORDER = {
        ServoID::HEAD_YAW,         ServoID::HEAD_PITCH,                                                 //
        ServoID::L_SHOULDER_PITCH, ServoID::L_SHOULDER_ROLL, ServoID::L_ELBOW,   ServoID::L_ELBOW_YAW,  //
        ServoID::R_SHOULDER_PITCH, ServoID::R_SHOULDER_ROLL, ServoID::R_ELBOW,   ServoID::R_ELBOW_YAW,  //
        ServoID::L_HIP_PITCH,      ServoID::L_HIP_ROLL,      ServoID::L_HIP_YAW, ServoID::L_KNEE,       //
        ServoID::L_ANKLE_PITCH,    ServoID::L_ANKLE_ROLL,                                               //
        ServoID::R_HIP_PITCH,      ServoID::R_HIP_ROLL,      ServoID::R_HIP_YAW, ServoID::R_KNEE,       //
        ServoID::R_ANKLE_PITCH,    ServoID::R_ANKLE_ROLL,                                               //
    };

    /// @brief Whether the servo is one of the head's
    constexpr bool is_head(ServoID::Value id) {
        return id == ServoID::HEAD_YAW || id == ServoID::HEAD_PITCH;
    }

    /**
     * @brief Fill a servo group task (e.g. message::actuation::Body or Limbs) from per-joint arrays in SDK serial
     * order. Joints the group does not contain are skipped, as decided by @p contains.
     *
     * @param group     the servo group task to fill
     * @param time      when the servos should reach their targets
     * @param q         target position of each joint (rad), SDK serial order
     * @param kp        proportional gain of each joint, SDK serial order
     * @param kd        derivative gain of each joint, SDK serial order
     * @param contains  which servos belong to the group
     */
    template <typename Group, typename Q, typename Kp, typename Kd, typename Contains>
    void fill_group(Group& group,
                    const NUClear::clock::time_point& time,
                    const Q& q,
                    const Kp& kp,
                    const Kd& kd,
                    Contains&& contains) {
        for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
            const ServoID::Value id = SDK_ORDER[j];
            if (contains(id)) {
                group.servos[id] = message::actuation::ServoCommand(
                    time,
                    static_cast<float>(q[j]),
                    message::actuation::ServoState(static_cast<float>(kp[j]), 100.0f, static_cast<float>(kd[j])));
            }
        }
    }

}  // namespace utility::actuation::k1

#endif  // UTILITY_ACTUATION_K1JOINTS_HPP
