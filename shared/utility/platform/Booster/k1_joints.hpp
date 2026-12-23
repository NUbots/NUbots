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
#ifndef UTILITY_PLATFORM_BOOSTER_K1_JOINTS_HPP
#define UTILITY_PLATFORM_BOOSTER_K1_JOINTS_HPP

#include <array>
#include <cstddef>

#include "message/input/Sensors.hpp"

#include "utility/input/ServoID.hpp"

namespace utility::platform::Booster::k1 {

    using utility::input::ServoID;

    /// @brief Number of joints the K1 has
    inline constexpr std::size_t JOINT_COUNT = 22;

    /// @brief ServoID of each joint, in the order of the Booster SDK's JointIndexK1, which low-level commands use
    inline constexpr std::array<ServoID::Value, JOINT_COUNT> SERVO_IDS = {
        ServoID::HEAD_YAW,      ServoID::HEAD_PITCH,  ServoID::L_SHOULDER_PITCH, ServoID::L_SHOULDER_ROLL,
        ServoID::L_ELBOW,       ServoID::L_ELBOW_YAW, ServoID::R_SHOULDER_PITCH, ServoID::R_SHOULDER_ROLL,
        ServoID::R_ELBOW,       ServoID::R_ELBOW_YAW, ServoID::L_HIP_PITCH,      ServoID::L_HIP_ROLL,
        ServoID::L_HIP_YAW,     ServoID::L_KNEE,      ServoID::L_ANKLE_PITCH,    ServoID::L_ANKLE_ROLL,
        ServoID::R_HIP_PITCH,   ServoID::R_HIP_ROLL,  ServoID::R_HIP_YAW,        ServoID::R_KNEE,
        ServoID::R_ANKLE_PITCH, ServoID::R_ANKLE_ROLL};

    /// @brief Index of the head yaw joint in SERVO_IDS
    inline constexpr std::size_t HEAD_YAW = 0;
    /// @brief Index of the head pitch joint in SERVO_IDS
    inline constexpr std::size_t HEAD_PITCH = 1;

    /// @brief Gets each joint's feedback in the order of SERVO_IDS
    /// @param sensors Sensors message with every servo in it, which it indexes by ServoID
    /// @return Pointers into the message, valid for as long as it is
    [[nodiscard]] inline std::array<const message::input::Sensors::Servo*, JOINT_COUNT> servos_of(
        const message::input::Sensors& sensors) {
        std::array<const message::input::Sensors::Servo*, JOINT_COUNT> servos{};
        for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
            servos[j] = &sensors.servo[SERVO_IDS[j]];
        }
        return servos;
    }

}  // namespace utility::platform::Booster::k1

#endif  // UTILITY_PLATFORM_BOOSTER_K1_JOINTS_HPP
