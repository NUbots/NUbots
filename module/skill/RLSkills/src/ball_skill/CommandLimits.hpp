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
#ifndef MODULE_SKILL_RLSKILLS_BALL_SKILL_COMMAND_LIMITS_HPP
#define MODULE_SKILL_RLSKILLS_BALL_SKILL_COMMAND_LIMITS_HPP

#include <Eigen/Core>

namespace module::skill::ball_skill {

    /// @brief The ball velocities each skill was trained on. Each function keeps a command, in the robot's yaw frame
    /// (m/s), within its skill's.
    struct CommandLimits {
        /// @brief Slowest dribble (m/s)
        double dribble_min = 0.0;
        /// @brief Fastest dribble (m/s)
        double dribble_max = 0.0;
        /// @brief Slowest kick (m/s)
        double kick_min = 0.0;
        /// @brief Fastest kick (m/s)
        double kick_max = 0.0;
        /// @brief Furthest a kick can be from the robot's heading (rad)
        double kick_angle = 0.0;
        /// @brief Kicks faster than this are kept within shot_angle (m/s)
        double shot_speed = 0.0;
        /// @brief Furthest a fast kick can be from the robot's heading (rad)
        double shot_angle = 0.0;
        /// @brief Slowest first touch (m/s)
        double first_touch_min = 0.0;
        /// @brief Fastest first touch (m/s)
        double first_touch_max = 0.0;
        /// @brief Slowest first-time pass (m/s)
        double first_pass_min = 0.0;
        /// @brief Fastest first-time pass (m/s)
        double first_pass_max = 0.0;

        /// @brief A dribble. Under half the slowest speed is a hold, which is zero.
        [[nodiscard]] Eigen::Vector2d dribble(const Eigen::Vector2d& velocity) const;
        /// @brief A ground kick or air shot. Without a direction it goes straight ahead.
        [[nodiscard]] Eigen::Vector2d kick(const Eigen::Vector2d& velocity) const;
        /// @brief A directional first touch
        [[nodiscard]] Eigen::Vector2d first_touch(const Eigen::Vector2d& velocity) const;
        /// @brief A first-time pass
        [[nodiscard]] Eigen::Vector2d first_pass(const Eigen::Vector2d& velocity) const;
    };

}  // namespace module::skill::ball_skill

#endif  // MODULE_SKILL_RLSKILLS_BALL_SKILL_COMMAND_LIMITS_HPP
