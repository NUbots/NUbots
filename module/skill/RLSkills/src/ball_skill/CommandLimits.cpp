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
#include "CommandLimits.hpp"

#include <algorithm>
#include <cmath>

namespace module::skill::ball_skill {

    namespace {
        /// @brief Keeps the speed of a velocity within a range. Zero stays zero.
        Eigen::Vector2d clamp_speed(const Eigen::Vector2d& velocity, const double& lowest, const double& highest) {
            const double speed = velocity.norm();
            if (speed < 1e-6) {
                return Eigen::Vector2d::Zero();
            }
            return velocity * (std::clamp(speed, lowest, highest) / speed);
        }
    }  // namespace

    Eigen::Vector2d CommandLimits::dribble(const Eigen::Vector2d& velocity) const {
        if (velocity.norm() < dribble_min / 2.0) {
            return Eigen::Vector2d::Zero();
        }
        return clamp_speed(velocity, dribble_min, dribble_max);
    }

    Eigen::Vector2d CommandLimits::kick(const Eigen::Vector2d& velocity) const {
        const double speed = std::clamp(velocity.norm(), kick_min, kick_max);
        const double limit = speed > shot_speed ? shot_angle : kick_angle;
        const double angle = velocity.norm() < 1e-6 ? 0.0 : std::atan2(velocity.y(), velocity.x());
        const double kept  = std::clamp(angle, -limit, limit);
        return {speed * std::cos(kept), speed * std::sin(kept)};
    }

    Eigen::Vector2d CommandLimits::first_touch(const Eigen::Vector2d& velocity) const {
        return clamp_speed(velocity, first_touch_min, first_touch_max);
    }

    Eigen::Vector2d CommandLimits::first_pass(const Eigen::Vector2d& velocity) const {
        return clamp_speed(velocity, first_pass_min, first_pass_max);
    }

}  // namespace module::skill::ball_skill
