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
#ifndef MODULE_SKILL_WALKKEEPER_HPP
#define MODULE_SKILL_WALKKEEPER_HPP

#include <Eigen/Geometry>
#include <nuclear>
#include <optional>

#include "extension/Behaviour.hpp"

namespace module::skill {
    /// Convert a tracked incoming shot into a lateral velocity for the stock walk.
    class WalkKeeper : public ::extension::behaviour::BehaviourReactor {
    public:
        explicit WalkKeeper(std::unique_ptr<NUClear::Environment> environment);

    private:
        void update_crossing(const Eigen::Vector3d& position,
                             const Eigen::Vector3d& velocity,
                             double robot_x,
                             double goal_x,
                             double half_width,
                             NUClear::clock::time_point measured,
                             NUClear::clock::time_point now);

        std::optional<double> previous_crossing;
        NUClear::clock::time_point last_measurement{};
        double max_speed        = 0.0;
        double max_acceleration = 0.0;
        double horizon          = 0.0;
        double track_timeout    = 0.0;
        double deadband         = 0.0;
        double approach_speed   = 0.0;
        double depth_speed      = 0.0;
        double depth_velocity   = 0.0;
        std::optional<double> starting_depth;
        double home_speed = 0.0;
        double turn_speed = 0.0;
        double max_travel = 0.0;
        std::optional<Eigen::Isometry3d> field_home_in_world;
        NUClear::clock::time_point field_update{};
        // Last commanded crossing across the goal and its expected passage time.
        double target_y = 0.0;
        NUClear::clock::time_point intercept_until{};
        bool in_custom = false;
        double lateral = 0.0;
        NUClear::clock::time_point last_tick{};
    };
}  // namespace module::skill
#endif  // MODULE_SKILL_WALKKEEPER_HPP
