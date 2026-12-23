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
#ifndef MODULE_PLANNING_MPCWALKPATH_HPP
#define MODULE_PLANNING_MPCWALKPATH_HPP

#include <Eigen/Core>
#include <memory>
#include <nuclear>

#include "WalkMPC.hpp"

#include "extension/Behaviour.hpp"

#include "message/behaviour/state/Stability.hpp"

// PlanWalkPath's control law is the fallback, and its dead zone shapes the command sent. Included from PlanWalkPath
// rather than copied, so the two planners can't drift apart.
#include "../../PlanWalkPath/src/walk_path_control.hpp"

namespace module::planning {

    class MPCWalkPath : public ::extension::behaviour::BehaviourReactor {
    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief The MPC's limits and tuning
            walk_mpc::Config mpc{};
            /// @brief Seconds. A solve that takes longer, or fails, sends the fallback's command instead
            double time_budget = 0.05;
            /// @brief Seconds without a WalkTo after which the next solve starts from standing still
            double stale_time = 0.5;
            /// @brief Translational speed allowed per metre from the target (1/s), so the robot arrives slowly enough
            /// for a ball skill to take over from the walk. 0 leaves the speed to the MPC.
            double arrival_speed_gain = 0.0;

            /// @brief How far ahead other robots are led by their velocity (s), taken as at most max_robot_speed (m/s)
            double lead_time = 0.0;
            /// @brief The fastest another robot is taken to move (m/s)
            double max_robot_speed = 1.0;
            /// @brief Speed allowed towards another robot: closing_gain (1/s) per metre beyond stop_distance (m), and
            /// never less than min_closing_speed (m/s)
            double stop_distance = 0.0;
            /// @brief Speed allowed towards another robot per metre beyond stop_distance (1/s)
            double closing_gain = 1.0;
            /// @brief Speed always allowed towards a robot that the target is beside (m/s)
            double min_closing_speed = 0.0;
            /// @brief How near a robot the target is for min_closing_speed to apply to it (m)
            double beside_distance = 0.0;
            /// @brief Speed round a robot straight in the way (m/s)
            double sidestep_speed = 0.0;
            /// @brief Speed away from a robot that is too near, unless we are going there (m/s)
            double back_off_speed = 0.0;

            /// @brief Whether to shape the command with PlanWalkPath's dead zone before sending it
            bool dead_zone_compensation = true;
            /// @brief Minimum effective velocity command per axis, smaller nonzero commands are bumped up to these
            Eigen::Vector3d min_velocity = Eigen::Vector3d::Zero();
            /// @brief Commands below this per-axis magnitude are snapped to zero
            Eigen::Vector3d zero_tolerance = Eigen::Vector3d::Zero();
            /// @brief Forward velocity given to a turn with no translation, as the walk does not step for a pure
            /// rotation
            double rotate_velocity_x = 0.0;

            /// @brief The fallback: PlanWalkPath's WalkTo control law
            walk_path::WalkToParams fallback{};
        } cfg;

        /// @brief The MPC, created on the first configuration
        std::unique_ptr<walk_mpc::WalkMPC> mpc{};

        /// @brief When the last WalkTo was planned, to tell a fresh request from a continuing one
        NUClear::clock::time_point last_plan_time{};
        /// @brief The last command sent to the walk (after the dead zone)
        Eigen::Vector3d last_walk_command = Eigen::Vector3d::Zero();
        /// @brief Solves that fell back to PlanWalkPath's control law since the last log
        int fallbacks = 0;

        /// @brief Current stability of the robot
        message::behaviour::state::Stability stability{};

    public:
        /// @brief Called by the powerplant to build and setup the MPCWalkPath reactor.
        explicit MPCWalkPath(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::planning

#endif  // MODULE_PLANNING_MPCWALKPATH_HPP
