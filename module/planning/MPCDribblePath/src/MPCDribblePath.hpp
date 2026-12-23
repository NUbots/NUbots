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
#ifndef MODULE_PLANNING_MPCDRIBBLEPATH_HPP
#define MODULE_PLANNING_MPCDRIBBLEPATH_HPP

#include <Eigen/Core>
#include <memory>
#include <nuclear>

#include "DribbleMPC.hpp"

#include "extension/Behaviour.hpp"

namespace module::planning {

    class MPCDribblePath : public ::extension::behaviour::BehaviourReactor {
    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief The MPC's limits and tuning
            dribble_mpc::Config mpc{};
            /// @brief Seconds. A solve that takes longer, or fails, sends the fallback's command instead
            double time_budget = 0.05;
            /// @brief Seconds without a DribbleTo after which the next solve starts cold
            double stale_time = 0.5;
            /// @brief Planned step whose direction of travel is sent: the policy turns the ball towards the command,
            /// so the first step's direction alone would turn it too late
            int command_lookahead = 3;
            /// @brief Distance (m) from the target within which the ball is held
            double arrive_radius = 0.3;
        } cfg;

        /// @brief The MPC, built on the first configuration
        std::unique_ptr<dribble_mpc::DribbleMPC> mpc{};
        /// @brief Time of the last solve
        NUClear::clock::time_point last_plan_time{};
        /// @brief Last ball velocity command sent, in the robot's yaw frame at the time
        Eigen::Vector2d last_command = Eigen::Vector2d::Zero();
        /// @brief Curvature the last plan had after its first step
        double last_curvature = 0.0;
        /// @brief Fallbacks since the last report
        int fallbacks = 0;

    public:
        /// @brief Called by the powerplant to build and setup the MPCDribblePath reactor.
        explicit MPCDribblePath(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::planning

#endif  // MODULE_PLANNING_MPCDRIBBLEPATH_HPP
