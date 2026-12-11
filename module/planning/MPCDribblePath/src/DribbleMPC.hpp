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
#ifndef MODULE_PLANNING_MPCDRIBBLEPATH_DRIBBLEMPC_HPP
#define MODULE_PLANNING_MPCDRIBBLEPATH_DRIBBLEMPC_HPP

#include <Eigen/Core>
#include <memory>
#include <string>
#include <vector>

namespace utility::ocp {
    class AcadosOcp;
}  // namespace utility::ocp

namespace module::planning::dribble_mpc {

    /// @brief Tuning of the dribble MPC. The horizon, its step and the number of obstacle slots are fixed by the
    /// problem (Problem.hpp); everything here can change at runtime.
    struct Config {
        /// @brief Ball speed range the dribble policy holds the ball at (m/s)
        double min_speed = 0.4;
        double max_speed = 1.3;
        /// @brief Tightest turn the dribble policy holds the ball on (m)
        double min_turn_radius = 1.0;

        /// @brief Weight of the pseudo-Huber distance to the target
        double w_position = 1.0;
        /// @brief Distance (m) below which the position cost is quadratic; above it, linear
        double huber_delta = 0.5;
        /// @brief Weight of arriving at the target heading, faded in within heading_radius of the target
        double w_heading      = 0.0;
        double heading_radius = 1.0;
        /// @brief Weight of the speed's difference from the preferred speed
        double w_speed = 0.5;
        /// @brief Weight of the curvature, which keeps the path straight unless turning pays
        double w_curvature = 0.05;
        /// @brief Weights of the change of speed and of curvature between steps
        Eigen::Vector2d w_rate = Eigen::Vector2d(1.0, 0.5);

        /// @brief Clearance kept between the ball and each obstacle centre (m)
        double obstacle_radius = 0.6;
        /// @brief Linear penalty on getting inside an obstacle's clearance (the quadratic penalty is 1)
        double w_slack = 1000.0;

        /// @brief SQP iterations per solve. Reaching the cap isn't a failure: the iterate is used.
        int max_iterations = 10;
    };

    /// @brief Where the ball is and how it is moving at the start of a solve, in the robot's yaw frame
    struct Start {
        /// @brief Ball position (m)
        Eigen::Vector2d position = Eigen::Vector2d::Zero();
        /// @brief Direction of travel (rad), speed (m/s) and curvature (1/m)
        double heading   = 0.0;
        double speed     = 0.0;
        double curvature = 0.0;
    };

    /// @brief What one solve produced
    struct Solution {
        /// @brief Whether the plan is usable: the solve converged or stopped at its iteration cap
        bool success = false;
        /// @brief acados status (0 success, 2 iteration cap, see acados/utils/types.h), or -1 for non-finite input
        int status = -1;
        /// @brief SQP iterations used
        int iterations = 0;
        /// @brief Wall-clock time of the solve (s)
        double solve_time = 0.0;
        /// @brief Planned ball states (x, y, ψ, v, κ) over the horizon, in the robot's yaw frame at the time of the
        /// solve
        std::vector<Eigen::Matrix<double, 5, 1>> states{};

        /// @brief Human-readable status
        [[nodiscard]] std::string status_string() const;
    };

    /// @brief The dribble MPC, solved with acados's SQP. Plans the ball's path in the robot's yaw frame at the time of
    /// each solve, from where the ball is and how it is moving.
    class DribbleMPC {
    public:
        /// @brief Steps in the horizon
        static const int N;
        /// @brief Horizon step and planner period (s)
        static const double DT;
        /// @brief Obstacle slots; obstacles beyond this are dropped, furthest from the ball first
        static const int MAX_OBSTACLES;

        explicit DribbleMPC(const Config& config = Config{});
        ~DribbleMPC();
        DribbleMPC(const DribbleMPC&)            = delete;
        DribbleMPC& operator=(const DribbleMPC&) = delete;
        DribbleMPC(DribbleMPC&&)                 = delete;
        DribbleMPC& operator=(DribbleMPC&&)      = delete;

        /// @brief Applies new tuning: the limits, weights, slack penalty and iteration cap
        void configure(const Config& config);

        /// @brief Forgets the previous solution, so the next solve starts cold
        void reset();

        /// @brief Plans the ball's path from start towards the target
        /// @param start The ball's position and motion
        /// @param target Target position (x, y) and heading in the robot's yaw frame
        /// @param speed Preferred ball speed (m/s), clipped to the speed range
        /// @param obstacles Obstacle centres (x, y) in the robot's yaw frame
        Solution solve(const Start& start,
                       const Eigen::Vector3d& target,
                       double speed,
                       const std::vector<Eigen::Vector2d>& obstacles);

        /// @brief The curvature limit, 1 / min_turn_radius
        [[nodiscard]] double max_curvature() const {
            return 1.0 / cfg.min_turn_radius;
        }

        [[nodiscard]] const Config& config() const {
            return cfg;
        }

    private:
        std::unique_ptr<utility::ocp::AcadosOcp> ocp;
        Config cfg{};

        /// @brief Last solution's inputs (change of speed and curvature per second), for the next warm start
        std::vector<Eigen::Vector2d> a_guess{};
        /// @brief Per-stage parameter vectors, N + 1 of them
        std::vector<std::vector<double>> params{};
    };

}  // namespace module::planning::dribble_mpc

#endif  // MODULE_PLANNING_MPCDRIBBLEPATH_DRIBBLEMPC_HPP
