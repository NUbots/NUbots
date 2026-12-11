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
#ifndef MODULE_PLANNING_MPCDRIBBLEPATH_PROBLEM_HPP
#define MODULE_PLANNING_MPCDRIBBLEPATH_PROBLEM_HPP

#include <Eigen/Core>
#include <cmath>

namespace module::planning::dribble_mpc {

    /// @brief The dribble MPC's optimal control problem. It plans the ball's path, not the robot's: the dribble policy
    /// is told a ball velocity, and the ball is modelled as a unicycle whose speed and curvature the policy can hold.
    /// It is solved in the robot's yaw frame at the time of the solve, over N steps of DT:
    ///
    ///     state   s = (x, y, ψ, v, κ)          ball position, direction of travel, speed and curvature
    ///     input   a = (a_v, a_κ)               the change of speed and of curvature per second
    ///     step    (v, κ)⁺ = (v, κ) + a·dt
    ///             (x, y, ψ)⁺ = RK4((x, y, ψ), v⁺, κ⁺, dt),  ẋ = v cos ψ, ẏ = v sin ψ, ψ̇ = κ v
    ///
    ///     minimise  Σₖ w_pos·ρ(‖pₖ − p*‖) + w_head·g·(1 − cos(ψₖ − ψ*)) + w_speed·(vₖ − v*)² + w_curv·κₖ²
    ///               + w_rate_v·(a_v·dt)² + w_rate_κ·(a_κ·dt)² + slack penalty
    ///               ρ(d) = δ²(√(1 + d²/δ²) − 1)                                     pseudo-Huber distance
    ///
    ///     subject to  v_min ≤ v ≤ v_max,  |κ| ≤ 1 / r_min                at stages 1..N (the policy's limits)
    ///                 ‖pₖ − oⱼ‖² ≥ r² for each active obstacle j (soft)
    ///
    /// The curvature bound is the dribble's minimum turning radius: the policy loses the ball on turns tighter than
    /// it can hold. Every function is generic in its scalar type, so autodiff differentiates it for the solver.
    struct Problem {
        /// @brief Steps in the horizon
        static constexpr int N = 25;
        /// @brief Horizon step and planner period (s)
        static constexpr double DT = 0.1;
        /// @brief Obstacle slots, unused ones are switched off
        static constexpr int MAX_OBSTACLES = 4;

        static constexpr int NX = 5;
        static constexpr int NU = 2;
        static constexpr int NH = MAX_OBSTACLES;

        // Per-stage parameter vector layout
        static constexpr int P_TARGET          = 0;  // target x, y and heading ψ* in the solve frame (3)
        static constexpr int P_GATE            = 3;  // heading weight fade-in g
        static constexpr int P_W_POSITION      = 4;
        static constexpr int P_W_HEADING       = 5;
        static constexpr int P_HUBER_DELTA     = 6;
        static constexpr int P_SPEED           = 7;  // preferred speed v*
        static constexpr int P_W_SPEED         = 8;
        static constexpr int P_W_CURVATURE     = 9;
        static constexpr int P_W_RATE          = 10;  // speed and curvature (2)
        static constexpr int P_OBSTACLE_RADIUS = 12;
        static constexpr int P_OBSTACLES       = 13;                      // x, y of each slot (2 · MAX_OBSTACLES)
        static constexpr int P_ACTIVE = P_OBSTACLES + 2 * MAX_OBSTACLES;  // 1 for a real obstacle, 0 for a free slot
        static constexpr int NP       = P_ACTIVE + MAX_OBSTACLES;

        template <typename T>
        using State = Eigen::Matrix<T, NX, 1>;
        template <typename T>
        using Input = Eigen::Matrix<T, NU, 1>;
        template <typename T>
        using Vector3 = Eigen::Matrix<T, 3, 1>;

        /// @brief Unicycle kinematics of the ball's position and direction of travel
        template <typename T>
        static Vector3<T> kinematics(const Vector3<T>& pose, const T& v, const T& kappa) {
            using std::cos;
            using std::sin;
            return {v * cos(pose.z()), v * sin(pose.z()), kappa * v};
        }

        /// @brief One RK4 step of the kinematics, speed and curvature held
        template <typename T>
        static Vector3<T> rk4(const Vector3<T>& pose, const T& v, const T& kappa, const double dt) {
            const Vector3<T> k1 = kinematics<T>(pose, v, kappa);
            const Vector3<T> k2 = kinematics<T>(pose + dt / 2.0 * k1, v, kappa);
            const Vector3<T> k3 = kinematics<T>(pose + dt / 2.0 * k2, v, kappa);
            const Vector3<T> k4 = kinematics<T>(pose + dt * k3, v, kappa);
            return pose + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        }

        template <typename T>
        static State<T> dynamics(const State<T>& s, const Input<T>& a, const double* /*p*/) {
            const T v     = s(3) + a(0) * DT;
            const T kappa = s(4) + a(1) * DT;
            State<T> next;
            next << rk4<T>(Vector3<T>(s.template head<3>()), v, kappa, DT), v, kappa;
            return next;
        }

        /// @brief The state terms: distance to the target, heading, preferred speed and curvature
        template <typename T>
        static T state_cost(const State<T>& s, const double* p) {
            using std::cos;
            using std::sqrt;
            const double delta = p[P_HUBER_DELTA];
            const T dx         = s(0) - p[P_TARGET];
            const T dy         = s(1) - p[P_TARGET + 1];
            const T d2         = dx * dx + dy * dy;
            const T position   = delta * delta * (sqrt(1.0 + d2 / (delta * delta)) - 1.0);
            const T heading    = p[P_GATE] * (1.0 - cos(s(2) - p[P_TARGET + 2]));
            const T speed      = s(3) - p[P_SPEED];
            return p[P_W_POSITION] * position + p[P_W_HEADING] * heading + p[P_W_SPEED] * speed * speed
                   + p[P_W_CURVATURE] * s(4) * s(4);
        }

        /// @brief Stage k costs the state s_k (reached by the previous step) and the change applied now. At k = 0 the
        /// state is fixed, so its terms are a constant.
        template <typename T>
        static T cost(const State<T>& s, const Input<T>& a, const double* p) {
            const T rate_v = a(0) * DT;
            const T rate_k = a(1) * DT;
            return state_cost<T>(s, p) + p[P_W_RATE] * rate_v * rate_v + p[P_W_RATE + 1] * rate_k * rate_k;
        }

        template <typename T>
        static T terminal_cost(const State<T>& s, const double* p) {
            return state_cost<T>(s, p);
        }

        /// @brief Obstacle clearance of the ball, r² − ‖p − oⱼ‖² ≤ 0, switched off for free slots
        template <typename T>
        static Eigen::Matrix<T, NH, 1> terminal_constraint(const State<T>& s, const double* p) {
            const double r2 = p[P_OBSTACLE_RADIUS] * p[P_OBSTACLE_RADIUS];
            Eigen::Matrix<T, NH, 1> h;
            for (int j = 0; j < MAX_OBSTACLES; ++j) {
                const T dx = s(0) - p[P_OBSTACLES + 2 * j];
                const T dy = s(1) - p[P_OBSTACLES + 2 * j + 1];
                h(j)       = p[P_ACTIVE + j] * (r2 - (dx * dx + dy * dy));
            }
            return h;
        }

        template <typename T>
        static Eigen::Matrix<T, NH, 1> constraint(const State<T>& s, const Input<T>& /*a*/, const double* p) {
            return terminal_constraint<T>(s, p);
        }
    };

}  // namespace module::planning::dribble_mpc

#endif  // MODULE_PLANNING_MPCDRIBBLEPATH_PROBLEM_HPP
