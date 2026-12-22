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
#include "DribbleMPC.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

#include "Problem.hpp"

#include "utility/ocp/AcadosOcp.hpp"
#include "utility/ocp/OcpFunctions.hpp"

namespace module::planning::dribble_mpc {

    namespace ocp = utility::ocp;

    const int DribbleMPC::N             = Problem::N;
    const double DribbleMPC::DT         = Problem::DT;
    const int DribbleMPC::MAX_OBSTACLES = Problem::MAX_OBSTACLES;

    namespace {

        using P        = Problem;
        using Vector5d = Eigen::Matrix<double, 5, 1>;

        /// @brief The problem's structure: speed and curvature limits on the state, and the obstacle clearances
        ocp::Layout layout() {
            ocp::Layout layout{};
            layout.N              = P::N;
            layout.dt             = P::DT;
            layout.nx             = P::NX;
            layout.nu             = P::NU;
            layout.np             = P::NP;
            layout.bounded_states = {3, 4};
            layout.nh             = P::NH;
            return layout;
        }

    }  // namespace

    std::string Solution::status_string() const {
        switch (status) {
            case -1: return "non-finite input";
            case 0: return "success";
            case 1: return "NaN detected";
            case 2: return "iteration cap";
            case 3: return "minimum step";
            case 4: return "QP failure";
            case 5: return "ready";
            case 6: return "unbounded";
            case 7: return "timeout";
            default: return "acados status " + std::to_string(status);
        }
    }

    DribbleMPC::DribbleMPC(const Config& config)
        : ocp(std::make_unique<ocp::AcadosOcp>(layout(), ocp::ProblemFunctions<Problem>::functions())) {
        params.assign(N + 1, std::vector<double>(P::NP, 0.0));
        configure(config);
        reset();
    }

    DribbleMPC::~DribbleMPC() = default;

    void DribbleMPC::configure(const Config& config) {
        cfg                        = config;
        ocp_nlp_config* nlp_config = ocp->config;
        ocp_nlp_dims* nlp_dims     = ocp->dims;
        ocp_nlp_in* nlp_in         = ocp->in;
        ocp_nlp_out* nlp_out       = ocp->out;

        // The dribble policy's speed range and tightest turn, at stages 1..N (stage 0 is pinned to the current state)
        std::array<double, 2> lbx{cfg.min_speed, -max_curvature()};
        std::array<double, 2> ubx{cfg.max_speed, max_curvature()};
        for (int k = 1; k <= N; ++k) {
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, k, "lbx", lbx.data());
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, k, "ubx", ubx.data());
        }

        // Slack penalty on the obstacle constraints (stages 1..N; stage 0 has none)
        std::vector<double> zu(MAX_OBSTACLES, cfg.w_slack);
        for (int k = 1; k <= N; ++k) {
            ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, k, "zu", zu.data());
        }

        ocp->set_max_iterations(std::max(1, cfg.max_iterations));
        a_guess.clear();
    }

    void DribbleMPC::reset() {
        a_guess.clear();
        ocp->reset();
    }

    Solution DribbleMPC::solve(const Start& start,
                               const Eigen::Vector3d& target,
                               const double speed,
                               const std::vector<Eigen::Vector2d>& all_obstacles) {
        Solution solution{};

        const bool finite = start.position.allFinite() && std::isfinite(start.heading) && std::isfinite(start.speed)
                            && std::isfinite(start.curvature) && target.allFinite() && std::isfinite(speed)
                            && std::ranges::all_of(all_obstacles, [](const auto& o) { return o.allFinite(); });
        if (!finite) {
            a_guess.clear();
            solution.status = -1;
            return solution;
        }

        // Keep the obstacles nearest the ball, as they are the ones its path can reach
        std::vector<Eigen::Vector2d> obstacles = all_obstacles;
        std::ranges::sort(obstacles, {}, [&](const Eigen::Vector2d& o) { return (o - start.position).squaredNorm(); });
        if (static_cast<int>(obstacles.size()) > MAX_OBSTACLES) {
            obstacles.resize(MAX_OBSTACLES);
        }

        // Initial guess: the last solution's inputs shifted by one step, or from cold a steady turn towards the
        // target at the tightest the policy holds, which breaks the tie when the target is behind
        Vector5d s0;
        s0 << start.position, start.heading, start.speed, start.curvature;
        if (static_cast<int>(a_guess.size()) == N) {
            std::rotate(a_guess.begin(), a_guess.begin() + 1, a_guess.end());
            a_guess.back().setZero();
        }
        else {
            a_guess.assign(N, Eigen::Vector2d::Zero());
            const Eigen::Vector2d d = target.head<2>() - start.position;
            const double bearing    = std::remainder(std::atan2(d.y(), d.x()) - start.heading, 2.0 * M_PI);
            const double kappa      = std::copysign(0.5 * max_curvature(), bearing);
            const double v          = std::clamp(speed, cfg.min_speed, cfg.max_speed);
            a_guess[0] << (v - start.speed) / DT, (kappa - start.curvature) / DT;
        }
        std::vector<Vector5d> s_guess(N + 1);
        s_guess[0] = s0;
        for (int k = 0; k < N; ++k) {
            s_guess[k + 1] = P::dynamics<double>(s_guess[k], a_guess[k], nullptr);
        }

        // Per-stage parameters. The heading fade-in comes from the guess, not the decision variables, so the planner
        // can't make heading errors cheaper by staying away from the target.
        const double v_pref = std::clamp(speed, cfg.min_speed, cfg.max_speed);
        for (int k = 0; k <= N; ++k) {
            auto& p                 = params[k];
            const Eigen::Vector2d d = target.head<2>() - s_guess[k].head<2>();
            p[P::P_TARGET]          = target.x();
            p[P::P_TARGET + 1]      = target.y();
            p[P::P_TARGET + 2]      = target.z();
            p[P::P_GATE]            = std::exp(-d.squaredNorm() / (cfg.heading_radius * cfg.heading_radius));
            p[P::P_W_POSITION]      = cfg.w_position;
            p[P::P_W_HEADING]       = cfg.w_heading;
            p[P::P_HUBER_DELTA]     = cfg.huber_delta;
            p[P::P_SPEED]           = v_pref;
            p[P::P_W_SPEED]         = cfg.w_speed;
            p[P::P_W_CURVATURE]     = cfg.w_curvature;
            p[P::P_W_RATE]          = cfg.w_rate.x();
            p[P::P_W_RATE + 1]      = cfg.w_rate.y();
            p[P::P_OBSTACLE_RADIUS] = cfg.obstacle_radius;
            for (int j = 0; j < MAX_OBSTACLES; ++j) {
                const bool used               = j < static_cast<int>(obstacles.size());
                p[P::P_OBSTACLES + 2 * j]     = used ? obstacles[j].x() : 0.0;
                p[P::P_OBSTACLES + 2 * j + 1] = used ? obstacles[j].y() : 0.0;
                p[P::P_ACTIVE + j]            = used ? 1.0 : 0.0;
            }
            ocp->set_parameters(k, p.data());
        }

        ocp_nlp_config* nlp_config = ocp->config;
        ocp_nlp_dims* nlp_dims     = ocp->dims;
        ocp_nlp_in* nlp_in         = ocp->in;
        ocp_nlp_out* nlp_out       = ocp->out;

        // Pin the first state to the current one
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "lbx", s0.data());
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "ubx", s0.data());
        for (int k = 0; k <= N; ++k) {
            ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "x", s_guess[k].data());
            if (k < N) {
                ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "u", a_guess[k].data());
            }
        }

        const auto t0       = std::chrono::steady_clock::now();
        solution.status     = ocp->solve();
        solution.solve_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        solution.iterations = ocp->iterations();

        std::vector<Vector5d> s(N + 1);
        std::vector<Eigen::Vector2d> a(N);
        for (int k = 0; k <= N; ++k) {
            ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "x", s[k].data());
            if (k < N) {
                ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "u", a[k].data());
            }
        }
        const bool solution_finite = std::ranges::all_of(a, [](const auto& v) { return v.allFinite(); })
                                     && std::ranges::all_of(s, [](const auto& v) { return v.allFinite(); });
        // 0 is converged; 2 is the iteration cap, which is how the solver is used
        solution.success = (solution.status == 0 || solution.status == 2) && solution_finite;
        if (!solution.success) {
            a_guess.clear();
            return solution;
        }
        solution.states = std::move(s);
        a_guess         = a;
        return solution;
    }

}  // namespace module::planning::dribble_mpc
