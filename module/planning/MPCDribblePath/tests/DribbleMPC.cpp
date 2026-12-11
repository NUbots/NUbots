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

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <vector>

using module::planning::dribble_mpc::Config;
using module::planning::dribble_mpc::DribbleMPC;
using module::planning::dribble_mpc::Solution;
using module::planning::dribble_mpc::Start;

namespace {

    /// @brief The ball 0.2 m ahead of the robot, rolling forward at the slowest dribble
    Start rolling() {
        Start start{};
        start.position = Eigen::Vector2d(0.2, 0.0);
        start.speed    = 0.4;
        return start;
    }

    /// @brief Whether every planned state after the first is within the speed and curvature limits (with the solver's
    /// tolerance)
    bool within_limits(const Solution& solution, const Config& cfg) {
        for (std::size_t k = 1; k < solution.states.size(); ++k) {
            const auto& s = solution.states[k];
            if (s(3) < cfg.min_speed - 1e-3 || s(3) > cfg.max_speed + 1e-3
                || std::abs(s(4)) > 1.0 / cfg.min_turn_radius + 1e-3) {
                return false;
            }
        }
        return true;
    }

}  // namespace

TEST_CASE("DribbleMPC dribbles straight at a target ahead", "[planning][MPCDribblePath]") {
    Config cfg{};
    DribbleMPC mpc(cfg);
    const auto solution = mpc.solve(rolling(), Eigen::Vector3d(4.0, 0.0, 0.0), 1.0, {});
    REQUIRE(solution.success);
    REQUIRE(within_limits(solution, cfg));
    // Speeds up towards the asked-for speed and stays on the line
    CHECK(solution.states.back()(3) > 0.8);
    for (const auto& s : solution.states) {
        CHECK(std::abs(s(1)) < 0.05);
    }
}

TEST_CASE("DribbleMPC turns no tighter than the policy holds", "[planning][MPCDribblePath]") {
    Config cfg{};
    cfg.min_turn_radius = 1.0;
    DribbleMPC mpc(cfg);
    // A target to the side and a little behind: the tightest allowed turn is the best the plan can do
    const auto solution = mpc.solve(rolling(), Eigen::Vector3d(0.0, 2.0, M_PI / 2.0), 1.0, {});
    REQUIRE(solution.success);
    REQUIRE(within_limits(solution, cfg));
    // It turns left, and the ball's heading changes no faster than speed / radius
    CHECK(solution.states[5](1) > 0.0);
    for (std::size_t k = 1; k < solution.states.size(); ++k) {
        const double dpsi = std::remainder(solution.states[k](2) - solution.states[k - 1](2), 2.0 * M_PI);
        CHECK(std::abs(dpsi) <= solution.states[k](3) / cfg.min_turn_radius * DribbleMPC::DT + 1e-2);
    }
}

TEST_CASE("DribbleMPC takes the ball around an opponent", "[planning][MPCDribblePath]") {
    Config cfg{};
    DribbleMPC mpc(cfg);
    const std::vector<Eigen::Vector2d> opponents{Eigen::Vector2d(1.5, 0.0)};
    const auto solution = mpc.solve(rolling(), Eigen::Vector3d(4.0, 0.0, 0.0), 1.0, opponents);
    REQUIRE(solution.success);
    REQUIRE(within_limits(solution, cfg));
    double min_clearance = std::numeric_limits<double>::infinity();
    for (const auto& s : solution.states) {
        min_clearance = std::min(min_clearance, (s.head<2>() - opponents[0]).norm());
    }
    // The clearance is soft, so allow a little inside it
    CHECK(min_clearance > cfg.obstacle_radius - 0.1);
}

TEST_CASE("DribbleMPC rejects non-finite input", "[planning][MPCDribblePath]") {
    DribbleMPC mpc{};
    Start start         = rolling();
    start.heading       = std::nan("");
    const auto solution = mpc.solve(start, Eigen::Vector3d(4.0, 0.0, 0.0), 1.0, {});
    CHECK_FALSE(solution.success);
    CHECK(solution.status == -1);
}
