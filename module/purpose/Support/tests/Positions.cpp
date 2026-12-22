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
#include "../src/positions.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using namespace module::purpose::positions;

namespace {
    const FieldSize FIELD{14.0, 9.0, 1.0, 4.0, 2.5};
    const Config CFG{};
}  // namespace

TEST_CASE("Players offer a pass from ahead of the ball, out to either side", "[Positions]") {
    for (const Vec2& ball : {Vec2(-1.0, 0.0), Vec2(2.0, 0.5)}) {
        const auto s = pass_spots(ball, 2, CFG, FIELD);
        REQUIRE(s.size() == 2);
        for (const auto& spot : s) {
            REQUIRE(spot.x() < ball.x() - 1.0);  // nearer the goal we attack (-x)
        }
        REQUIRE((s[0].y() - ball.y()) * (s[1].y() - ball.y()) < 0.0);  // one either side
    }
}

TEST_CASE("A lone supporter takes the nearer side", "[Positions]") {
    const Vec2 ball(-1.0, 0.0);
    const auto s = pass_spots(ball, 1, CFG, FIELD);
    REQUIRE(s.size() == 2);
    REQUIRE(assign({{3, Vec2(-2.0, 2.0)}}, s).at(3).y() > 0.0);
    REQUIRE(assign({{3, Vec2(-2.0, -2.0)}}, s).at(3).y() < 0.0);
}

TEST_CASE("Spots stay on the field, out of the goal area and away from the ball", "[Positions]") {
    for (const Vec2& ball : {Vec2(-6.5, 4.2), Vec2(6.5, -4.2), Vec2(-6.0, 0.0), Vec2(0.0, 0.0)}) {
        for (const auto& s : pass_spots(ball, 4, CFG, FIELD)) {
            REQUIRE(std::abs(s.x()) <= 7.0 - CFG.field_margin + 1e-9);
            REQUIRE(std::abs(s.y()) <= 4.5 - CFG.field_margin + 1e-9);
            REQUIRE_FALSE(
                (s.x() < -7.0 + 1.0 + CFG.goal_area_margin - 1e-9 && std::abs(s.y()) < 2.0 + CFG.goal_area_margin));
            REQUIRE((s - ball).norm() >= CFG.min_ball_distance - 1e-6);
        }
    }
}

TEST_CASE("Players take the spots nearest them, whatever order they are listed in", "[Positions]") {
    const std::vector<Vec2> s{Vec2(-3.0, 2.0), Vec2(-3.0, -2.0)};
    const auto a = assign({{2, Vec2(-2.5, -2.0)}, {4, Vec2(-2.5, 2.0)}}, s);
    const auto b = assign({{4, Vec2(-2.5, 2.0)}, {2, Vec2(-2.5, -2.0)}}, s);
    REQUIRE(a.at(2) == s[1]);
    REQUIRE(a.at(4) == s[0]);
    REQUIRE(a == b);
}

TEST_CASE("A spot moves out of an opponent's shadow, but not far", "[Positions]") {
    const Config cfg{};
    const Vec2 ball(0.0, 0.0);
    const Vec2 seed(-2.5, 0.0);
    // Nobody about: the spot stays near where it is, a little further up if anything
    const Vec2 free = refine(seed, ball, {}, {}, cfg, FIELD);
    REQUIRE((free - seed).norm() <= cfg.search_radius + 1e-9);
    // An opponent standing on the line from the ball: the spot steps out of the lane
    const Vec2 opponent(-1.3, 0.0);
    const Vec2 open = refine(seed, ball, {opponent}, {}, cfg, FIELD);
    REQUIRE((open - seed).norm() <= cfg.search_radius + 1e-9);
    const double lane_distance = std::abs(open.normalized().x() * opponent.y() - open.normalized().y() * opponent.x());
    REQUIRE(lane_distance > 0.5);
}

TEST_CASE("A spot keeps away from the other players' spots", "[Positions]") {
    Config cfg{};
    const Vec2 ball(0.0, 0.0);
    const Vec2 seed(-2.5, 1.0);
    const Vec2 other(-2.5, 0.0);
    const Vec2 moved = refine(seed, ball, {}, {other}, cfg, FIELD);
    REQUIRE((moved - other).norm() > (seed - other).norm());
    cfg.search_radius = 0.0;
    REQUIRE((refine(seed, ball, {}, {Vec2(-2.5, 0.0)}, cfg, FIELD) - seed).norm() == Approx(0.0));
}

TEST_CASE("Supporters block the pass to the opponent nearer our goal, not the one with the ball", "[Positions]") {
    const Vec2 ball(1.0, 0.0);
    const Vec2 carrier(0.7, 0.0);
    const Vec2 near_goal(4.5, 1.5);
    const Vec2 wide(1.5, -3.5);
    const Vec2 behind(-4.0, 0.0);
    const std::vector<Player> players{{3, Vec2(2.0, 0.0)}};
    const auto s = block_spots(ball, {behind, wide, carrier, near_goal}, players, CFG, FIELD);
    REQUIRE(s.size() == 1);
    // On the line from the ball to them, in front of them
    REQUIRE((s[0] - near_goal).norm() == Approx(CFG.block_distance));
    const Vec2 u = (near_goal - ball).normalized();
    REQUIRE(std::abs(u.x() * (s[0] - ball).y() - u.y() * (s[0] - ball).x()) < 1e-6);
}

TEST_CASE("With nobody to pass to, supporters get between the ball and our goal", "[Positions]") {
    const Vec2 ball(1.0, 1.0);
    const std::vector<Player> players{{3, Vec2(2.0, 0.0)}, {4, Vec2(2.0, 1.0)}};
    for (const auto& opponents : {std::vector<Vec2>{}, std::vector<Vec2>{Vec2(0.7, 1.0)}}) {
        const auto s = block_spots(ball, opponents, players, CFG, FIELD);
        REQUIRE(s.size() == 2);
        REQUIRE(s[0].x() > ball.x());
        REQUIRE(s[1].x() > ball.x());
        REQUIRE((s[0] - s[1]).norm() > 1.0);
    }
}
