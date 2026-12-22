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
#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "keep_out.hpp"

using namespace module::strategy::keep_out;

namespace {
    Zone zone(const Eigen::Vector2d& ball) {
        Zone z;
        z.ball         = ball;
        z.radius       = 2.0;
        z.field_length = 14.0;
        z.field_width  = 9.0;
        z.area_length  = 3.0;
        z.area_width   = 6.0;
        z.goal_width   = 2.5;
        z.area_margin  = 0.3;
        return z;
    }
}  // namespace

TEST_CASE("A legal target is left alone", "[WalkToFieldPosition][KeepOut]") {
    const Zone z = zone({0.0, 0.0});
    REQUIRE(nearest_legal(z, {3.0, 1.0}, false) == Eigen::Vector2d(3.0, 1.0));
}

TEST_CASE("A target near the ball moves out, and stays on the field", "[WalkToFieldPosition][KeepOut]") {
    for (const Eigen::Vector2d& ball : {Eigen::Vector2d(0, 0), Eigen::Vector2d(2, 4.5), Eigen::Vector2d(7, -4.5)}) {
        const Zone z            = zone(ball);
        const Eigen::Vector2d p = nearest_legal(z, ball + Eigen::Vector2d(0.4, 0.3), false);
        REQUIRE((p - ball).norm() >= z.radius);
        REQUIRE((p - ball).norm() < z.radius + 0.4);
        REQUIRE(std::abs(p.x()) <= 7.0);
        REQUIRE(std::abs(p.y()) <= 4.5);
    }
}

TEST_CASE("Penalty areas are left when they are out of bounds", "[WalkToFieldPosition][KeepOut]") {
    Zone z     = zone({5.0, 2.5});
    z.own_area = true;
    REQUIRE(nearest_legal(z, {5.0, -2.0}, false).x() < 5.0);
    REQUIRE(legal(z, nearest_legal(z, {5.0, -2.0}, false)));
    // The goalie goes to its line, where it may stand
    REQUIRE(on_goal_line(z, nearest_legal(z, {6.3, 0.2}, true)));

    z               = zone({-6.0, 2.0});
    z.opponent_area = true;
    REQUIRE_FALSE(legal(z, {-5.0, -2.0}));
    REQUIRE(legal(z, nearest_legal(z, {-5.0, -2.0}, false)));  // beside the area will do
}

TEST_CASE("On their penalty kick nobody but the goalie is behind the ball", "[WalkToFieldPosition][KeepOut]") {
    Zone z        = zone({5.0, 0.0});
    z.own_area    = true;
    z.behind_ball = true;
    REQUIRE(nearest_legal(z, {6.0, 4.0}, false).x() <= 5.0);
}

TEST_CASE("The robot walks around the ball, not through its zone", "[WalkToFieldPosition][KeepOut]") {
    const Zone z = zone({0.0, 0.0});
    const Eigen::Vector2d target(3.0, 0.1);
    Eigen::Vector2d robot(-3.0, 0.0);
    double nearest = robot.norm();
    for (int i = 0; i < 2000 && (robot - target).norm() > 0.05; ++i) {
        const Eigen::Vector2d d = way_round(z, robot, target) - robot;
        robot += d.normalized() * std::min(0.02, d.norm());
        nearest = std::min(nearest, robot.norm());
    }
    REQUIRE((robot - target).norm() <= 0.05);
    REQUIRE(nearest > z.radius - 0.15);
}

TEST_CASE("A robot caught near the ball goes straight out first", "[WalkToFieldPosition][KeepOut]") {
    const Zone z            = zone({0.0, 0.0});
    const Eigen::Vector2d p = way_round(z, {-0.5, 0.0}, {3.0, 0.0});
    REQUIRE((p - Eigen::Vector2d(-2.0, 0.0)).norm() < 1e-9);
    // Unless its target is already the way out
    REQUIRE(way_round(z, {0.5, 0.0}, {3.0, 0.0}) == Eigen::Vector2d(3.0, 0.0));
}

TEST_CASE("Targets off the field are brought back to its border", "[WalkToFieldPosition][KeepOut]") {
    REQUIRE(on_field({-120.0, -150.0}, 14.0, 9.0, 0.6).isApprox(Eigen::Vector2d(-7.6, -5.1)));
    REQUIRE(on_field({2.0, 4.9}, 14.0, 9.0, 0.6) == Eigen::Vector2d(2.0, 4.9));
}

TEST_CASE("Only to stand behind a ball on the line may a robot be off the field", "[WalkToFieldPosition][KeepOut]") {
    const auto border = [](const Eigen::Vector2d& target, const std::optional<Eigen::Vector2d>& ball) {
        return module::strategy::keep_out::border_at(target, ball, 14.0, 9.0, 0.6);
    };
    REQUIRE(border({2.0, 4.9}, Eigen::Vector2d(2.0, 4.5)) == 0.6);
    // Somewhere else, after a ball that is out, and with no ball of ours to play (the opponents' restart)
    REQUIRE(border({-4.0, 5.1}, Eigen::Vector2d(2.0, 4.5)) == -0.3);
    REQUIRE(border({2.0, 6.2}, Eigen::Vector2d(2.0, 6.0)) == -0.3);
    REQUIRE(border({2.0, 4.9}, std::nullopt) == -0.3);
    // On the field already, such as the goalie on its line for a penalty kick
    REQUIRE(border({7.0, 0.0}, std::nullopt) == 0.0);
}

TEST_CASE("Robots walk straight in from the touchline before they turn off", "[WalkToFieldPosition][KeepOut]") {
    using module::strategy::keep_out::walk_on;
    REQUIRE(walk_on({5.0, 4.8}, {1.2, 2.8}, 9.0, 1.0).isApprox(Eigen::Vector2d(5.0, 3.0)));
    REQUIRE(walk_on({5.0, -4.8}, {1.2, -2.8}, 9.0, 1.0).isApprox(Eigen::Vector2d(5.0, -3.0)));
    REQUIRE(walk_on({5.0, 3.4}, {1.2, 2.8}, 9.0, 1.0) == Eigen::Vector2d(1.2, 2.8));
}

TEST_CASE("A robot over the line comes back in, past the ball rather than through it", "[WalkToFieldPosition]") {
    using Eigen::Vector2d;
    namespace ko = module::strategy::keep_out;
    REQUIRE_FALSE(ko::come_in(Vector2d(3.0, 4.4), std::nullopt, 14.0, 9.0));
    // Nothing in the way: straight in
    REQUIRE((*ko::come_in(Vector2d(3.0, 5.3), Vector2d(-6.0, 0.0), 14.0, 9.0) - Vector2d(3.0, 4.1)).norm() < 1e-9);
    // From behind a ball on a line or in a corner, walk it through
    for (const Vector2d& ball : {Vector2d(-1.0, 4.47), Vector2d(7.0, -4.5), Vector2d(-7.0, 4.5), Vector2d(7.0, 3.0)}) {
        for (const Vector2d& off : {Vector2d(0.05, 0.4), Vector2d(-0.3, 0.45), Vector2d(0.45, 0.2)}) {
            Vector2d robot =
                ball + Vector2d(std::copysign(off.x(), off.x() * ball.x()), std::copysign(off.y(), ball.y()));
            double nearest = 9.0;
            int steps      = 0;
            for (auto in = ko::come_in(robot, ball, 14.0, 9.0); in && steps < 200; ++steps) {
                robot += (*in - robot).normalized() * std::min(0.05, (*in - robot).norm());
                nearest = std::min(nearest, (robot - ball).norm());
                in      = ko::come_in(robot, ball, 14.0, 9.0);
            }
            CAPTURE(ball.transpose(), off.transpose(), steps, nearest);
            REQUIRE(steps < 60);
            REQUIRE(nearest > 0.3);
        }
    }
}
