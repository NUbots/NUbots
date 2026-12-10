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

#include "../src/pass_options.hpp"

using namespace module::purpose::pass_options;

namespace {
    const FieldSize FIELD{14.0, 9.0, 1.0, 4.0};
    const Config CFG{};
}  // namespace

TEST_CASE("In the opponents' half, two players stand ahead of the ball and out to either side", "[PassOptions]") {
    const Vec2 ball(-1.0, 0.0);
    const auto s = spots(ball, 2, CFG, FIELD);
    REQUIRE(s.size() == 2);
    for (const auto& spot : s) {
        REQUIRE(spot.x() < ball.x() - 1.0);  // nearer the goal we attack (-x)
        REQUIRE(std::abs(spot.y()) > 1.5);
    }
    REQUIRE(s[0].y() * s[1].y() < 0.0);  // one either side
}

TEST_CASE("In our own half, the second player is a safety behind the ball", "[PassOptions]") {
    const Vec2 ball(2.0, 0.5);
    const auto s = spots(ball, 2, CFG, FIELD);
    REQUIRE(s[0].x() < ball.x());
    REQUIRE(s[1].x() > ball.x() + 1.0);
}

TEST_CASE("Spots stay on the field, out of the goal area and away from the ball", "[PassOptions]") {
    for (const Vec2 ball : {Vec2(-6.5, 4.2), Vec2(6.5, -4.2), Vec2(-6.0, 0.0), Vec2(0.0, 0.0)}) {
        for (const auto& s : spots(ball, 4, CFG, FIELD)) {
            REQUIRE(std::abs(s.x()) <= 7.0 - CFG.field_margin + 1e-9);
            REQUIRE(std::abs(s.y()) <= 4.5 - CFG.field_margin + 1e-9);
            REQUIRE_FALSE(
                (s.x() < -7.0 + 1.0 + CFG.goal_area_margin - 1e-9 && std::abs(s.y()) < 2.0 + CFG.goal_area_margin));
            REQUIRE((s - ball).norm() >= CFG.min_ball_distance - 1e-6);
        }
    }
}

TEST_CASE("Players take the spots nearest them, whatever order they are listed in", "[PassOptions]") {
    const std::vector<Vec2> s{Vec2(-3.0, 2.0), Vec2(-3.0, -2.0)};
    const auto a = assign({{2, Vec2(-2.5, -2.0)}, {4, Vec2(-2.5, 2.0)}}, s);
    const auto b = assign({{4, Vec2(-2.5, 2.0)}, {2, Vec2(-2.5, -2.0)}}, s);
    REQUIRE(a.at(2) == s[1]);
    REQUIRE(a.at(4) == s[0]);
    REQUIRE(a == b);
}
