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
#include "ball_skill/CommandLimits.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

using Catch::Approx;
using namespace module::skill::ball_skill;

TEST_CASE("Commands are clamped to the trained ranges", "[BallSkill]") {
    CommandLimits limits;
    limits.dribble_min     = 0.4;
    limits.dribble_max     = 1.8;
    limits.kick_min        = 2.0;
    limits.kick_max        = 7.0;
    limits.kick_angle      = 135.0 * M_PI / 180.0;
    limits.shot_speed      = 4.5;
    limits.shot_angle      = 45.0 * M_PI / 180.0;
    limits.first_touch_min = 0.5;
    limits.first_touch_max = 1.2;
    limits.first_pass_min  = 2.0;
    limits.first_pass_max  = 4.0;

    // A dribble under half the minimum is a hold, otherwise the speed is kept within 0.4 to 1.8
    REQUIRE(limits.dribble(Eigen::Vector2d(0.1, 0.0)).isZero());
    REQUIRE(limits.dribble(Eigen::Vector2d(0.3, 0.0)).x() == Approx(0.4));
    const Eigen::Vector2d fast = limits.dribble(Eigen::Vector2d(0.0, -2.5));
    REQUIRE(fast.norm() == Approx(1.8));
    REQUIRE(fast.y() == Approx(-1.8));

    // A shot over 4.5 m/s is kept within 45 degrees of the heading
    const Eigen::Vector2d shot = limits.kick(Eigen::Vector2d(0.0, 8.0));
    REQUIRE(shot.norm() == Approx(7.0));
    REQUIRE(std::atan2(shot.y(), shot.x()) == Approx(M_PI / 4.0));
    // A pass within 135 degrees, and at least 2 m/s
    const Eigen::Vector2d pass = limits.kick(Eigen::Vector2d(std::cos(3.0), std::sin(3.0)));
    REQUIRE(pass.norm() == Approx(2.0));
    REQUIRE(std::atan2(pass.y(), pass.x()) == Approx(3.0 * M_PI / 4.0));
    // No direction at all: straight ahead
    REQUIRE(limits.kick(Eigen::Vector2d::Zero()).x() == Approx(2.0));

    REQUIRE(limits.first_touch(Eigen::Vector2d(0.0, 3.0)).y() == Approx(1.2));
    REQUIRE(limits.first_pass(Eigen::Vector2d(-1.0, 0.0)).x() == Approx(-2.0));
}
