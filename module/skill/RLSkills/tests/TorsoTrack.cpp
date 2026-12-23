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
#include "ball_skill/TorsoTrack.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using namespace module::skill::ball_skill;

TEST_CASE("The torso is found where it was when an image was taken", "[BallSkill]") {
    TorsoTrack torso;
    REQUIRE_FALSE(torso.at(5.0).has_value());
    // Walking along x at 1 m/s for 2 s
    for (int i = 0; i <= 200; ++i) {
        torso.add(4.0 + 0.01 * i, Eigen::Vector2d(0.01 * i, 0.0));
    }
    REQUIRE(torso.at(5.84)->x() == Approx(1.84).margin(0.006));
    // Newer than the last pose, and older than the second kept: the nearest there is
    REQUIRE(torso.at(7.0)->x() == Approx(2.0));
    REQUIRE(torso.at(4.0)->x() == Approx(1.0).margin(0.02));
    // A time that goes backwards is left out
    torso.add(5.0, Eigen::Vector2d(9.0, 9.0));
    REQUIRE(torso.at(6.0)->x() == Approx(2.0));
}
