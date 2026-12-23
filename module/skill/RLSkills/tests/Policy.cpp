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
#include "ball_skill/Policy.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "utility/skill/policy.hpp"

using Catch::Approx;
using namespace module::skill::ball_skill;
using utility::skill::to_action;

TEST_CASE("mjlab joint names match JointIndexK1", "[BallSkill]") {
    REQUIRE(canonical("AAHead_yaw") == "head_yaw");
    REQUIRE(canonical("ALeft_Shoulder_Pitch") == "left_shoulder_pitch");
    REQUIRE(canonical("Right_Ankle_Roll") == "right_ankle_roll");
}

TEST_CASE("Joint targets convert to and from a policy's raw action", "[BallSkill]") {
    const double default_pose = 0.4;
    const double scale        = 0.464;
    const float action        = to_action(0.6, default_pose, scale);
    REQUIRE(default_pose + scale * action == Approx(0.6));
    REQUIRE(to_action(1.0, 0.0, 0.0) == 0.0f);
}
