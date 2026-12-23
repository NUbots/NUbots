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
#include "ball_skill/Observation.hpp"

#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using namespace module::skill::ball_skill;

namespace {

    Frame frame_of(float v) {
        Frame f{};
        f.gyro.fill(v);
        f.gravity.fill(v);
        f.q.fill(v);
        f.dq.fill(v);
        f.action.fill(v);
        f.command.fill(v);
        f.ball.fill(v);
        return f;
    }

}  // namespace

TEST_CASE("The ball-skill input is 234 numbers", "[BallSkill]") {
    REQUIRE(INPUT_SIZE == 234);
}

TEST_CASE("The first step fills the history, later steps shift it, oldest first", "[BallSkill]") {
    Observation history;
    history.push(frame_of(1.0f));
    auto obs = history.input();
    REQUIRE(obs.size() == INPUT_SIZE);
    for (const float v : obs) {
        REQUIRE(v == 1.0f);
    }

    history.push(frame_of(2.0f));
    history.push(frame_of(3.0f));
    obs = history.input();
    // gyro term: steps 1, 2, 3 (three numbers each), then gravity's
    REQUIRE(obs[0] == 1.0f);
    REQUIRE(obs[3] == 2.0f);
    REQUIRE(obs[6] == 3.0f);
    REQUIRE(obs[9] == 1.0f);
    // the ball term is last: 4 numbers per step
    REQUIRE(obs[INPUT_SIZE - 12] == 1.0f);
    REQUIRE(obs[INPUT_SIZE - 8] == 2.0f);
    REQUIRE(obs[INPUT_SIZE - 4] == 3.0f);
    // the command term sits before the ball: 2 numbers per step
    REQUIRE(obs[INPUT_SIZE - 12 - 6] == 1.0f);
    REQUIRE(obs[INPUT_SIZE - 12 - 2] == 3.0f);

    history.push(frame_of(4.0f));
    obs = history.input();
    REQUIRE(obs[0] == 2.0f);
    REQUIRE(obs[6] == 4.0f);

    history.reset();
    history.push(frame_of(5.0f));
    REQUIRE(history.input()[0] == 5.0f);
}
