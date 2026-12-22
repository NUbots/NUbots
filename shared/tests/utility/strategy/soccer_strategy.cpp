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
#include "utility/strategy/soccer_strategy.hpp"

#include <catch2/catch_test_macros.hpp>

using utility::strategy::goalie_plays_ball;

TEST_CASE("The goalie goes for the ball in our third only, and keeps one it has a little further out", "[Goalie]") {
    const double length = 14.0;  // our third starts at x = 2.33
    REQUIRE(goalie_plays_ball(3.0, length));
    REQUIRE_FALSE(goalie_plays_ball(2.0, length));
    REQUIRE_FALSE(goalie_plays_ball(-3.0, length));
    REQUIRE(goalie_plays_ball(2.0, length, 1.0));
    REQUIRE_FALSE(goalie_plays_ball(1.0, length, 1.0));
}

TEST_CASE("The goalie takes our goal kicks, and no other restart", "[Goalie]") {
    using utility::strategy::goalie_takes_restart;
    REQUIRE(goalie_takes_restart(true, 6.0, 14.0));
    REQUIRE_FALSE(goalie_takes_restart(false, 6.0, 14.0));
    // Once the ball has gone up the field it is not the goalie's any more, though the mode can outlast the kick
    REQUIRE_FALSE(goalie_takes_restart(true, 0.0, 14.0));
}

TEST_CASE("Two robots can't both be about to pass to each other", "[Strategy]") {
    using utility::strategy::can_be_passer;
    const double a = 1.0, b = 3.0;
    REQUIRE(can_be_passer(a, b));
    REQUIRE_FALSE(can_be_passer(b, a));
    REQUIRE_FALSE(can_be_passer(a, a));
}

TEST_CASE("At a penalty kick only the kicker is in the penalty area or in front of the ball", "[Strategy]") {
    using utility::strategy::penalty_position;
    // 14 m field, mark 2.1 m and area 3 m from the goal line
    const auto place = [](bool ours, bool kicker, int side) {
        return penalty_position(ours, kicker, side, 14.0, 2.1, 3.0, 0.5);
    };
    // The kicker is behind the ball at (-4.9, 0), clear of it
    REQUIRE(place(true, true, 1).x() > -4.9 + 0.5);
    REQUIRE(place(true, true, 1).y() == 0.0);
    for (const int side : {-1, 1}) {
        REQUIRE(place(true, false, side).x() > -4.0);
        REQUIRE(place(false, false, side).x() < 4.0);
    }
    REQUIRE((place(false, false, 1) - place(false, false, -1)).norm() > 2.0);
}

TEST_CASE("Formation slots are the player numbers in a full team, and fill from the front in a smaller one",
          "[Strategy]") {
    using utility::strategy::formation_slot;
    for (const int id : {2, 3, 4, 5}) {
        REQUIRE(formation_slot(id, {2, 3, 4, 5}) == id);
        // The team isn't known
        REQUIRE(formation_slot(id, {}) == id);
    }
    // Three players, number 2 the goalie: a kicker and a receiver
    REQUIRE(formation_slot(3, {1, 3}) == 5);
    REQUIRE(formation_slot(1, {1, 3}) == 4);
}
