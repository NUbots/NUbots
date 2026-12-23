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
#include "../src/roles.hpp"

#include <catch2/catch_test_macros.hpp>
#include <limits>

using namespace module::purpose::roles;

TEST_CASE("The player that can have the ball soonest attacks", "[Roles]") {
    REQUIRE(choose_attacker({{2, 3.0}, {3, 1.0}, {4, 5.0}}, {}, 0.6, 0.5) == 3);
    REQUIRE(choose_attacker({{2, 3.0}}, {}, 0.6, 0.5) == 2);
    REQUIRE(choose_attacker({}, {}, 0.6, 0.5) == 0);
}

TEST_CASE("Near-equal times go to the higher player id, whatever the order", "[Roles]") {
    REQUIRE(choose_attacker({{2, 1.0}, {3, 1.2}}, {}, 0.6, 0.5) == 3);
    REQUIRE(choose_attacker({{3, 1.2}, {2, 1.0}}, {}, 0.6, 0.5) == 3);
}

TEST_CASE("The player with the ball keeps it unless another is clearly quicker", "[Roles]") {
    REQUIRE(choose_attacker({{2, 2.0}, {3, 1.7}}, {2}, 0.6, 0.1) == 2);
    REQUIRE(choose_attacker({{2, 2.0}, {3, 1.0}}, {2}, 0.6, 0.1) == 3);
}

TEST_CASE("The opponents have the ball only when clearly quicker, and until we are as quick", "[Roles]") {
    REQUIRE_FALSE(opponents_first(2.0, 1.7, 0.5, false));
    REQUIRE(opponents_first(2.0, 1.0, 0.5, false));
    REQUIRE(opponents_first(2.0, 1.7, 0.5, true));
    REQUIRE_FALSE(opponents_first(2.0, 2.0, 0.5, true));
    REQUIRE_FALSE(opponents_first(2.0, std::numeric_limits<double>::infinity(), 0.5, true));
}

TEST_CASE("The only spare player defends our third and when the opponents have the ball", "[Roles]") {
    const double length = 9.0;  // our third starts at x = 1.5
    REQUIRE_FALSE(lone_player_defends(0.0, length, false, 0.5, false));
    REQUIRE(lone_player_defends(0.0, length, true, 0.5, false));
    REQUIRE(lone_player_defends(2.0, length, false, 0.5, false));
    // On the edge of our third it carries on with what it was doing
    REQUIRE_FALSE(lone_player_defends(1.2, length, false, 0.5, false));
    REQUIRE(lone_player_defends(1.2, length, false, 0.5, true));
}

TEST_CASE("A pass stays its receiver's while it rolls, but not for ever", "[Roles]") {
    REQUIRE(pass_on_its_way(1.0, 0.0, 3.0, 8.0));  // only just announced, not kicked yet
    REQUIRE(pass_on_its_way(5.0, 1.0, 3.0, 8.0));
    REQUIRE_FALSE(pass_on_its_way(5.0, 0.1, 3.0, 8.0));  // it has stopped: anyone's
    REQUIRE_FALSE(pass_on_its_way(9.0, 1.0, 3.0, 8.0));
}
