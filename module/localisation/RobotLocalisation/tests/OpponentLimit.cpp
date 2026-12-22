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
#include <initializer_list>
#include <optional>

#include "opponent_limit.hpp"

#include "message/input/GameState.hpp"

using message::input::GameState;
using module::localisation::opponent_limit;
using PenaltyReason = GameState::PenaltyReason;

namespace {
    GameState opponents(const std::initializer_list<PenaltyReason::Value>& reasons) {
        GameState state;
        for (const auto& reason : reasons) {
            GameState::Robot player;
            player.penalty_reason = reason;
            state.opponent.players.push_back(player);
        }
        return state;
    }
}  // namespace

TEST_CASE("There is no opponent limit without GameController data", "[RobotLocalisation]") {
    REQUIRE(opponent_limit(nullptr, 1) == std::nullopt);
    const GameState empty = opponents({});
    REQUIRE(opponent_limit(&empty, 1) == std::nullopt);
    const GameState bench = opponents({PenaltyReason::SUBSTITUTE, PenaltyReason::SUBSTITUTE});
    REQUIRE(opponent_limit(&bench, 1) == std::nullopt);
}

TEST_CASE("Substitutes and sent off opponents are not counted", "[RobotLocalisation]") {
    const GameState state = opponents(
        {PenaltyReason::UNPENALISED, PenaltyReason::UNPENALISED, PenaltyReason::SENT_OFF, PenaltyReason::SUBSTITUTE});
    REQUIRE(opponent_limit(&state, 0) == 2);
    REQUIRE(opponent_limit(&state, 1) == 3);
}

TEST_CASE("Opponents on a timed penalty are counted, as they come back on", "[RobotLocalisation]") {
    const GameState state =
        opponents({PenaltyReason::UNPENALISED, PenaltyReason::PICK_UP, PenaltyReason::PLAYER_PUSHING});
    REQUIRE(opponent_limit(&state, 1) == 4);
}
