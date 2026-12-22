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

#ifndef MODULE_LOCALISATION_OPPONENT_LIMIT_HPP
#define MODULE_LOCALISATION_OPPONENT_LIMIT_HPP

#include <algorithm>
#include <cstddef>
#include <optional>

#include "message/input/GameState.hpp"

namespace module::localisation {

    /// @brief The most opponents worth tracking: those the GameController has in the game, plus some spare.
    /// Substitutes and players sent off are not in the game. Players on a timed penalty are, as they come back on.
    /// @param game_state The game state, null if there is none yet
    /// @param spare How many tracks to allow beyond the opponents in the game
    /// @return The limit, or nothing if the GameController has not said who is playing
    [[nodiscard]] inline std::optional<std::size_t> opponent_limit(const message::input::GameState* game_state,
                                                                   const std::size_t spare) {
        using PenaltyReason = message::input::GameState::PenaltyReason;
        if (game_state == nullptr) {
            return std::nullopt;
        }
        const auto& players = game_state->opponent.players;
        const auto in_game  = std::count_if(players.begin(), players.end(), [](const auto& player) {
            return player.penalty_reason != PenaltyReason::SUBSTITUTE
                   && player.penalty_reason != PenaltyReason::SENT_OFF;
        });
        if (in_game == 0) {
            return std::nullopt;
        }
        return static_cast<std::size_t>(in_game) + spare;
    }

}  // namespace module::localisation

#endif  // MODULE_LOCALISATION_OPPONENT_LIMIT_HPP
