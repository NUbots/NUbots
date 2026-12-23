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
#ifndef MODULE_PURPOSE_FIELDPLAYER_ROLES_HPP
#define MODULE_PURPOSE_FIELDPLAYER_ROLES_HPP

#include <algorithm>
#include <limits>
#include <utility>
#include <vector>

/// The choices FieldPlayer makes about who does what. Every robot makes them for itself, from positions the team
/// shares.
namespace module::purpose::roles {

    /// Who goes for the ball: the player that can have it soonest. A player that already has it (an owner) keeps it
    /// unless another beats it by switch_margin (s). Times within tie_margin (s) go to the higher player id, as every
    /// robot agrees on that.
    /// @param times each candidate's player id and time to have the ball (s)
    /// @return the player id, or 0 with no candidates
    [[nodiscard]] inline unsigned int choose_attacker(const std::vector<std::pair<unsigned int, double>>& times,
                                                      const std::vector<unsigned int>& owners,
                                                      const double& switch_margin,
                                                      const double& tie_margin) {
        auto effective = [&](const std::pair<unsigned int, double>& c) {
            const bool owner = std::find(owners.begin(), owners.end(), c.first) != owners.end();
            return c.second - (owner ? switch_margin : 0.0);
        };
        double best_time = std::numeric_limits<double>::infinity();
        for (const auto& c : times) {
            best_time = std::min(best_time, effective(c));
        }
        unsigned int attacker = 0;
        for (const auto& c : times) {
            if (effective(c) - best_time < tie_margin) {
                attacker = std::max(attacker, c.first);
            }
        }
        return attacker;
    }

    /// Whether a pass one of us played is still on its way: for the first `least` (s) after it was played or last
    /// announced, and then for as long as the ball rolls faster than `rolling` (m/s), up to `most` (s). Until then it
    /// is its receiver's, however far there still is to run, and not the passer's.
    [[nodiscard]] inline bool pass_on_its_way(const double& since,
                                              const double& ball_speed,
                                              const double& least,
                                              const double& most,
                                              const double& rolling = 0.4) {
        return since < least || (since < most && ball_speed > rolling);
    }

    /// Whether the opponents will have the ball: they get to it `margin` (s) sooner than we do. Once they do, it stays
    /// so until we are at least as quick, so that the roles don't flicker.
    /// @param was the answer last time
    [[nodiscard]] inline bool opponents_first(const double& our_time,
                                              const double& their_time,
                                              const double& margin,
                                              const bool& was) {
        return their_time + (was ? 0.0 : margin) < our_time;
    }

    /// Whether the only player besides the attacker and the goalie defends rather than supports: when the opponents
    /// will have the ball, or it is in our third of the field. Once defending, the ball has to be `hysteresis` (m) out
    /// of our third to stop.
    /// @param ball_x the ball in field space, x towards our own goal
    /// @param was the answer last time
    [[nodiscard]] inline bool lone_player_defends(const double& ball_x,
                                                  const double& field_length,
                                                  const bool& opponents_have_ball,
                                                  const double& hysteresis,
                                                  const bool& was) {
        return opponents_have_ball || ball_x > field_length / 6.0 - (was ? hysteresis : 0.0);
    }

}  // namespace module::purpose::roles

#endif  // MODULE_PURPOSE_FIELDPLAYER_ROLES_HPP
