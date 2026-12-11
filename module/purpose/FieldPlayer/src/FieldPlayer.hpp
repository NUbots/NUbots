/*
 * MIT License
 *
 * Copyright (c) 2025 NUbots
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
#ifndef MODULE_FIELDPLAYER_HPP
#define MODULE_FIELDPLAYER_HPP

#include <map>
#include <nuclear>
#include <optional>
#include <set>
#include <string>

#include "extension/Behaviour.hpp"

namespace module::purpose {

    class FieldPlayer : public ::extension::behaviour::BehaviourReactor {
    private:
        /// Until when a pass announced to this robot is expected
        NUClear::clock::time_point expecting_pass_until{};
        /// This robot was the one going for the ball last step
        bool last_owner_self = false;
        /// The kick-off is ours, as the game controller said in ready and set or when its countdown began
        bool kick_off_ours = false;
        /// The secondary time and phase of the last game state, to see a kick-off countdown restart while playing
        NUClear::clock::time_point last_secondary_time{};
        bool was_playing = false;
        /// Ready or set was seen since play last stopped, so kick_off_ours came from them
        bool ready_set_seen = false;

        /// @brief Stores configuration values
        struct Config {
            /// @brief The distance from the ball to consider it in possession
            double ball_threshold = 0.0;
            /// @brief The distance from a robot to consider it equidistant, to consider error
            double equidistant_threshold = 0.0;
            /// @brief The distance from the ball to consider it moved from the center position and in play for kickoff
            double ball_off_center_threshold = 0.0;
            /// @brief Assumed walking speed (m/s), used to rank who should attack - see fastest_to_ball_on_team
            double estimated_walk_speed = 0.0;
            /// @brief Assumed turning speed (rad/s), used alongside estimated_walk_speed
            double estimated_turn_speed = 0.0;
            /// @brief How far behind the ball (m) the attack approach point sits, for a straight kick run-up
            double approach_distance_behind_ball = 0.0;
            /// @brief Time difference (s) below which two robots are considered equally fast to attack
            double attack_equidistant_time_threshold = 0.0;
            /// @brief The offset to the center circle for the ready position.
            /// Avoids being in the center circle during another team's kickoff
            double center_circle_offset = 0.0;
            /// @brief Player IDs that have a formation slot per mode, used to check if Support can handle READY
            std::map<std::string, std::set<int>> formation_player_ids{};
            /// @brief The maximum cost for a localisation to be considered valid
            double max_localisation_cost = 0.0;
            /// @brief Whether to search around the field if the robot's localisation cost is high
            bool search_when_lost = false;
            /// @brief Maximum time to stand still and look around waiting for localisation to converge
            std::chrono::seconds localise_timeout{0};
            /// @brief Rolling deceleration of the ball (m/s^2). Who attacks is ranked by time to where a rolling ball
            /// will come to rest, so the robot a pass is played to takes over from the passer. 0 ranks by where it is
            double ball_rolling_decel = 0.0;
            /// @brief A ball slower than this (m/s) is ranked by where it is
            double ball_rolling_min_speed = 0.0;
            /// @brief How long (s) strategy::PlayBall's committed state (the robot has the ball, is receiving a pass or
            /// kicking) keeps the robot the attacker after it was last emitted
            double committed_timeout = 0.0;
            /// How long after a teammate last announced a pass to this robot it still expects it (s)
            double pass_expect_time = 0.0;
            /// The robot that has the ball keeps it unless another can have it this much sooner (s)
            double ownership_switch_margin = 0.0;
            /// @brief Whether the furthest-back player without the ball defends in open play. Off when Support's
            /// pass options are on, which keep a safety behind the ball themselves
            bool defend_in_open_play = true;
        } cfg;

        /// @brief Whether the last purpose decision was support, so switching to support is only logged once
        bool supporting = false;

        /// @brief When the robot started standing still and looking around to localise, unset when localised
        std::optional<NUClear::clock::time_point> look_around_start{};

    public:
        /// @brief Called by the powerplant to build and setup the FieldPlayer reactor.
        explicit FieldPlayer(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::purpose

#endif  // MODULE_FIELDPLAYER_HPP
