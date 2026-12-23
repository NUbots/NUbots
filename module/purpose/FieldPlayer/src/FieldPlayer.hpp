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
        /// When a teammate last announced a pass to this robot
        NUClear::clock::time_point told_of_pass{};
        /// When this robot last kicked a pass to a teammate
        NUClear::clock::time_point passed{};
        /// This robot was the one going for the ball last step
        bool last_owner_self = false;
        /// The opponents will have the ball, as of the last step
        bool opponents_have_ball = false;
        /// The only player besides the attacker and goalie should defend, as of the last step
        bool lone_defending = false;
        /// The kick-off is ours, as the game controller said in ready and set
        bool kick_off_ours = false;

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
            /// @brief Distance everyone but the kicker keeps outside the penalty area at a penalty kick (m)
            double penalty_margin = 0.0;
            /// @brief Player IDs that have a formation slot per mode, used to check if Formation can handle READY
            std::map<std::string, std::set<int>> formation_player_ids{};
            /// @brief The maximum cost for a localisation to be considered valid
            double max_localisation_cost = 0.0;
            /// @brief Whether to search around the field if the robot's localisation cost is high
            bool search_when_lost = false;
            /// @brief Maximum time to stand still and look around waiting for localisation to converge
            std::chrono::seconds localise_timeout{0};
            /// @brief Rolling deceleration of the ball (m/s^2), to follow a rolling ball to where a robot can meet it
            double ball_rolling_decel = 0.0;
            /// @brief A ball slower than this (m/s) is ranked by where it is
            double ball_rolling_min_speed = 0.0;
            /// @brief How long (s) strategy::PlayBall's committed state (the robot has the ball, is receiving a pass or
            /// kicking) keeps the robot the attacker after it was last emitted
            double committed_timeout = 0.0;
            /// How long after a teammate last announced a pass to this robot it still expects it (s)
            double pass_expect_time = 0.0;
            /// ...and at most, while the ball rolls: until then it is the receiver's, and not the passer's (s)
            double pass_follow_time = 0.0;
            /// The robot that has the ball keeps it unless another can have it this much sooner (s)
            double ownership_switch_margin = 0.0;
            /// @brief Rank who attacks by who can have the ball soonest, and keep one robot on it until it is done with
            /// it (for strategy::PlayBall). Otherwise by who can line up a kick soonest.
            bool attack_by_ownership = false;
            /// @brief Players that are not attacking or defending Support in open play. Otherwise they hold the
            /// Formation.
            bool support_in_open_play = false;
            /// @brief How long (s) opponents take to react, added to their time to the ball
            double opponent_reaction = 0.0;
            /// @brief The opponents have the ball when they can be at it this much sooner than we can (s)
            double opponents_first_margin = 0.0;
            /// @brief A lone defender keeps defending until the ball is this far out of our third (m)
            double lone_defend_hysteresis = 0.0;
        } cfg;

        /// @brief Whether the last purpose decision was formation, so moving into formation is only logged once
        bool in_formation = false;

        /// @brief When the robot started standing still and looking around to localise, unset when localised
        std::optional<NUClear::clock::time_point> look_around_start{};

    public:
        /// @brief Called by the powerplant to build and setup the FieldPlayer reactor.
        explicit FieldPlayer(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::purpose

#endif  // MODULE_FIELDPLAYER_HPP
