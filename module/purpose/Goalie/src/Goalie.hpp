/*
 * MIT License
 *
 * Copyright (c) 2023 NUbots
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
#ifndef MODULE_PURPOSE_GOALIE_HPP
#define MODULE_PURPOSE_GOALIE_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nuclear>
#include <optional>

#include "extension/Behaviour.hpp"

#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/support/FieldDescription.hpp"

namespace module::purpose {

    class Goalie : public ::extension::behaviour::BehaviourReactor {
    private:
        /// @brief Stores configuration values
        struct Config {
            /// @brief The distance from a robot to consider it equidistant, to consider error
            double equidistant_threshold = 0.0;
            /// @brief The distance from the ball to consider it in possession
            double ball_threshold = 0.0;
            /// @brief The distance in front of the goal line the goalie waits at by default
            double waiting_distance_from_line = 0.0;
            /// @brief The minimum distance to keep from the goal posts while strafing along the goal line
            double goal_post_clearance = 0.0;
            /// @brief How far forward of the goal line the goalie bows at the widest point of its strafe
            double strafe_curve_depth = 0.0;
            /// @brief Maximum time to stand still and look around waiting for localisation to converge
            std::chrono::seconds localise_timeout{0};
            /// @brief Guard the goal with the goalkeeper policy (skill::Keep) instead of strafing with the walk
            bool use_keep_policy = false;
            /// @brief With the keeper policy, still leave the goal to attack the ball when closest to it
            bool keep_attack_when_closest = false;
            /// @brief Act as a field player when no teammates are heard (off for solo testing)
            bool field_player_without_teammates = false;
            /// Loose-ball clearing with the keeper policy: while a slow ball sits in our penalty area and no opponent
            /// is near it, hand over from skill::Keep to Attack (walk around the ball and play it up the field)
            struct {
                bool enabled = false;
                /// Ball speed (m/s) below which a ball in the area counts as loose
                double enter_speed = 0.3;
                /// While clearing, keep going until the ball is faster than this (m/s)
                double exit_speed = 1.0;
                /// A ball moving towards our goal line faster than this (m/s) is a shot: keep goal instead
                double shot_speed = 0.6;
                /// While clearing, the area grows by this much (m) so the hand-back does not flicker
                double exit_margin = 0.3;
                /// No clearing when an opponent is within this distance (m) of the ball
                double opponent_distance = 1.0;
                /// Ball measurements older than this (s) do not start or continue a clearance
                double ball_timeout = 2.0;
            } clear;
        } cfg;

        /// True while handing over to Attack to clear a loose ball from our penalty area
        bool clearing = false;

        /// Whether to clear a loose ball now (updates `clearing`, with hysteresis)
        bool should_clear(const message::localisation::Ball& ball,
                          const message::localisation::Robots* robots,
                          const message::localisation::Field& field,
                          const message::support::FieldDescription& fd);

        /// @brief When the robot started standing still and looking around to localise, unset when localised
        std::optional<NUClear::clock::time_point> look_around_start{};

    public:
        /// @brief Called by the powerplant to build and setup the Goalie reactor.
        explicit Goalie(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::purpose

#endif  // MODULE_PURPOSE_GOALIE_HPP
