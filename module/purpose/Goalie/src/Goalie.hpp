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

#include "utility/strategy/play_evaluation.hpp"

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
            /// @brief The minimum distance to keep inside the goal posts
            double goal_post_clearance = 0.0;
            /// @brief How far out from the middle of the goal, towards the ball, the goalie stands
            double distance_out = 0.0;
            /// @brief How near its place in front of the goal the goalie stops, and how far from it before it moves
            /// again
            double stop_threshold = 0.0;
            /// @brief How far from its place the goalie gets before it moves again
            double stopped_threshold = 0.0;
            /// @brief How far (m) out of our third the goalie keeps playing a ball it is already playing
            double play_hysteresis = 0.0;
            /// @brief Maximum time to stand still and look around waiting for localisation to converge
            std::chrono::seconds localise_timeout{0};
            /// @brief Whether, and where, the goalie comes up to be passed to while a teammate has the ball
            bool come_up = false;
            /// @brief Where the goalie comes up to
            utility::strategy::evaluation::GoalieUp up{};
            /// @brief How long the goalie stays up after a teammate last had the ball (s)
            double up_hold = 0.0;
            /// @brief How long a pass to the goalie is its to play: at least, and at most while it still rolls (s)
            double pass_expect_time = 0.0;
            /// @brief The longest a pass to the goalie that still rolls is its to play (s)
            double pass_follow_time = 0.0;
            /// @brief How long after strategy::PlayBall last had the ball the goalie keeps playing it (s)
            double committed_timeout = 0.0;
        } cfg;

        /// @brief When a teammate last said it has the ball, and when one last said it is passing to us
        NUClear::clock::time_point last_ours{};
        /// @brief When a teammate last said it is passing to us
        NUClear::clock::time_point told_of_pass{};
        /// @brief Whether the goalie has come up to be passed to
        bool up = false;

        /// @brief When the robot started standing still and looking around to localise, unset when localised
        std::optional<NUClear::clock::time_point> look_around_start{};
        /// @brief The goalie was playing the ball last step
        bool attacking = false;

        /// @brief Whether we are getting in front of a ball on its way into our goal
        bool saving = false;

    public:
        /// @brief Called by the powerplant to build and setup the Goalie reactor.
        explicit Goalie(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::purpose

#endif  // MODULE_PURPOSE_GOALIE_HPP
