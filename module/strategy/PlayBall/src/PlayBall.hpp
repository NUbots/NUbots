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
#ifndef MODULE_STRATEGY_PLAYBALL_HPP
#define MODULE_STRATEGY_PLAYBALL_HPP

#include <atomic>
#include <nuclear>

#include "play_ball.hpp"

#include "extension/Behaviour.hpp"

#include "message/input/GameState.hpp"

namespace module::strategy {

    class PlayBall : public ::extension::behaviour::BehaviourReactor {
    private:
        struct Config {
            /// A ball estimate older than this (s) is not used: the robot walks to where it was last seen
            double ball_timeout = 2.0;
            /// The ball is still where a restart is taken from within this distance of it (m)
            double restart_kicked_speed = 1.0;
            /// @brief How far the ball must have moved for a touch or kick to have taken the restart (m)
            double restart_touch_moved = 0.15;
            /// @brief A set play's spot is where the ball is this long after it is called, once it has been placed (s)
            double restart_place_time = 0.0;
            /// @brief How far from its spot the ball has been taken when the restart is over, however it got there (m)
            double restart_dribble_radius = 2.0;
            /// @brief How near the centre spot the ball must be for a kick-off, and how far from it one is over (m)
            double restart_ball_radius = 0.5;
            /// Dribble through planning::MPCDribblePath's DribbleTo rather than commanding the policy directly
            bool dribble_planner = false;
            /// Distance (m) ahead of the ball, along the chosen direction, that the planner is asked to dribble to
            double dribble_target_distance = 3.0;
        } cfg;

        /// The ball-playing state machine
        play_ball::Logic logic{};

        /// When the last step ran, for its dt
        std::optional<NUClear::clock::time_point> last_step{};

        /// The phase the last step ended in, to log changes
        play_ball::Phase last_phase = play_ball::Phase::APPROACH;
        /// @brief The fastest the ball has gone since the kick started (m/s), for the log
        double kick_ball_speed = 0.0;

        /// Whether the last step was walking to meet a pass, to log changes
        bool last_intercepting = false;
        /// Kick-off state last logged
        play_ball::World::Restart last_restart = play_ball::World::Restart::NONE;
        /// @brief Whether the last step was keeping off the ball after a restart, to log changes
        bool last_waiting = false;
        /// @brief Whether the last step was standing off an opponent that has the ball, to log changes
        bool last_standing_off = false;
        /// Our restart under way, and where the ball was when it was called
        play_ball::World::Restart restart = play_ball::World::Restart::NONE;
        /// @brief Where the ball was when our restart was called (m, field frame)
        Eigen::Vector2d restart_spot = Eigen::Vector2d::Zero();
        /// @brief How long ago our restart was called (s)
        double restart_age = 0.0;
        /// The set play mode whose restart has been taken (not taken again while it lasts)
        message::input::GameState::Mode::Value taken_mode = message::input::GameState::Mode::UNKNOWN_MODE;
        /// The mode the restart under way was called in
        message::input::GameState::Mode::Value restart_mode = message::input::GameState::Mode::UNKNOWN_MODE;
        /// Play has stopped since the last step. Noted apart from the steps, as they only run while this robot is the
        /// one going to the ball: the taker of the last restart may not be running while play is stopped
        std::atomic<bool> play_stopped{false};
        /// Receiver last logged as aimed at
        unsigned int last_aiming_at = 0;
        /// Passer last logged as ready for
        unsigned int last_ready_for = 0;
        /// Teammate last logged as about to pass to this robot
        unsigned int last_expect_from = 0;
        /// @brief Whether the last step was playing a pass on first time, to log changes
        bool last_first_time = false;

    public:
        /// @brief Called by the powerplant to build and setup the PlayBall reactor.
        explicit PlayBall(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::strategy

#endif  // MODULE_STRATEGY_PLAYBALL_HPP
