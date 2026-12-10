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

#include <nuclear>

#include "extension/Behaviour.hpp"

#include "play_ball.hpp"

namespace module::strategy {

    class PlayBall : public ::extension::behaviour::BehaviourReactor {
    private:
        struct Config {
            /// A ball estimate older than this (s) is not used: the robot walks to where it was last seen
            double ball_timeout = 2.0;
        } cfg;

        /// The ball-playing state machine
        play_ball::Logic logic{};

        /// When the last step ran, for its dt
        std::optional<NUClear::clock::time_point> last_step{};

        /// The phase the last step ended in, to log changes
        play_ball::Phase last_phase = play_ball::Phase::APPROACH;

        /// Whether the last step was walking to meet a pass, to log changes
        bool last_intercepting = false;

    public:
        /// @brief Called by the powerplant to build and setup the PlayBall reactor.
        explicit PlayBall(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::strategy

#endif  // MODULE_STRATEGY_PLAYBALL_HPP
