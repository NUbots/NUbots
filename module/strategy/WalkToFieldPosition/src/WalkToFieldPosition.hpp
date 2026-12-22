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
#ifndef MODULE_STRATEGY_WALKTOFIELDPOSITION_HPP
#define MODULE_STRATEGY_WALKTOFIELDPOSITION_HPP

#include <nuclear>
#include <optional>

#include "extension/Behaviour.hpp"

namespace module::strategy {

    class WalkToFieldPosition : public ::extension::behaviour::BehaviourReactor {
    private:
        struct Config {
            /// @brief Error threshold for stopping the robot.
            double stop_threshold = 0.0;
            /// @brief Error threshold for resuming walking.
            double stopped_threshold = 0.0;
            /// @brief How far outside the field's lines a target may be (m)
            double field_border = 0.0;
            /// @brief A robot over a line comes straight back in, unless it is this near a ball it may play (m)
            double beside_ball = 0.0;
            /// @brief Standing at a target, a robot nearer than this is made way for (m)
            double make_way_distance = 0.0;
            /// @brief ...unless the ball is nearer than this (m)
            double hold_ground_distance = 0.0;
            /// @brief Kept from the ball beyond the centre circle's radius while the opponents take a restart (m)
            double ball_margin = 0.0;
            /// @brief Kept outside a penalty area that is out of bounds then (m)
            double area_margin = 0.0;
            /// @brief How far straight in from a touchline to walk before turning off, as the teams walk on (m)
            double walk_on_entry = 0.0;
            /// @brief How long the goalie lets the others walk on first
            NUClear::clock::duration walk_on_goalie_wait{};
        } cfg;

        /// @brief When the teams were last told to walk on, while they still are
        std::optional<NUClear::clock::time_point> ready_since{};

        /// @brief The current threshold to use for stopping the robot.
        double current_threshold = 0.0;

        /// @brief Whether we are somewhere the rules don't allow during the opponents' restart, and moving out of it
        bool clearing = false;

    public:
        /// @brief Called by the powerplant to build and setup the WalkToFieldPosition reactor.
        explicit WalkToFieldPosition(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::strategy

#endif  // MODULE_STRATEGY_WALKTOFIELDPOSITION_HPP
