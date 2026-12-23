/*
 * MIT License
 *
 * Copyright (c) 2021 NUbots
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
#ifndef MODULE_OUTPUT_OVERVIEW_HPP
#define MODULE_OUTPUT_OVERVIEW_HPP

#include <nuclear>

namespace module::output {

    class Overview : public NUClear::Reactor {
    private:
        /// @brief Time a ball was last detected, or the clock's epoch if one hasn't been seen yet
        NUClear::clock::time_point last_seen_ball;
        /// @brief Time a goal was last detected, or the clock's epoch if one hasn't been seen yet
        NUClear::clock::time_point last_seen_goal;

    public:
        /// @brief Called by the powerplant to build and setup the Overview reactor.
        explicit Overview(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::output

#endif  // MODULE_OUTPUT_OVERVIEW_HPP
