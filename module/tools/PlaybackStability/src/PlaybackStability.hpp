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

#ifndef MODULE_TOOLS_PLAYBACKSTABILITY_HPP
#define MODULE_TOOLS_PLAYBACKSTABILITY_HPP

#include <nuclear>

namespace module::tools {

    /// Stability from replayed Sensors, mirroring GetUpPlanner and SimK1GetUp
    class PlaybackStability : public NUClear::Reactor {
    private:
        // GetUpPlanner fallen_angle and SimK1GetUp completion thresholds
        static constexpr double FALLEN_ANGLE        = 0.95;
        static constexpr double UPRIGHT_ANGLE       = 0.35;
        static constexpr double UPRIGHT_TIME        = 2.0;
        static constexpr double SETTLED_GYRO        = 0.5;
        static constexpr double KNEE_EXTENDED_ANGLE = 0.9;

        bool fallen       = false;
        bool was_upright  = false;
        double upright_since = 0.0;

    public:
        explicit PlaybackStability(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::tools

#endif  // MODULE_TOOLS_PLAYBACKSTABILITY_HPP
