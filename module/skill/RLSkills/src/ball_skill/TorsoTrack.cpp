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
#include "TorsoTrack.hpp"

#include <algorithm>
#include <cmath>

namespace module::skill::ball_skill {

    void TorsoTrack::add(const double& time, const Eigen::Vector2d& rTWw) {
        // A time that does not go forward would break the search
        if (!poses.empty() && time <= poses.back().time) {
            return;
        }
        poses.push_back({time, rTWw});
        while (time - poses.front().time > SPAN) {
            poses.pop_front();
        }
    }

    std::optional<Eigen::Vector2d> TorsoTrack::at(const double& time) const {
        const auto nearest = std::min_element(poses.begin(), poses.end(), [&](const Pose& a, const Pose& b) {
            return std::abs(a.time - time) < std::abs(b.time - time);
        });
        return nearest == poses.end() ? std::nullopt : std::make_optional(nearest->rTWw);
    }

}  // namespace module::skill::ball_skill
