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

#include "PoseHistory.hpp"

#include <algorithm>
#include <iterator>

namespace utility::input {

    void PoseHistory::set_duration(const NUClear::clock::duration& new_duration) {
        const std::lock_guard<std::mutex> lock(mutex);
        duration = new_duration;
    }

    void PoseHistory::add(const NUClear::clock::time_point& timestamp, const Eigen::Isometry3d& pose) {
        const std::lock_guard<std::mutex> lock(mutex);
        samples.emplace_back(timestamp, pose);
        const auto cutoff = timestamp - duration;
        while (!samples.empty() && samples.front().first < cutoff) {
            samples.pop_front();
        }
    }

    std::optional<Eigen::Isometry3d> PoseHistory::nearest(const NUClear::clock::time_point& timestamp) const {
        const std::lock_guard<std::mutex> lock(mutex);

        if (samples.empty()) {
            return std::nullopt;
        }

        // Find the first sample that is not less than the requested timestamp
        auto after =
            std::lower_bound(samples.begin(), samples.end(), timestamp, [](const auto& sample, const auto& time) {
                return sample.first < time;
            });
        // If the requested timestamp is after the last sample, return the last sample
        if (after == samples.end()) {
            return std::prev(after)->second;
        }
        // If the requested timestamp is before the first sample, return the first sample
        if (after == samples.begin()) {
            return after->second;
        }
        // Pick whichever of the two straddling samples is closer in time
        const auto before = std::prev(after);
        return (after->first - timestamp) < (timestamp - before->first) ? after->second : before->second;
    }

}  // namespace utility::input
