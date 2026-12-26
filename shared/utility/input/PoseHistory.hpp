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

#ifndef UTILITY_INPUT_POSEHISTORY_HPP
#define UTILITY_INPUT_POSEHISTORY_HPP

#include <Eigen/Geometry>
#include <deque>
#include <mutex>
#include <nuclear>
#include <optional>
#include <utility>

namespace utility::input {

    /// @brief A short, thread-safe history of timestamped poses, such as a camera's Hcw, for matching against the
    /// capture time of a later measurement.
    class PoseHistory {
    public:
        /// @brief Sets how long samples are kept, measured back from the newest sample
        /// @param new_duration How long to keep samples
        void set_duration(const NUClear::clock::duration& new_duration);

        /// @brief Adds a sample and drops any that are older than the configured duration.
        /// Samples are expected to arrive in timestamp order.
        /// @param timestamp The time the pose was measured
        /// @param pose The pose at that time
        void add(const NUClear::clock::time_point& timestamp, const Eigen::Isometry3d& pose);

        /// @brief Finds the sample closest in time to the given timestamp
        /// @param timestamp The time to find a pose for
        /// @return The nearest pose, or nothing if the history is empty
        [[nodiscard]] std::optional<Eigen::Isometry3d> nearest(const NUClear::clock::time_point& timestamp) const;

    private:
        /// @brief Guards duration and samples
        mutable std::mutex mutex;
        /// @brief How long samples are kept, measured back from the newest sample
        NUClear::clock::duration duration{};
        /// @brief Timestamped poses, oldest first
        std::deque<std::pair<NUClear::clock::time_point, Eigen::Isometry3d>> samples;
    };

}  // namespace utility::input

#endif  // UTILITY_INPUT_POSEHISTORY_HPP
