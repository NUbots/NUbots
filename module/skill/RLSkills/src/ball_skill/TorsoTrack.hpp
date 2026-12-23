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
#ifndef MODULE_SKILL_RLSKILLS_BALL_SKILL_TORSO_TRACK_HPP
#define MODULE_SKILL_RLSKILLS_BALL_SKILL_TORSO_TRACK_HPP

#include <Eigen/Core>
#include <deque>
#include <optional>

namespace module::skill::ball_skill {

    /// @brief Where odometry had the torso over the last second, to put a late ball sighting where it was from the
    /// robot when its image was taken. The policies expect that: the K1's odometry reports x = y = 0 whenever one of
    /// our policies walks it, so they were trained without the robot's own steps since the image taken out, and only
    /// its turning is. Where odometry does work, as in NUSim, taking the steps out makes the dribble fail.
    class TorsoTrack {
    public:
        /// @brief Adds where the torso is
        /// @param time Time in seconds. One that does not go forward is left out.
        /// @param rTWw The torso's x, y in the world (m)
        void add(const double& time, const Eigen::Vector2d& rTWw);

        /// @brief Gets where the torso was
        /// @param time Time in seconds
        /// @return The torso's x, y in the world at the known time nearest to the one given, or nothing if none is
        /// known
        [[nodiscard]] std::optional<Eigen::Vector2d> at(const double& time) const;

    private:
        /// @brief Where the torso was at a time
        struct Pose {
            /// @brief Time in seconds
            double time = 0.0;
            /// @brief The torso's x, y in the world (m)
            Eigen::Vector2d rTWw = Eigen::Vector2d::Zero();
        };
        /// @brief How long poses are kept for (s)
        static constexpr double SPAN = 1.0;
        /// @brief The poses, oldest first
        std::deque<Pose> poses{};
    };

}  // namespace module::skill::ball_skill

#endif  // MODULE_SKILL_RLSKILLS_BALL_SKILL_TORSO_TRACK_HPP
