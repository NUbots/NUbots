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
#ifndef MODULE_SKILL_RLSKILLS_BALL_SKILL_CAMERA_HPP
#define MODULE_SKILL_RLSKILLS_BALL_SKILL_CAMERA_HPP

#include <Eigen/Geometry>
#include <optional>

namespace module::skill::ball_skill {

    /// @brief The head camera the policies' ball observation models: the head pitch link's frame {p} (x forward, y
    /// left, z up) with its origin moved, cut to a symmetric field of view and a range
    struct Camera {
        /// @brief Transform from the camera {c} to the head pitch link {p}
        Eigen::Isometry3d Hpc = Eigen::Isometry3d::Identity();
        /// @brief Position of the policies' camera in {p}, as trained (m)
        Eigen::Vector3d offset = Eigen::Vector3d::Zero();
        /// @brief Horizontal field of view (rad)
        double hfov = 0.0;
        /// @brief Vertical field of view (rad)
        double vfov = 0.0;
        /// @brief Furthest the ball is seen from (m)
        double range = 0.0;

        /// @brief Puts a point where the policies' camera would see it
        /// @param rBWw The point in the world
        /// @param Hcw Transform from the world to the camera {c}
        /// @return The point in the policies' camera frame
        [[nodiscard]] Eigen::Vector3d to_policy(const Eigen::Vector3d& rBWw, const Eigen::Isometry3d& Hcw) const;

        /// @brief Checks whether a point in the policies' camera frame is in its field of view and range
        [[nodiscard]] bool in_view(const Eigen::Vector3d& r) const;
    };

    /// @brief Finds the centre of the ball from the ray to it, where the ray crosses the plane at the ball's radius
    /// above the ground
    /// @param uBCc Direction of the ball from the camera, in the camera's frame
    /// @param Hcw Transform from the world to the camera
    /// @param ball_radius Radius of the ball (m)
    /// @return The centre of the ball in the world, or nothing if the ray does not reach the plane
    [[nodiscard]] std::optional<Eigen::Vector3d> ray_to_ball_centre(const Eigen::Vector3d& uBCc,
                                                                    const Eigen::Isometry3d& Hcw,
                                                                    const double& ball_radius);

}  // namespace module::skill::ball_skill

#endif  // MODULE_SKILL_RLSKILLS_BALL_SKILL_CAMERA_HPP
