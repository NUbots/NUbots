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
#include "Camera.hpp"

#include <cmath>

namespace module::skill::ball_skill {

    Eigen::Vector3d Camera::to_policy(const Eigen::Vector3d& rBWw, const Eigen::Isometry3d& Hcw) const {
        const Eigen::Vector3d rBCc = Hcw * rBWw;
        const Eigen::Vector3d rBPp = Hpc * rBCc;
        return rBPp - offset;
    }

    bool Camera::in_view(const Eigen::Vector3d& r) const {
        if (r.x() <= 0.0) {
            return false;
        }
        const double azimuth   = std::atan2(r.y(), r.x());
        const double elevation = std::atan2(r.z(), r.x());
        return std::abs(azimuth) < hfov / 2.0 && std::abs(elevation) < vfov / 2.0 && r.norm() < range;
    }

    std::optional<Eigen::Vector3d> ray_to_ball_centre(const Eigen::Vector3d& uBCc,
                                                      const Eigen::Isometry3d& Hcw,
                                                      const double& ball_radius) {
        const Eigen::Isometry3d Hwc = Hcw.inverse();
        const Eigen::Vector3d uBCw  = Hwc.linear() * uBCc.normalized();
        const Eigen::Vector3d rCWw  = Hwc.translation();
        if (uBCw.z() > -1e-6) {
            return std::nullopt;
        }
        const double t = (ball_radius - rCWw.z()) / uBCw.z();
        if (t <= 0.0) {
            return std::nullopt;
        }
        return rCWw + t * uBCw;
    }

}  // namespace module::skill::ball_skill
