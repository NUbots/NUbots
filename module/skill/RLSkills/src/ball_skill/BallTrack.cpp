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
#include "BallTrack.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <vector>

namespace module::skill::ball_skill {

    namespace {
        /// @brief Scales a position or velocity as in training
        float scaled(const double& v) {
            return static_cast<float>(std::clamp(v / 3.0, -4.0, 4.0));
        }
    }  // namespace

    void BallTrack::add(const double& image_time, const Eigen::Vector2d& rBTw) {
        // Training had a camera at 30 Hz or less: the same image again, or a faster source, adds nothing
        if (!detections.empty() && std::abs(image_time - detections.back().time) < MIN_INTERVAL) {
            return;
        }
        detections.push_back({image_time, rBTw});
        if (detections.size() > CAPACITY) {
            detections.pop_front();
        }
    }

    void BallTrack::check_jump(const double& now, const double& yaw) {
        if (last_heading && now - last_heading->time < 0.1
            && std::abs(std::remainder(yaw - last_heading->yaw, 2.0 * M_PI)) > 0.6) {
            detections.clear();
        }
        last_heading = Heading{now, yaw};
    }

    std::array<float, TRACK_DIM> BallTrack::input(const double& now, const double& yaw) const {
        double newest_age = 1e9;
        Eigen::Vector2d newest(0.0, 0.0);
        for (const auto& d : detections) {
            if (now - d.time < newest_age) {
                newest_age = now - d.time;
                newest     = d.rBTw;
            }
        }
        const Eigen::Rotation2Dd Rbw(-yaw);
        std::array<float, TRACK_DIM> out{};
        for (std::size_t i = 0; i < WINDOWS.size(); ++i) {
            // Detections the ball could not have come from are another ball, or this one picked up and played again
            std::vector<const Detection*> used{};
            for (const auto& d : detections) {
                const double age = now - d.time;
                const double gap = (d.rBTw - newest).norm();
                if (age <= WINDOWS[i] + 1e-6 && gap <= 0.4 + MAX_BALL_SPEED * (age - newest_age)) {
                    used.push_back(&d);
                }
            }
            float* o = out.data() + i * 6;
            o[4]     = static_cast<float>(used.size()) / 10.0f;
            o[5]     = static_cast<float>(std::min(newest_age, WINDOWS[i]));
            if (used.empty()) {
                continue;
            }
            double t_mean = 0.0;
            Eigen::Vector2d p_mean(0.0, 0.0);
            for (const auto* d : used) {
                t_mean += (d->time - now) / static_cast<double>(used.size());
                p_mean += d->rBTw / static_cast<double>(used.size());
            }
            double spread = RIDGE;
            Eigen::Vector2d cov(0.0, 0.0);
            for (const auto* d : used) {
                const double dt = d->time - now - t_mean;
                spread += dt * dt;
                cov += dt * (d->rBTw - p_mean);
            }
            const Eigen::Vector2d vBw  = cov / spread;
            const Eigen::Vector2d rBTb = Rbw * (p_mean - t_mean * vBw);
            const Eigen::Vector2d vBb  = Rbw * vBw;
            o[0]                       = scaled(rBTb.x());
            o[1]                       = scaled(rBTb.y());
            o[2]                       = scaled(vBb.x());
            o[3]                       = scaled(vBb.y());
        }
        return out;
    }

}  // namespace module::skill::ball_skill
