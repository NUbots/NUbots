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
#include "WalkKeeper.hpp"

#include <algorithm>
#include <cmath>

#include "extension/Configuration.hpp"

#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/skill/Keep.hpp"
#include "message/skill/Walk.hpp"

namespace module::skill {
    using extension::Configuration;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::skill::Keep;
    using WalkTask = message::skill::Walk;

    WalkKeeper::WalkKeeper(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {
        on<Configuration, Sync<WalkKeeper>>("WalkKeeper.yaml").then([this](const Configuration& config) {
            max_speed        = config["max_speed"].as<double>();
            max_acceleration = config["max_acceleration"].as<double>();
            horizon          = config["horizon"].as<double>();
            track_timeout    = config["track_timeout"].as<double>();
            deadband         = config["deadband"].as<double>();
            approach_speed   = config["approach_speed"].as<double>();
            if (!(max_speed >= 0 && max_acceleration > 0 && horizon > 0 && track_timeout > 0 && deadband >= 0
                  && approach_speed > 0)
                || !std::isfinite(max_speed + max_acceleration + horizon + track_timeout + deadband + approach_speed)) {
                log<ERROR>("Invalid WalkKeeper limits; holding position");
                max_speed = lateral = 0.0;
                max_acceleration    = 1.0;
            }
        });

        on<Start<Keep>, Sync<WalkKeeper>>().then([this] {
            lateral   = 0.0;
            last_tick = NUClear::clock::now();
        });

        on<Provide<Keep>,
           Needs<WalkTask>,
           Every<50, Per<std::chrono::seconds>>,
           Optional<With<Ball>>,
           With<Sensors>,
           Sync<WalkKeeper>>()
            .then([this](const RunReason& reason, const std::shared_ptr<const Ball>& ball, const Sensors& sensors) {
                if (reason != RunReason::OTHER_TRIGGER) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }
                const auto now   = NUClear::clock::now();
                double requested = 0.0;
                if (ball && ball->confidence > 0.0 && ball->rBWw.allFinite() && ball->vBw.allFinite()) {
                    const double age = std::chrono::duration<double>(now - ball->time_of_measurement).count();
                    const Eigen::Isometry3d Hrw    = sensors.Hrw;
                    const Eigen::Vector3d position = Hrw * Eigen::Vector3d(ball->rBWw);
                    const Eigen::Vector3d velocity = Hrw.linear() * Eigen::Vector3d(ball->vBw);
                    if (age >= 0.0 && age <= track_timeout && position.x() > 0.0 && velocity.x() < -approach_speed) {
                        const double arrival = -position.x() / velocity.x();
                        if (arrival <= horizon) {
                            const double crossing = position.y() + arrival * velocity.y();
                            const double distance = std::max(0.0, std::abs(crossing) - deadband);
                            requested             = std::copysign(std::min(max_speed, distance / arrival), crossing);
                        }
                    }
                }
                const double dt   = std::clamp(std::chrono::duration<double>(now - last_tick).count(), 0.0, 0.05);
                last_tick         = now;
                const double step = max_acceleration * dt;
                lateral += std::clamp(requested - lateral, -step, step);
                emit<Task>(std::make_unique<WalkTask>(Eigen::Vector3d(0.0, lateral, 0.0)));
            });
    }
}  // namespace module::skill
