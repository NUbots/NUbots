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

#include "message/booster/BoosterModeState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/skill/Keep.hpp"
#include "message/skill/Walk.hpp"

namespace module::skill {
    using extension::Configuration;
    using message::input::Sensors;
    using message::localisation::Ball;
    using KeepTask = message::skill::Keep;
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
            home_speed       = config["home_speed"].as<double>();
            turn_speed       = config["turn_speed"].as<double>();
            max_travel       = config["max_travel"].as<double>();
            if (!(max_speed >= 0 && max_acceleration > 0 && horizon > 0 && track_timeout > 0 && deadband >= 0
                  && approach_speed > 0 && home_speed >= 0 && turn_speed >= 0 && max_travel > 0)
                || !std::isfinite(max_speed + max_acceleration + horizon + track_timeout + deadband + approach_speed
                                  + home_speed + turn_speed + max_travel)) {
                log<ERROR>("Invalid WalkKeeper limits; holding position");
                max_speed = home_speed = turn_speed = lateral = 0.0;
                max_acceleration                              = 1.0;
                max_travel                                    = 0.0;
            }
        });

        on<Trigger<message::booster::BoosterModeState>, Sync<WalkKeeper>>().then(
            [this](const message::booster::BoosterModeState& mode) {
                const bool custom = mode.mode == message::booster::K1Mode::CUSTOM;
                if (custom != in_custom) {
                    home_in_world.reset();
                    lateral = 0.0;
                }
                in_custom = custom;
            });

        on<Start<KeepTask>, Sync<WalkKeeper>>().then([this] {
            home_in_world.reset();
            lateral   = 0.0;
            last_tick = NUClear::clock::now();
        });

        on<Provide<KeepTask>,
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
                const auto now              = NUClear::clock::now();
                const Eigen::Isometry3d Hrw = sensors.Hrw;
                if (!Hrw.matrix().allFinite() || now - sensors.timestamp > std::chrono::milliseconds(100)) {
                    lateral   = 0.0;
                    last_tick = now;
                    emit<Task>(std::make_unique<WalkTask>(Eigen::Vector3d::Zero()));
                    return;
                }
                if (!home_in_world) {
                    home_in_world = Hrw.inverse();
                }
                // Hrh expresses the starting stance in the current heading frame. Damping yaw drift keeps
                // a lateral step parallel to the goal line. All positions use local odometry.
                const Eigen::Isometry3d Hrh = Hrw * *home_in_world;
                const double heading_error  = std::atan2(Hrh.linear()(1, 0), Hrh.linear()(0, 0));
                const double yaw_rate       = max_speed > 0 && std::abs(heading_error) > 0.04
                                                  ? std::clamp(heading_error, -turn_speed, turn_speed)
                                                  : 0.0;
                const double home_y         = Hrh.translation().y();
                const double return_speed   = std::min(home_speed, max_speed);
                double requested = std::abs(home_y) > deadband ? std::clamp(home_y, -return_speed, return_speed) : 0.0;
                if (ball && ball->confidence > 0.0 && ball->rBWw.allFinite() && ball->vBw.allFinite()) {
                    const double age = std::chrono::duration<double>(now - ball->time_of_measurement).count();
                    const Eigen::Vector3d position = Hrw * Eigen::Vector3d(ball->rBWw);
                    const Eigen::Vector3d velocity = Hrw.linear() * Eigen::Vector3d(ball->vBw);
                    if (age >= 0.0 && age <= track_timeout && position.x() > 0.0 && velocity.x() < -approach_speed) {
                        const double arrival = -position.x() / velocity.x();
                        if (arrival <= horizon) {
                            const double crossing = std::clamp(position.y() + arrival * velocity.y(),
                                                               home_y - max_travel,
                                                               home_y + max_travel);
                            const double distance = std::max(0.0, std::abs(crossing) - deadband);
                            requested             = std::copysign(std::min(max_speed, distance / arrival), crossing);
                        }
                    }
                }
                const double dt   = std::clamp(std::chrono::duration<double>(now - last_tick).count(), 0.0, 0.05);
                last_tick         = now;
                const double step = max_acceleration * dt;
                lateral += std::clamp(requested - lateral, -step, step);
                emit<Task>(std::make_unique<WalkTask>(Eigen::Vector3d(0.0, lateral, yaw_rate)));
            });
    }
}  // namespace module::skill
