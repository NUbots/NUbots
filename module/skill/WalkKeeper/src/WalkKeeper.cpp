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
#include "message/localisation/Field.hpp"
#include "message/skill/Keep.hpp"
#include "message/skill/Walk.hpp"
#include "message/support/FieldDescription.hpp"

namespace module::skill {
    using extension::Configuration;
    using message::input::Sensors;
    using message::localisation::Ball;
    using KeepTask = message::skill::Keep;
    using WalkTask = message::skill::Walk;

    void WalkKeeper::update_crossing(const Eigen::Vector3d& position,
                                     const Eigen::Vector3d& velocity,
                                     double robot_x,
                                     double goal_x,
                                     double half_width,
                                     NUClear::clock::time_point measured,
                                     NUClear::clock::time_point now) {
        if (measured <= last_measurement) {
            return;
        }
        const double interval = std::chrono::duration<double>(measured - last_measurement).count();
        const double age      = std::chrono::duration<double>(now - measured).count();
        last_measurement      = measured;
        if (age < 0.0 || age > track_timeout || velocity.x() >= -approach_speed) {
            previous_crossing.reset();
            return;
        }
        const double flight = (robot_x - position.x()) / velocity.x();
        const double goal_y = position.y() + velocity.y() * (goal_x - position.x()) / velocity.x();
        // BallLocalisation has already moved its state from image time to publication time.
        // Process each measurement once. Image age controls freshness, not the remaining flight.
        if (flight <= 0.0 || flight > horizon || std::abs(goal_y) > half_width + deadband) {
            previous_crossing.reset();
            return;
        }
        const double crossing = position.y() + flight * velocity.y();
        // A noisy first velocity can project metres outside the goal. Require agreement
        // between distinct camera measurements before committing the stock walk to a step.
        const bool corroborated =
            previous_crossing && interval <= track_timeout && std::abs(crossing - *previous_crossing) <= 0.35;
        // A nearby straight shot needs little lateral extrapolation and may provide only one
        // usable frame before impact. Its measured lateral position is already a usable target.
        const bool straight = flight <= 0.8 && std::abs(crossing - position.y()) <= 0.15;
        if (corroborated || straight) {
            const double aim = corroborated ? 0.5 * (crossing + *previous_crossing) : position.y();
            target_y         = std::clamp(aim, -max_travel, max_travel);
            const auto arrival =
                now + std::chrono::duration_cast<NUClear::clock::duration>(std::chrono::duration<double>(flight));
            const auto expiry = measured
                                + std::chrono::duration_cast<NUClear::clock::duration>(
                                    std::chrono::duration<double>(track_timeout + 0.25));
            intercept_until = std::min(arrival, expiry);
        }
        previous_crossing = crossing;
    }

    WalkKeeper::WalkKeeper(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {
        on<Configuration, Sync<WalkKeeper>>("WalkKeeper.yaml").then([this](const Configuration& config) {
            max_speed        = config["max_speed"].as<double>();
            max_acceleration = config["max_acceleration"].as<double>();
            horizon          = config["horizon"].as<double>();
            track_timeout    = config["track_timeout"].as<double>();
            deadband         = config["deadband"].as<double>();
            approach_speed   = config["approach_speed"].as<double>();
            depth_speed      = config["depth_speed"].as<double>();
            home_speed       = config["home_speed"].as<double>();
            turn_speed       = config["turn_speed"].as<double>();
            max_travel       = config["max_travel"].as<double>();
            if (!(max_speed >= 0 && max_acceleration > 0 && horizon > 0 && track_timeout > 0 && deadband >= 0
                  && approach_speed > 0 && depth_speed >= 0 && home_speed >= 0 && turn_speed >= 0 && max_travel > 0)
                || !std::isfinite(max_speed + max_acceleration + horizon + track_timeout + deadband + approach_speed
                                  + depth_speed + home_speed + turn_speed + max_travel)) {
                log<ERROR>("Invalid WalkKeeper limits; holding position");
                max_speed = home_speed = depth_speed = turn_speed = lateral = depth_velocity = 0.0;
                max_acceleration                                                             = 1.0;
                max_travel                                                                   = 0.0;
            }
        });

        on<Trigger<message::localisation::Field>, Sync<WalkKeeper>>().then(
            [this](const message::localisation::Field& field) {
                const Eigen::Isometry3d Hfw = field.Hfw;
                if (field.localised && Hfw.matrix().allFinite()) {
                    // Field +x points at our goal. Rotate into a frame facing the pitch with y=0
                    // at goal centre. Its x origin cancels when projecting to the keeper's depth.
                    Eigen::Isometry3d Hfh = Eigen::Isometry3d::Identity();
                    Hfh.linear().diagonal() << -1.0, -1.0, 1.0;
                    field_home_in_world = Hfw.inverse() * Hfh;
                    field_update        = NUClear::clock::now();
                }
                else {
                    field_home_in_world.reset();
                }
            });

        on<Trigger<message::booster::BoosterModeState>, Sync<WalkKeeper>>().then(
            [this](const message::booster::BoosterModeState& mode) {
                const bool custom = mode.mode == message::booster::K1Mode::CUSTOM;
                if (custom != in_custom) {
                    starting_depth.reset();
                    previous_crossing.reset();
                    last_measurement = NUClear::clock::now();
                    depth_velocity   = 0.0;
                    intercept_until  = {};
                    lateral          = 0.0;
                }
                in_custom = custom;
            });

        on<Start<KeepTask>, Sync<WalkKeeper>>().then([this] {
            starting_depth.reset();
            previous_crossing.reset();
            last_measurement = NUClear::clock::now();
            depth_velocity   = 0.0;
            intercept_until  = {};
            lateral          = 0.0;
            last_tick        = NUClear::clock::now();
        });

        on<Provide<KeepTask>,
           Needs<WalkTask>,
           Every<50, Per<std::chrono::seconds>>,
           Optional<With<Ball>>,
           With<Sensors>,
           Optional<With<message::support::FieldDescription>>,
           Sync<WalkKeeper>>()
            .then([this](const RunReason& reason,
                         const std::shared_ptr<const Ball>& ball,
                         const Sensors& sensors,
                         const std::shared_ptr<const message::support::FieldDescription>& field) {
                if (reason != RunReason::OTHER_TRIGGER) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }
                const auto now              = NUClear::clock::now();
                const Eigen::Isometry3d Hrw = sensors.Hrw;
                if (!Hrw.matrix().allFinite() || now - sensors.timestamp > std::chrono::milliseconds(100)
                    || !field_home_in_world || now - field_update > std::chrono::seconds(1)) {
                    intercept_until = {};
                    lateral         = 0.0;
                    last_tick       = now;
                    previous_crossing.reset();
                    last_measurement = NUClear::clock::now();
                    depth_velocity   = 0.0;
                    emit<Task>(std::make_unique<WalkTask>(Eigen::Vector3d::Zero()));
                    return;
                }
                // Use odometry between trusted field fixes to keep the goal reference stable.
                const Eigen::Isometry3d Hrh = Hrw * *field_home_in_world;
                const double heading_error  = std::atan2(Hrh.linear()(1, 0), Hrh.linear()(0, 0));
                const double yaw_rate       = max_speed > 0 && std::abs(heading_error) > 0.04
                                                  ? std::clamp(heading_error, -turn_speed, turn_speed)
                                                  : 0.0;
                // Project to the keeper's depth parallel to the goal line, using the image timestamp.
                const Eigen::Isometry3d Hhw = field_home_in_world->inverse();
                const Eigen::Vector3d robot = Hrh.inverse().translation();
                if (!starting_depth) {
                    starting_depth = robot.x();
                }
                double ready_y = 0.0;
                if (ball && ball->confidence > 0.0 && ball->rBWw.allFinite() && ball->vBw.allFinite()) {
                    const double age = std::chrono::duration<double>(now - ball->time_of_measurement).count();
                    const Eigen::Vector3d position = Hhw * Eigen::Vector3d(ball->rBWw);
                    const Eigen::Vector3d velocity = Hhw.linear() * Eigen::Vector3d(ball->vBw);
                    // Cover the angle of a stationary ball before a shot. The ready position is
                    // where the line from the ball to the centre of goal meets the keeper plane.
                    if (field && age >= 0.0 && age <= track_timeout && velocity.head<2>().norm() < approach_speed
                        && position.x() > robot.x() + 0.5) {
                        const double goal_x = -0.5 * field->dimensions.field_length;
                        if (goal_x < robot.x()) {
                            const double cover = std::min(max_travel, deadband);
                            ready_y = std::clamp(position.y() * (robot.x() - goal_x) / (position.x() - goal_x),
                                                 -cover,
                                                 cover);
                        }
                    }
                    if (field && field->dimensions.goal_width > 0.0 && field->dimensions.field_length > 0.0) {
                        update_crossing(position,
                                        velocity,
                                        robot.x(),
                                        -0.5 * field->dimensions.field_length,
                                        0.5 * field->dimensions.goal_width,
                                        ball->time_of_measurement,
                                        now);
                    }
                }
                const bool intercepting = now < intercept_until;
                const double error      = (intercepting ? target_y : ready_y) - robot.y();
                const double speed      = intercepting ? max_speed : std::min(home_speed, max_speed);
                // Small commands barely move the stock walk. Request a decisive side step, slowing
                // only in the final approach. A deadband avoids stepping for shots already covered.
                const double tolerance = intercepting ? deadband : 0.5 * deadband;
                const double gain      = intercepting ? 3.0 : 5.0;
                const double requested = std::abs(error) > tolerance
                                             ? std::clamp(gain * error, -speed, speed) * std::cos(heading_error)
                                             : 0.0;
                const double dt        = std::clamp(std::chrono::duration<double>(now - last_tick).count(), 0.0, 0.05);
                last_tick              = now;
                const double step      = max_acceleration * dt;
                lateral += std::clamp(requested - lateral, -step, step);
                // The stock strafe creeps forward. Recover the original depth between shots so a
                // sustained sequence cannot carry the keeper out of goal.
                const double depth_error  = *starting_depth - robot.x();
                const double depth_limit  = std::min(max_speed, depth_speed);
                const double depth_target = !intercepting && std::abs(depth_error) > deadband
                                                ? std::clamp(2.0 * depth_error, -depth_limit, depth_limit)
                                                : 0.0;
                depth_velocity += std::clamp(depth_target - depth_velocity, -step, step);
                emit<Task>(std::make_unique<WalkTask>(Eigen::Vector3d(depth_velocity, lateral, yaw_rate)));
            });
    }
}  // namespace module::skill
