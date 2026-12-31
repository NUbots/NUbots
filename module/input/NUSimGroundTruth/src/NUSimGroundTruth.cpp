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
#include "NUSimGroundTruth.hpp"

#include <chrono>
#include <numbers>

#include "extension/BoosterTopic.hpp"
#include "extension/Configuration.hpp"

#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"

#include "utility/support/time.hpp"

namespace module::input {

    using extension::BoosterTopic;
    using extension::Configuration;
    using message::localisation::BallGroundTruth;
    using message::localisation::RobotPoseGroundTruth;
    using nav_msgs::msg::Odometry;
    using utility::support::from_seconds;
    using utility::support::to_seconds;

    NUSimGroundTruth::NUSimGroundTruth(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        // Every reaction shares one sync group, as they all read cfg or a feed's state
        on<Configuration, Sync<NUSimGroundTruth>>("NUSimGroundTruth.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();
            // Our field frame has our own goal on +x, so a team attacking NUSim's +x is half a turn from NUSim's world
            cfg.world_to_field_yaw = config["attacks_positive_x"].as<bool>() ? std::numbers::pi : 0.0;
            cfg.timeout            = from_seconds(config["timeout"].as<double>());
            cfg.warning_period     = from_seconds(config["warning_period"].as<double>());
        });

        on<BoosterTopic<Odometry>, Sync<NUSimGroundTruth>>(ROBOT_TOPIC)
            .then("Robot Ground Truth", [this](const Odometry& odometry) {
                robot_feed.last_received = NUClear::clock::now();

                const auto& position    = odometry.pose().pose().position();
                const auto& orientation = odometry.pose().pose().orientation();
                Eigen::Isometry3d Hst   = Eigen::Isometry3d::Identity();
                Hst.translation() << position.x(), position.y(), position.z();
                Hst.linear() = Eigen::Quaterniond(orientation.w(), orientation.x(), orientation.y(), orientation.z())
                                   .normalized()
                                   .toRotationMatrix();

                auto robot_pose = std::make_unique<RobotPoseGroundTruth>();
                robot_pose->Hft = Hfs() * Hst;
                emit(robot_pose);
            });

        on<BoosterTopic<Odometry>, Sync<NUSimGroundTruth>>(BALL_TOPIC)
            .then("Ball Ground Truth", [this](const Odometry& odometry) {
                ball_feed.last_received = NUClear::clock::now();

                const auto& position = odometry.pose().pose().position();
                const auto& velocity = odometry.twist().twist().linear();
                // {s} and {f} share an origin, so rotating the position from {s} gives the position from {f}
                const Eigen::Matrix3d Rfs = Hfs().linear();
                auto ball                 = std::make_unique<BallGroundTruth>();
                ball->rBFf                = Rfs * Eigen::Vector3d(position.x(), position.y(), position.z());
                ball->vBf                 = Rfs * Eigen::Vector3d(velocity.x(), velocity.y(), velocity.z());
                emit(ball);
            });

        on<Every<10, Per<std::chrono::seconds>>, Sync<NUSimGroundTruth>, Single>().then("Check ground truth feeds",
                                                                                        [this] {
                                                                                            check_feed(robot_feed);
                                                                                            check_feed(ball_feed);
                                                                                        });
    }

    Eigen::Isometry3d NUSimGroundTruth::Hfs() const {
        return Eigen::Isometry3d(Eigen::AngleAxisd(cfg.world_to_field_yaw, Eigen::Vector3d::UnitZ()));
    }

    void NUSimGroundTruth::check_feed(Feed& feed) {
        const auto now = NUClear::clock::now();
        if (now - feed.last_received < cfg.timeout) {
            if (feed.warned) {
                log<INFO>("Ground truth", feed.name, "is arriving again on", feed.topic);
            }
            feed.fresh  = true;
            feed.warned = false;
            return;
        }

        // Warn as soon as a feed drops out, then keep reminding every warning_period while it is missing
        const bool dropped = feed.fresh;
        feed.fresh         = false;
        if (!dropped && now - feed.last_warning < cfg.warning_period) {
            return;
        }
        feed.last_warning = now;
        feed.warned       = true;

        if (feed.last_received == NUClear::clock::time_point{}) {
            log<WARN>("Ground truth", feed.name, "has never arrived on", feed.topic);
        }
        else {
            log<WARN>("Ground truth",
                      feed.name,
                      dropped ? "dropped out: nothing on" : "is still missing: nothing on",
                      feed.topic,
                      "for",
                      to_seconds(now - feed.last_received),
                      "s");
        }
    }

}  // namespace module::input
