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
#include <cmath>
#include <cstdio>

#include "extension/Configuration.hpp"

#include "message/input/RoboCup.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/GroundTruthMode.hpp"
#include "message/localisation/Robot.hpp"
#include "message/support/GlobalConfig.hpp"

#include "utility/platform/Booster/channel_factory.hpp"

namespace module::input {

    using booster::robot::ChannelFactory;
    using extension::Configuration;
    using message::input::RoboCup;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::GroundTruthMode;
    using message::localisation::Robot;
    using message::localisation::RobotPoseGroundTruth;
    using message::localisation::Robots;
    using message::purpose::Purpose;
    using message::purpose::SoccerPosition;
    using message::support::GlobalConfig;

    NUSimGroundTruth::NUSimGroundTruth(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        // The reactions that touch cfg are synced, so a config reload cannot land halfway through a cycle
        on<Configuration, Sync<NUSimGroundTruth>>("NUSimGroundTruth.yaml").then([this](const Configuration& config) {
            log_level               = config["log_level"].as<NUClear::LogLevel>();
            cfg.ground_truth.field  = config["ground_truth"]["field"].as<bool>();
            cfg.ground_truth.ball   = config["ground_truth"]["ball"].as<bool>();
            cfg.ground_truth.robots = config["ground_truth"]["robots"].as<bool>();
            cfg.world_to_field_yaw  = config["world_to_field_yaw"].as<double>();
            cfg.timeout             = config["timeout"].as<double>();
            cfg.warning_period      = config["warning_period"].as<double>();
            cfg.teammate_timeout    = config["teammate_timeout"].as<double>();
            cfg.perception_file     = config["perception_file"].as<std::string>();
            // The DDS readers are created once at startup, so the topics only apply then
            if (robot_channel == nullptr) {
                cfg.robot_topic  = config["robot_topic"].as<std::string>();
                cfg.ball_topic   = config["ball_topic"].as<std::string>();
                cfg.robots_topic = config["robots_topic"].as<std::string>();
            }
        });

        on<Startup, Sync<NUSimGroundTruth>>().then("Subscribe to NUSim ground truth", [this] {
            utility::platform::Booster::ensure_channel_factory();

            robot_channel = ChannelFactory::Instance()->CreateRecvChannel<nav_msgs::msg::Odometry>(
                cfg.robot_topic,
                [this](const void* msg) {
                    const auto& odometry = *static_cast<const nav_msgs::msg::Odometry*>(msg);
                    const auto& p        = odometry.pose().pose().position();
                    const auto& q        = odometry.pose().pose().orientation();
                    std::lock_guard<std::mutex> lock(mutex);
                    Hst.translation() << p.x(), p.y(), p.z();
                    Hst.linear() = Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z()).normalized().toRotationMatrix();
                    robot_time   = NUClear::clock::now();
                });
            ball_channel = ChannelFactory::Instance()->CreateRecvChannel<nav_msgs::msg::Odometry>(
                cfg.ball_topic,
                [this](const void* msg) {
                    const auto& odometry = *static_cast<const nav_msgs::msg::Odometry*>(msg);
                    const auto& p        = odometry.pose().pose().position();
                    const auto& v        = odometry.twist().twist().linear();
                    std::lock_guard<std::mutex> lock(mutex);
                    rBSs << p.x(), p.y(), p.z();
                    vBs << v.x(), v.y(), v.z();
                    ball_time = NUClear::clock::now();
                });
            robots_channel = ChannelFactory::Instance()->CreateRecvChannel<nav_msgs::msg::Odometry>(
                cfg.robots_topic,
                [this](const void* msg) {
                    const auto& odometry = *static_cast<const nav_msgs::msg::Odometry*>(msg);
                    // One sample per robot, named "team<team_id>/player<player_id>"
                    OtherRobot robot;
                    if (std::sscanf(odometry.child_frame_id().c_str(),
                                    "team%u/player%u",
                                    &robot.team_id,
                                    &robot.player_id)
                        != 2) {
                        return;
                    }
                    const auto& p = odometry.pose().pose().position();
                    const auto& v = odometry.twist().twist().linear();
                    robot.rRSs << p.x(), p.y(), p.z();
                    robot.vRs << v.x(), v.y(), v.z();
                    robot.time = NUClear::clock::now();
                    std::lock_guard<std::mutex> lock(mutex);
                    robots[odometry.child_frame_id()] = robot;
                    robots_time                       = robot.time;
                });
            log<INFO>("Listening for NUSim ground truth on", cfg.robot_topic, cfg.ball_topic, cfg.robots_topic);
        });

        // NUSim's launcher rewrites this file when the channels are changed during a game. It is outside config/, so
        // it is checked here rather than through the FileWatcher.
        on<Every<1, std::chrono::seconds>, Sync<NUSimGroundTruth>>().then("Check perception file", [this] {
            std::error_code error;
            const auto time = cfg.perception_file.empty()
                                  ? std::filesystem::file_time_type{}
                                  : std::filesystem::last_write_time(cfg.perception_file, error);
            if (cfg.perception_file.empty() || error) {
                file_ground_truth.reset();
                return;
            }
            if (file_ground_truth && time == file_time) {
                return;
            }
            try {
                const YAML::Node channels = YAML::LoadFile(cfg.perception_file)["ground_truth"];
                file_ground_truth =
                    Channels{channels["field"].as<bool>(), channels["ball"].as<bool>(), channels["robots"].as<bool>()};
                file_time = time;
            }
            catch (const std::exception& e) {
                // Most likely caught mid-write, so try again next time
                log<DEBUG>("Couldn't read", cfg.perception_file, ":", e.what());
            }
        });

        // Teammates' purposes, as RobotLocalisation takes them from the same messages
        on<Trigger<RoboCup>, Sync<NUSimGroundTruth>>().then([this](const RoboCup& robocup) {
            auto& teammate             = teammate_purposes[robocup.current_pose.player_id];
            teammate.purpose.player_id = robocup.current_pose.player_id;
            teammate.purpose.purpose   = robocup.going_for_ball ? SoccerPosition::ATTACK : SoccerPosition::SUPPORT;
            teammate.purpose.active    = robocup.state != message::input::State::PENALISED;
            teammate.time              = NUClear::clock::now();
        });

        on<Shutdown>().then([this] {
            if (robot_channel != nullptr) {
                ChannelFactory::Instance()->CloseReader(cfg.robot_topic);
                ChannelFactory::Instance()->CloseReader(cfg.ball_topic);
                ChannelFactory::Instance()->CloseReader(cfg.robots_topic);
            }
        });

        // GlobalConfig is optional as not every NUSim role has it. Without it, this robot is listed among the robots.
        on<Every<50, Per<std::chrono::seconds>>,
           With<Sensors>,
           Optional<With<GlobalConfig>>,
           Sync<NUSimGroundTruth>,
           Single>()
            .then([this](const Sensors& sensors, const std::shared_ptr<const GlobalConfig>& global) {
                Eigen::Isometry3d torso;
                Eigen::Vector3d ball_position;
                Eigen::Vector3d ball_velocity;
                NUClear::clock::time_point robot_received;
                NUClear::clock::time_point ball_received;
                std::map<std::string, OtherRobot> all_robots;
                NUClear::clock::time_point robots_received;
                bool robot_fresh  = false;
                bool ball_fresh   = false;
                bool robots_fresh = false;
                {
                    const auto now     = NUClear::clock::now();
                    const auto timeout = std::chrono::duration<double>(cfg.timeout);
                    std::lock_guard<std::mutex> lock(mutex);
                    torso          = Hst;
                    ball_position  = rBSs;
                    ball_velocity  = vBs;
                    robot_received = robot_time;
                    ball_received  = ball_time;
                    robot_fresh    = now - robot_received < timeout;
                    ball_fresh     = now - ball_received < timeout;
                    // Robots that have left the match (or a previous one) stop arriving
                    std::erase_if(robots, [&](const auto& robot) { return now - robot.second.time >= timeout; });
                    all_robots      = robots;
                    robots_received = robots_time;
                    robots_fresh    = now - robots_received < timeout;
                }

                const Channels channels = file_ground_truth.value_or(cfg.ground_truth);
                const bool wanted       = channels.field || channels.ball || channels.robots;
                if (wanted) {
                    check_feed(robot_feed,
                               cfg.robot_topic,
                               robot_received,
                               robot_fresh,
                               "vision and localisation are being used instead");
                }
                // The other feeds are placed relative to the robot, so they need its pose too
                if (channels.ball && robot_fresh) {
                    check_feed(ball_feed,
                               cfg.ball_topic,
                               ball_received,
                               ball_fresh,
                               "BallLocalisation is used instead");
                }
                if (channels.robots && robot_fresh) {
                    check_feed(robots_feed,
                               cfg.robots_topic,
                               robots_received,
                               robots_fresh,
                               "Yolo and RobotLocalisation are used instead");
                }

                // Each channel falls back to vision and localisation while its ground truth is missing
                set_active({channels.field && robot_fresh,
                            channels.ball && robot_fresh && ball_fresh,
                            channels.robots && robot_fresh && robots_fresh});
                if (!wanted || !robot_fresh) {
                    return;
                }

                // NUSim world {s} -> field {f}: a yaw about the centre mark
                Eigen::Isometry3d Hfs = Eigen::Isometry3d::Identity();
                Hfs.linear() = Eigen::AngleAxisd(cfg.world_to_field_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
                const Eigen::Isometry3d Hft = Hfs * torso;

                auto robot_pose = std::make_unique<RobotPoseGroundTruth>();
                robot_pose->Hft = Hft;
                emit(robot_pose);

                // Where the odometry world {w} truly sits on the field. {w} and {f} share the ground plane, so keep
                // only the planar part (x, y, yaw) of Hft * Htw. The ball and robots are placed in {w} with it even
                // when the Field itself comes from localisation.
                const Eigen::Isometry3d Hfw_full = Hft * sensors.Htw;
                const double yaw                 = std::atan2(Hfw_full(1, 0), Hfw_full(0, 0));
                Eigen::Isometry3d Hfw            = Eigen::Isometry3d::Identity();
                Hfw.linear()                     = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
                Hfw.translation() = Eigen::Vector3d(Hfw_full.translation().x(), Hfw_full.translation().y(), 0.0);

                if (active.field) {
                    auto field         = std::make_unique<Field>();
                    field->Hfw         = Hfw;
                    field->covariance  = Eigen::Matrix3d::Identity() * 1e-6;
                    field->uncertainty = 0.0;
                    field->cost        = 0.0;
                    field->localised   = true;
                    emit(field);
                }

                // Ball, in the odometry world like BallLocalisation's output
                if (active.ball) {
                    const Eigen::Isometry3d Hwf = Hfw.inverse();
                    auto ball                   = std::make_unique<Ball>();
                    ball->rBWw                  = Hwf * (Hfs * ball_position);
                    ball->vBw                   = Hwf.linear() * (Hfs.linear() * ball_velocity);
                    ball->covariance            = Eigen::Matrix4d::Identity() * 1e-6;
                    ball->confidence            = 1.0;
                    ball->time_of_measurement   = NUClear::clock::now();
                    ball->Hcw                   = sensors.Hcw;
                    ball->average_rBWw          = ball->rBWw;
                    log<DEBUG>("robot in field (x, y, yaw):",
                               Hft.translation().x(),
                               Hft.translation().y(),
                               std::atan2(Hft(1, 0), Hft(0, 0)),
                               "ball in field:",
                               (Hfs * ball_position).x(),
                               (Hfs * ball_position).y(),
                               "ball in world:",
                               ball->rBWw.x(),
                               ball->rBWw.y(),
                               "torso in world:",
                               sensors.Htw.inverse().translation().x(),
                               sensors.Htw.inverse().translation().y());
                    emit(ball);
                }

                // Every other robot, in the odometry world like RobotLocalisation's output
                if (active.robots) {
                    const Eigen::Isometry3d Hwf = Hfw.inverse();
                    const auto now              = NUClear::clock::now();
                    auto robots_msg             = std::make_unique<Robots>();
                    const uint32_t team_id      = global ? global->team_id : 0;
                    const uint32_t player_id    = global ? global->player_id : 0;
                    for (const auto& [name, other] : all_robots) {
                        if (other.team_id == team_id && other.player_id == player_id) {
                            continue;
                        }
                        Robot robot;
                        // Unique across both teams
                        robot.id                   = other.team_id * 100 + other.player_id;
                        const Eigen::Vector3d rRWw = Hwf * (Hfs * other.rRSs);
                        robot.rRWw                 = Eigen::Vector3d(rRWw.x(), rRWw.y(), 0.0);
                        const Eigen::Vector3d vRw  = Hwf.linear() * (Hfs.linear() * other.vRs);
                        robot.vRw                  = Eigen::Vector3d(vRw.x(), vRw.y(), 0.0);
                        robot.covariance           = Eigen::Matrix4d::Identity() * 1e-6;
                        robot.time_of_measurement  = now;
                        robot.Hcw                  = sensors.Hcw;
                        robot.teammate             = other.team_id == team_id;
                        if (robot.teammate) {
                            // Strategy only counts a teammate as active once its team messages say so
                            robot.purpose.player_id = other.player_id;
                            robot.purpose.active    = false;
                            const auto teammate     = teammate_purposes.find(other.player_id);
                            if (teammate != teammate_purposes.end()
                                && now - teammate->second.time < std::chrono::duration<double>(cfg.teammate_timeout)) {
                                robot.purpose = teammate->second.purpose;
                            }
                        }
                        log<DEBUG>("robot",
                                   robot.id,
                                   robot.teammate ? "teammate" : "opponent",
                                   "in world:",
                                   robot.rRWw.x(),
                                   robot.rRWw.y());
                        robots_msg->robots.push_back(robot);
                    }
                    emit(robots_msg);
                }
            });
    }

    void NUSimGroundTruth::set_active(const Channels& now_active) {
        if (now_active == active) {
            return;
        }
        active      = now_active;
        auto on_off = [](bool on) { return on ? "ground truth" : "vision and localisation"; };
        log<INFO>("Field:", on_off(active.field), "| Ball:", on_off(active.ball), "| Robots:", on_off(active.robots));
        auto mode    = std::make_unique<GroundTruthMode>();
        mode->field  = active.field;
        mode->ball   = active.ball;
        mode->robots = active.robots;
        emit(mode);
    }

    void NUSimGroundTruth::check_feed(Feed& feed,
                                      const std::string& topic,
                                      const NUClear::clock::time_point& last_received,
                                      bool fresh,
                                      const std::string& consequence) {
        if (fresh) {
            if (feed.warned) {
                log<INFO>("Ground truth", feed.name, "is arriving again on", topic);
            }
            feed.fresh  = true;
            feed.warned = false;
            return;
        }

        // Warn as soon as a feed drops out, then keep reminding every warning_period while it is missing
        const auto now     = NUClear::clock::now();
        const bool dropped = feed.fresh;
        feed.fresh         = false;
        if (!dropped && now - feed.last_warning < std::chrono::duration<double>(cfg.warning_period)) {
            return;
        }
        feed.last_warning = now;
        feed.warned       = true;

        if (last_received == NUClear::clock::time_point{}) {
            log<WARN>("Ground truth", feed.name, "has never arrived on", topic, "-", consequence);
        }
        else {
            log<WARN>("Ground truth",
                      feed.name,
                      dropped ? "dropped out: nothing on" : "is still missing: nothing on",
                      topic,
                      "for",
                      std::chrono::duration<double>(now - last_received).count(),
                      "s -",
                      consequence);
        }
    }

}  // namespace module::input
