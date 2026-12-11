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
#include "KeeperShotBenchmark.hpp"

#include <cmath>
#include <fmt/format.h>

#include "extension/Configuration.hpp"

#include "message/input/NUSimBallCommand.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/skill/Keep.hpp"
#include "message/planning/LookAround.hpp"
#include "message/strategy/FallRecovery.hpp"
#include "message/vision/Ball.hpp"
#include "message/strategy/LookAtFeature.hpp"

#include "utility/support/yaml_expression.hpp"

namespace module::tools {

    using extension::Configuration;
    using message::input::NUSimBallCommand;
    using message::input::NUSimGroundTruthState;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::skill::Keep;
    using message::planning::LookAround;
    using message::strategy::FallRecovery;
    using VisionBalls = message::vision::Balls;
    using message::strategy::LookAtBall;
    using utility::support::Expression;

    KeeperShotBenchmark::KeeperShotBenchmark(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration>("KeeperShotBenchmark.yaml").then([this](const Configuration& config) {
            log_level            = config["log_level"].as<NUClear::LogLevel>();
            cfg.goal_x           = config["goal_x"].as<double>();
            cfg.goal_half_width  = config["goal_half_width"].as<double>();
            cfg.ball_radius      = config["ball_radius"].as<double>();
            cfg.distance         = Eigen::Vector2d(config["distance"].as<Expression>());
            cfg.angle            = Eigen::Vector2d(config["angle"].as<Expression>());
            cfg.speed            = Eigen::Vector2d(config["speed"].as<Expression>());
            cfg.target_spread    = config["target_spread"].as<double>();
            cfg.hold_time        = config["hold_time"].as<double>();
            cfg.rest_time        = config["rest_time"].as<double>();
            cfg.max_flight_time  = config["max_flight_time"].as<double>();
            cfg.deflection_angle = config["deflection_angle"].as<double>();
            cfg.fallen_height    = config["fallen_height"].as<double>();
            cfg.num_shots        = config["num_shots"].as<int>();
            cfg.seed             = config["seed"].as<unsigned int>();
            cfg.csv_path         = config["csv_path"].as<std::string>();
            if (config.config["perception_csv_path"].IsDefined()) {
                cfg.perception_csv_path = config["perception_csv_path"].as<std::string>();
            }
            rng.seed(cfg.seed);
        });

        on<Startup>().then([this] {
            // What purpose::Goalie does while defending: the keeper policy, the head on the ball, fall recovery
            emit<Task>(std::make_unique<Keep>(), 1);
            emit<Task>(std::make_unique<FallRecovery>(), 3);
            csv.open(cfg.csv_path);
            csv << "shot,start_x,start_y,target_y,speed,on_target,outcome,touched,fell,t_flight,ball_x,ball_y,"
                   "keeper_y_at_launch\n";
            phase       = Phase::WAIT_START;
            phase_since = NUClear::clock::now();
            if (!cfg.perception_csv_path.empty()) {
                perception_csv.open(cfg.perception_csv_path);
                perception_csv << "t,shot,phase,true_ball_x,true_ball_y,true_ball_vx,true_ball_vy,est_ball_x,est_ball_y,"
                                  "est_ball_vx,est_ball_vy,ball_age,true_robot_x,true_robot_y,true_robot_yaw,est_robot_x,"
                                  "est_robot_y,est_robot_yaw,localised,raw_ball_x,raw_ball_y,raw_age,raw_count,head_yaw,head_pitch\n";
            }
        });

        on<Trigger<VisionBalls>>().then([this](const VisionBalls& balls) {
            raw_count = 0;
            for (const auto& b : balls.balls) {
                if (b.is_invalid || b.measurements.empty()) {
                    continue;
                }
                if (raw_count++ == 0) {
                    raw_rBWw = Eigen::Isometry3d(balls.Hcw).inverse() * Eigen::Vector3d(b.measurements[0].rBCc);
                    raw_time = balls.timestamp;
                }
            }
        });

        // What the keeper believes against NUSim's truth, all in the field frame {f} (our goal on +x), 25 Hz
        on<Trigger<NUSimGroundTruthState>, Optional<With<Ball>>, Optional<With<Field>>, Optional<With<Sensors>>, Single>()
            .then([this](const NUSimGroundTruthState& gt,
                         const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Field>& field,
                         const std::shared_ptr<const Sensors>& sensors) {
                const auto now = NUClear::clock::now();
                if (!perception_csv.is_open() || now - last_perception_row < std::chrono::milliseconds(40)) {
                    return;
                }
                last_perception_row = now;
                const Eigen::Matrix3d Rfs =
                    Eigen::AngleAxisd(cfg.world_to_field_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
                const Eigen::Vector3d tb  = Rfs * gt.rBSs;
                const Eigen::Vector3d tvb = Rfs * gt.vBs;
                Eigen::Isometry3d Hft     = Eigen::Isometry3d::Identity();
                Hft.linear()              = Rfs;
                Hft                       = Hft * Eigen::Isometry3d(gt.Hst);
                const auto yaw_of         = [](const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); };
                double ebx = NAN, eby = NAN, evx = NAN, evy = NAN, age = NAN;
                double erx = NAN, ery = NAN, eryaw = NAN;
                int localised = -1;
                if (field != nullptr) {
                    const Eigen::Isometry3d Hfw = Eigen::Isometry3d(field->Hfw);
                    localised                   = field->localised;
                    if (ball != nullptr) {
                        const Eigen::Vector3d b = Hfw * Eigen::Vector3d(ball->rBWw);
                        const Eigen::Vector3d v = Hfw.linear() * Eigen::Vector3d(ball->vBw);
                        ebx = b.x(), eby = b.y(), evx = v.x(), evy = v.y();
                        age = std::chrono::duration<double>(now - ball->time_of_measurement).count();
                    }
                    if (sensors != nullptr) {
                        const Eigen::Isometry3d E = Hfw * Eigen::Isometry3d(sensors->Htw).inverse();
                        erx = E.translation().x(), ery = E.translation().y(), eryaw = yaw_of(E.linear());
                    }
                }
                double rbx = NAN, rby = NAN, rage = NAN, hy = NAN, hp = NAN;
                if (field != nullptr && raw_time != NUClear::clock::time_point{}) {
                    const Eigen::Vector3d r = Eigen::Isometry3d(field->Hfw) * raw_rBWw;
                    rbx = r.x(), rby = r.y();
                    rage = std::chrono::duration<double>(now - raw_time).count();
                }
                if (sensors != nullptr && sensors->servo.size() > 19) {
                    hy = sensors->servo[18].present_position;
                    hp = sensors->servo[19].present_position;
                }
                perception_csv << fmt::format(
                    "{:.3f},{},{},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.4f},"
                    "{:.3f},{:.3f},{:.4f},{},{:.3f},{:.3f},{:.3f},{},{:.3f},{:.3f}\n",
                    std::chrono::duration<double>(now.time_since_epoch()).count(),
                    shot,
                    int(phase),
                    tb.x(), tb.y(), tvb.x(), tvb.y(), ebx, eby, evx, evy, age,
                    Hft.translation().x(), Hft.translation().y(), yaw_of(Hft.linear()), erx, ery, eryaw, localised, rbx, rby, rage, raw_count, hy, hp);
            });

        // The head as purpose::Goalie drives it, re-evaluated like Soccer's FindPurpose: track the ball while it is
        // recent, look around otherwise. (Emitted once, LookAtBall would stay on the last ball seen, since it only
        // reruns on a new Ball.)
        on<Every<10, Per<std::chrono::seconds>>>().then([this] {
            emit<Task>(std::make_unique<LookAround>(), 1);
            emit<Task>(std::make_unique<LookAtBall>(), 2);
        });

        on<Trigger<NUSimGroundTruthState>, Single>().then([this](const NUSimGroundTruthState& gt) {
            if (!gt.ball_fresh || !gt.robot_fresh || phase == Phase::DONE) {
                return;
            }
            const auto now           = NUClear::clock::now();
            const double t           = std::chrono::duration<double>(now - phase_since).count();
            const Eigen::Vector2d b  = gt.rBSs.head<2>();
            const Eigen::Vector2d vb = gt.vBs.head<2>();
            const double trunk_z     = gt.Hst.translation().z();
            const bool down          = trunk_z < cfg.fallen_height;
            if (down && !was_down) {
                ++n_falls_total;
                log<INFO>("Keeper down (trunk", trunk_z, "m), fall", n_falls_total);
            }
            was_down = down;
            if (log_level <= TRACE) {
                const Eigen::Matrix3d R = gt.Hst.linear();
                log<TRACE>("KEEPGT t=",
                           std::chrono::duration<double>(now.time_since_epoch()).count(),
                           "ball",
                           b.x(),
                           b.y(),
                           "robot",
                           gt.Hst.translation().x(),
                           gt.Hst.translation().y(),
                           "yaw",
                           std::atan2(R(1, 0), R(0, 0)));
            }

            switch (phase) {
                case Phase::WAIT_START:
                    // Give the stack time to start, the keeper to settle and the head to find the ball
                    if (t > 8.0 && !down) {
                        place_next_shot();
                    }
                    break;
                case Phase::PLACED:
                    if (t > cfg.hold_time) {
                        // Roll it at the target
                        launch_direction = (target - start).normalized();
                        auto cmd         = std::make_unique<NUSimBallCommand>();
                        cmd->frame       = NUSimBallCommand::Frame::WORLD;
                        cmd->position    = Eigen::Vector3d(start.x(), start.y(), -1.0);
                        cmd->velocity    = Eigen::Vector3d(launch_direction.x() * launch_speed,
                                                        launch_direction.y() * launch_speed,
                                                        0.0);
                        cmd->rolling     = true;
                        emit(cmd);
                        keeper_y_at_launch = gt.Hst.translation().y();
                        peak_speed         = launch_speed;
                        phase              = Phase::IN_FLIGHT;
                        phase_since        = now;
                    }
                    break;
                case Phase::IN_FLIGHT: {
                    const double speed = vb.norm();
                    fell               = fell || down;
                    // A turn in the ball's direction, or a speed-up, means something hit it
                    if (t > 0.15 && speed > 0.05) {
                        const double turn = std::acos(std::clamp(vb.normalized().dot(launch_direction), -1.0, 1.0));
                        if (turn > cfg.deflection_angle || speed > peak_speed + 0.3) {
                            touched = true;
                        }
                    }
                    const bool behind_line = b.x() < cfg.goal_x - cfg.ball_radius;
                    // Out of play only near the goal line: shots may start far out to the side
                    const bool out_wide = b.x() < cfg.goal_x + 1.0 && std::abs(b.y()) > cfg.goal_half_width + 1.5;
                    // An on-target shot that ends up past the line outside the mouth without a touch hit a post
                    const std::string missed = on_target ? (touched ? "saved" : "post") : "wide";
                    if (behind_line && std::abs(b.y()) < cfg.goal_half_width) {
                        finish_shot("conceded", b, t);
                    }
                    else if (behind_line || out_wide) {
                        finish_shot(missed, b, t);
                    }
                    else if ((t > 0.5 && speed < 0.05) || (touched && vb.x() > 0.2) || t > cfg.max_flight_time) {
                        finish_shot(on_target ? (touched ? "saved" : "stopped") : "wide", b, t);
                    }
                    break;
                }
                case Phase::RESTING:
                    // Wait out the rest, and for the keeper to be back on its feet
                    if (down) {
                        phase_since = now;
                    }
                    else if (t > cfg.rest_time) {
                        if (shot >= cfg.num_shots) {
                            phase = Phase::DONE;
                            log<INFO>(fmt::format(
                                "BENCHMARK DONE: {} on target: {} saved, {} conceded, {} stopped short; {} wide; "
                                "{} falls during shots, {} in all. Save rate (saves / (saves + goals)) = {:.0f}%",
                                n_on_target,
                                n_saved,
                                n_conceded,
                                n_stopped,
                                n_wide,
                                n_falls,
                                n_falls_total,
                                100.0 * n_saved / std::max(1, n_saved + n_conceded)));
                            csv.flush();
                        }
                        else {
                            place_next_shot();
                        }
                    }
                    break;
                default: break;
            }
        });
    }

    void KeeperShotBenchmark::place_next_shot() {
        std::uniform_real_distribution<double> U(0.0, 1.0);
        const auto lerp = [&](const Eigen::Vector2d& r) { return r.x() + (r.y() - r.x()) * U(rng); };
        const double d  = lerp(cfg.distance);
        const double a  = lerp(cfg.angle);
        start           = Eigen::Vector2d(cfg.goal_x + d * std::cos(a), d * std::sin(a));
        const double ty = (2.0 * U(rng) - 1.0) * cfg.target_spread * cfg.goal_half_width;
        target          = Eigen::Vector2d(cfg.goal_x, ty);
        launch_speed    = lerp(cfg.speed);
        on_target       = std::abs(ty) < cfg.goal_half_width - cfg.ball_radius;
        touched         = false;
        fell            = false;
        ++shot;

        auto cmd      = std::make_unique<NUSimBallCommand>();
        cmd->frame    = NUSimBallCommand::Frame::WORLD;
        cmd->position = Eigen::Vector3d(start.x(), start.y(), -1.0);
        cmd->velocity = Eigen::Vector3d::Zero();
        cmd->rolling  = false;
        emit(cmd);
        phase       = Phase::PLACED;
        phase_since = NUClear::clock::now();
        log<INFO>(fmt::format("SHOT {} placed at ({:.2f}, {:.2f}) -> y {:.2f} at {:.2f} m/s{}",
                              shot,
                              start.x(),
                              start.y(),
                              ty,
                              launch_speed,
                              on_target ? "" : " (wide)"));
    }

    void KeeperShotBenchmark::finish_shot(const std::string& outcome, const Eigen::Vector2d& ball, double t_flight) {
        n_on_target += on_target ? 1 : 0;
        n_saved += outcome == "saved" ? 1 : 0;
        n_conceded += outcome == "conceded" ? 1 : 0;
        n_stopped += outcome == "stopped" ? 1 : 0;
        n_wide += outcome == "wide" || outcome == "post" ? 1 : 0;
        n_falls += fell ? 1 : 0;
        csv << fmt::format("{},{:.3f},{:.3f},{:.3f},{:.2f},{},{},{},{},{:.2f},{:.3f},{:.3f},{:.3f}\n",
                           shot,
                           start.x(),
                           start.y(),
                           target.y(),
                           launch_speed,
                           int(on_target),
                           outcome,
                           int(touched),
                           int(fell),
                           t_flight,
                           ball.x(),
                           ball.y(),
                           keeper_y_at_launch);
        csv.flush();
        log<INFO>(fmt::format("SHOT {} {}{}{} | totals: {} saved, {} conceded, {} stopped, {} wide, {} falls",
                              shot,
                              outcome,
                              touched ? " (touched)" : "",
                              fell ? " (FELL)" : "",
                              n_saved,
                              n_conceded,
                              n_stopped,
                              n_wide,
                              n_falls));
        phase       = Phase::RESTING;
        phase_since = NUClear::clock::now();
    }

}  // namespace module::tools
