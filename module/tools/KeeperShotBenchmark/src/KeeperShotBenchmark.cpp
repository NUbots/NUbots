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
#include "message/skill/Keep.hpp"
#include "message/strategy/FallRecovery.hpp"
#include "message/strategy/LookAtFeature.hpp"

#include "utility/support/yaml_expression.hpp"

namespace module::tools {

    using extension::Configuration;
    using message::input::NUSimBallCommand;
    using message::input::NUSimGroundTruthState;
    using message::skill::Keep;
    using message::strategy::FallRecovery;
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
            rng.seed(cfg.seed);
        });

        on<Startup>().then([this] {
            // What purpose::Goalie does while defending: the keeper policy, the head on the ball, fall recovery
            emit<Task>(std::make_unique<Keep>(), 1);
            emit<Task>(std::make_unique<LookAtBall>(), 2);
            emit<Task>(std::make_unique<FallRecovery>(), 3);
            csv.open(cfg.csv_path);
            csv << "shot,start_x,start_y,target_y,speed,on_target,outcome,touched,fell,t_flight,ball_x,ball_y,"
                   "keeper_y_at_launch\n";
            phase       = Phase::WAIT_START;
            phase_since = NUClear::clock::now();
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
