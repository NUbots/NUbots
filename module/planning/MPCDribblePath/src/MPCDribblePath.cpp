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
#include "MPCDribblePath.hpp"

#include <cmath>

#include "extension/Configuration.hpp"

#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/planning/DribblePath.hpp"
#include "message/skill/BallSkill.hpp"

#include "utility/nusight/NUhelpers.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::planning {

    using extension::Configuration;

    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robots;
    using message::planning::DribbleTo;
    using message::skill::BallSkill;

    using utility::nusight::graph;
    using utility::support::Expression;

    namespace {
        /// @brief A world point in the robot's yaw frame: at the torso, rotated by its heading only
        struct YawFrame {
            Eigen::Vector2d origin = Eigen::Vector2d::Zero();
            double yaw             = 0.0;

            explicit YawFrame(const Eigen::Isometry3d& Hrw) {
                const Eigen::Isometry3d Hwr = Hrw.inverse();
                origin                      = Hwr.translation().head<2>();
                yaw                         = std::atan2(Hwr.linear()(1, 0), Hwr.linear()(0, 0));
            }

            [[nodiscard]] Eigen::Vector2d to_local(const Eigen::Vector2d& rPWw) const {
                return Eigen::Rotation2Dd(-yaw) * (rPWw - origin);
            }
        };
    }  // namespace

    MPCDribblePath::MPCDribblePath(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<MPCDribblePath>>("MPCDribblePath.yaml").then([this](const Configuration& config) {
            this->log_level = config["log_level"].as<NUClear::LogLevel>();

            cfg.mpc.min_speed       = config["min_speed"].as<double>();
            cfg.mpc.max_speed       = config["max_speed"].as<double>();
            cfg.mpc.min_turn_radius = config["min_turn_radius"].as<double>();
            cfg.mpc.w_position      = config["w_position"].as<double>();
            cfg.mpc.huber_delta     = config["huber_delta"].as<double>();
            cfg.mpc.w_heading       = config["w_heading"].as<double>();
            cfg.mpc.heading_radius  = config["heading_radius"].as<double>();
            cfg.mpc.w_speed         = config["w_speed"].as<double>();
            cfg.mpc.w_curvature     = config["w_curvature"].as<double>();
            cfg.mpc.w_rate          = config["w_rate"].as<Expression>();
            cfg.mpc.obstacle_radius = config["obstacle_radius"].as<double>();
            cfg.mpc.w_slack         = config["w_slack"].as<double>();
            cfg.mpc.max_iterations  = config["max_iterations"].as<int>();
            cfg.time_budget         = config["time_budget"].as<double>();
            cfg.stale_time          = config["stale_time"].as<double>();
            cfg.command_lookahead   = std::clamp(config["command_lookahead"].as<int>(), 1, dribble_mpc::DribbleMPC::N);
            cfg.arrive_radius       = config["arrive_radius"].as<double>();

            if (mpc == nullptr) {
                mpc = std::make_unique<dribble_mpc::DribbleMPC>(cfg.mpc);
            }
            else {
                mpc->configure(cfg.mpc);
            }
        });

        on<Provide<DribbleTo>,
           With<Sensors>,
           With<Field>,
           Optional<With<Ball>>,
           Optional<With<Robots>>,
           Sync<MPCDribblePath>>()
            .then([this](const DribbleTo& dribble_to,
                         const Sensors& sensors,
                         const Field& field,
                         const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Robots>& robots) {
                if (mpc == nullptr) {
                    return;
                }
                auto send = [this](const Eigen::Vector2d& velocity) {
                    auto task      = std::make_unique<BallSkill>();
                    task->type     = BallSkill::Type::DRIBBLE;
                    task->velocity = velocity;
                    last_command   = velocity;
                    emit<Task>(std::move(task));
                };

                const auto now     = NUClear::clock::now();
                const double since = std::chrono::duration<double>(now - last_plan_time).count();
                // The MPC steps in DT; a request well before the next step resends the last command
                if (since < 0.5 * dribble_mpc::DribbleMPC::DT) {
                    send(last_command);
                    return;
                }
                if (since > cfg.stale_time) {
                    mpc->reset();
                    last_command   = Eigen::Vector2d::Zero();
                    last_curvature = 0.0;
                }
                last_plan_time = now;

                const YawFrame frame(sensors.Hrw);
                const Eigen::Vector3d rTWw = field.Hfw.inverse() * Eigen::Vector3d(dribble_to.rTFf.x(),
                                                                                   dribble_to.rTFf.y(),
                                                                                   0.0);
                const Eigen::Vector2d target = frame.to_local(rTWw.head<2>());
                const Eigen::Vector2d rBRr   = ball != nullptr ? frame.to_local(ball->rBWw.head<2>())
                                                               : Eigen::Vector2d(0.2, 0.0);

                // Asked to hold, or there: hold the ball (the policy holds it for commands under half its minimum)
                if (dribble_to.speed < 0.5 * cfg.mpc.min_speed || (target - rBRr).norm() < cfg.arrive_radius) {
                    mpc->reset();
                    last_curvature = 0.0;
                    send(Eigen::Vector2d::Zero());
                    return;
                }

                // The ball moves as it was last told, the robot having turned to follow it
                dribble_mpc::Start start{};
                start.position  = rBRr;
                start.speed     = last_command.norm();
                start.heading   = start.speed > 0.0 ? std::atan2(last_command.y(), last_command.x()) : 0.0;
                start.curvature = start.speed > 0.0 ? last_curvature : 0.0;
                if (start.speed < cfg.mpc.min_speed) {
                    start.speed = cfg.mpc.min_speed;
                }

                // Opponents are the obstacles; teammates are left to get out of the way
                std::vector<Eigen::Vector2d> obstacles{};
                if (robots) {
                    for (const auto& robot : robots->robots) {
                        if (!robot.teammate) {
                            obstacles.emplace_back(frame.to_local(robot.rRWw.head<2>()));
                        }
                    }
                }

                const Eigen::Vector2d to_target = target - rBRr;
                const double bearing            = std::atan2(to_target.y(), to_target.x());
                const auto solution =
                    mpc->solve(start, Eigen::Vector3d(target.x(), target.y(), bearing), dribble_to.speed, obstacles);

                Eigen::Vector2d command;
                const bool fallback = !solution.success || solution.solve_time > cfg.time_budget;
                if (fallback) {
                    // Straight at the target at the slowest dribble, turning no faster than the policy holds
                    const double max_turn = cfg.mpc.min_speed / cfg.mpc.min_turn_radius * cfg.command_lookahead
                                            * dribble_mpc::DribbleMPC::DT;
                    const double heading =
                        start.heading + std::clamp(std::remainder(bearing - start.heading, 2.0 * M_PI), -max_turn,
                                                   max_turn);
                    command        = cfg.mpc.min_speed * Eigen::Vector2d(std::cos(heading), std::sin(heading));
                    last_curvature = 0.0;
                    mpc->reset();
                    ++fallbacks;
                    log<DEBUG>("Dribble MPC fell back:", solution.status_string(), "in", solution.solve_time * 1e3,
                               "ms");
                }
                else {
                    const auto& first = solution.states[1];
                    const auto& ahead = solution.states[cfg.command_lookahead];
                    command           = first(3) * Eigen::Vector2d(std::cos(ahead(2)), std::sin(ahead(2)));
                    last_curvature    = first(4);
                }
                send(command);

                emit(graph("Dribble MPC Command", command.x(), command.y()));
                emit(graph("Dribble MPC Speed and Curvature", command.norm(), last_curvature));
                emit(graph("Dribble MPC Solve Time (ms)", solution.solve_time * 1e3));
                emit(graph("Dribble MPC Iterations", solution.iterations));
                emit(graph("Dribble MPC Fallback", fallback ? 1.0 : 0.0));
            });

        on<Every<10, std::chrono::seconds>, Sync<MPCDribblePath>>().then([this] {
            if (fallbacks > 0) {
                log<WARN>("Dribble MPC fell back", fallbacks, "times in the last 10 s");
                fallbacks = 0;
            }
        });
    }

}  // namespace module::planning
