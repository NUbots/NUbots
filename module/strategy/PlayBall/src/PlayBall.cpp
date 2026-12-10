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
#include "PlayBall.hpp"

#include <fmt/format.h>

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/behaviour/state/Stability.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/skill/BallSkill.hpp"
#include "message/strategy/PlayBall.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/support/GlobalConfig.hpp"

#include "utility/math/euler.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::strategy {

    using extension::Configuration;

    using PlayBallTask = message::strategy::PlayBall;
    using message::behaviour::state::Stability;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robots;
    using message::skill::BallSkill;
    using message::strategy::PlayBallState;
    using message::strategy::WalkToFieldPosition;
    using message::support::FieldDescription;
    using message::support::GlobalConfig;
    using utility::math::euler::pos_rpy_to_transform;
    using utility::support::Expression;

    PlayBall::PlayBall(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration>("PlayBall.yaml").then([this](const Configuration& config) {
            this->log_level  = config["log_level"].as<NUClear::LogLevel>();
            cfg.ball_timeout = config["ball_timeout"].as<double>();

            play_ball::Config c;
            const auto& a          = config["approach"];
            c.approach_offset      = a["offset"].as<double>();
            c.approach_goal_weight = a["goal_weight"].as<double>();
            c.pickup_distance      = a["pickup_distance"].as<double>();
            c.pickup_cone          = a["pickup_cone"].as<double>();
            c.pickup_max_ball_speed = a["pickup_max_ball_speed"].as<double>();

            const auto& i           = config["incoming"];
            c.incoming_min_speed    = i["min_speed"].as<double>();
            c.incoming_radius       = i["radius"].as<double>();
            c.incoming_horizon      = i["horizon"].as<double>();
            c.incoming_max_distance = i["max_distance"].as<double>();
            c.intercept_reach       = i["intercept_reach"].as<double>();

            const auto& r         = config["receive"];
            c.zone                = Eigen::Vector2d(r["zone"].as<Expression>());
            c.zone_radius         = r["zone_radius"].as<double>();
            c.trap_speed          = r["trap_speed"].as<double>();
            c.settle_time         = r["settle_time"].as<double>();
            c.takeover_distance   = r["takeover_distance"].as<double>();
            c.takeover_speed      = r["takeover_speed"].as<double>();
            c.takeover_time       = r["takeover_time"].as<double>();
            c.miss_distance       = r["miss_distance"].as<double>();
            c.miss_closing_speed  = r["miss_closing_speed"].as<double>();
            c.miss_grace          = r["miss_grace"].as<double>();
            c.receive_timeout     = r["timeout"].as<double>();

            const auto& d   = config["dribble"];
            c.dribble_speed = d["speed"].as<double>();
            c.lost_distance = d["lost_distance"].as<double>();

            const auto& k    = config["kick"];
            c.kick_reach     = k["reach"].as<double>();
            c.kick_cone      = k["cone"].as<double>();
            c.kick_speed_min = k["speed_min"].as<double>();
            c.kick_speed_max = k["speed_max"].as<double>();
            c.kick_max_angle = k["max_angle"].as<double>();
            c.power_speed    = k["power_speed"].as<double>();
            c.power_angle    = k["power_angle"].as<double>();
            c.kick_lockout   = k["lockout"].as<double>();

            const auto& s    = config["shoot"];
            c.shoot_range    = s["range"].as<double>();
            c.shot_speed     = s["speed"].as<double>();
            c.shot_max_angle = s["max_angle"].as<double>();
            c.goal_aim_inset = s["goal_aim_inset"].as<double>();

            const auto& p        = config["pass"];
            c.pass_enabled       = p["enabled"].as<bool>();
            c.min_possession     = p["min_possession"].as<double>();
            c.max_dribble_time   = p["max_dribble_time"].as<double>();
            c.pass_min_distance  = p["min_distance"].as<double>();
            c.pass_max_distance  = p["max_distance"].as<double>();
            c.pass_max_angle     = p["max_angle"].as<double>();
            c.pass_min_progress  = p["min_progress"].as<double>();
            c.lane_radius        = p["lane_radius"].as<double>();
            c.pass_arrival_speed = p["arrival_speed"].as<double>();
            c.rolling_decel      = p["rolling_decel"].as<double>();

            logic.configure(c);
        });

        on<Start<PlayBallTask>>().then([this] {
            logic.reset();
            last_step.reset();
            last_phase = play_ball::Phase::APPROACH;
            log<DEBUG>("Playing the ball");
        });

        on<Provide<PlayBallTask>,
           Every<25, Per<std::chrono::seconds>>,
           With<Sensors>,
           With<Field>,
           With<FieldDescription>,
           With<GlobalConfig>,
           Optional<With<Ball>>,
           Optional<With<Robots>>,
           Optional<With<Stability>>,
           Single>()
            .then([this](const Sensors& sensors,
                         const Field& field,
                         const FieldDescription& fd,
                         const GlobalConfig& global_config,
                         const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Robots>& robots,
                         const std::shared_ptr<const Stability>& stability) {
                const auto now = NUClear::clock::now();
                const double dt =
                    last_step ? std::clamp(std::chrono::duration<double>(now - *last_step).count(), 0.0, 0.2) : 0.0;
                last_step = now;

                // The get-up skill has the servos while fallen, and the ball has moved on by the time it is up
                if (stability != nullptr && *stability == Stability::FALLEN) {
                    logic.reset();
                }

                // The world, in the field frame {f}
                play_ball::World w;
                const Eigen::Isometry3d Hfr = field.Hfw * sensors.Hrw.inverse();
                w.robot                     = Hfr.translation().head<2>();
                w.yaw                       = std::atan2(Hfr.linear()(1, 0), Hfr.linear()(0, 0));
                w.goal                      = Eigen::Vector2d(-fd.dimensions.field_length / 2.0, 0.0);
                w.goal_width                = fd.dimensions.goal_width;
                if (ball != nullptr) {
                    const double age = std::chrono::duration<double>(now - ball->time_of_measurement).count();
                    w.ball_valid     = age < cfg.ball_timeout;
                    w.ball           = (field.Hfw * ball->rBWw).head<2>();
                    w.ball_vel       = (field.Hfw.linear() * ball->vBw).head<2>();
                }
                if (robots != nullptr) {
                    for (const auto& robot : robots->robots) {
                        const Eigen::Vector2d position = (field.Hfw * robot.rRWw).head<2>();
                        if (!robot.teammate) {
                            w.opponents.push_back(position);
                        }
                        else if (robot.purpose.player_id != global_config.player_id && robot.purpose.active) {
                            w.teammates.push_back({robot.purpose.player_id, position});
                        }
                    }
                }

                const play_ball::Decision decision = logic.tick(w, dt);

                if (decision.intercepting != last_intercepting) {
                    log<INFO>(decision.intercepting ? "Walking to meet a pass" : "Stopped walking to meet a pass");
                    last_intercepting = decision.intercepting;
                }

                if (decision.phase != last_phase) {
                    std::string why{};
                    if (decision.phase == play_ball::Phase::KICK) {
                        why = decision.shot ? fmt::format(" (shot at {:.1f} m/s, {:.1f} m from goal)",
                                                          decision.command_field.norm(),
                                                          (w.goal - w.ball).norm())
                                            : fmt::format(" (pass to {} at {:.1f} m/s)",
                                                          decision.pass_target,
                                                          decision.command_field.norm());
                    }
                    else if (decision.phase == play_ball::Phase::RECEIVE && decision.incoming) {
                        why = " (pass rolling in)";
                    }
                    log<INFO>(play_ball::name(last_phase), "->", play_ball::name(decision.phase) + why);
                    last_phase = decision.phase;
                }

                // Exactly one of the walk and the ball skills, so that only one policy steps
                if (decision.phase == play_ball::Phase::APPROACH) {
                    const Eigen::Vector3d rDFf(decision.walk_position.x(), decision.walk_position.y(), 0.0);
                    emit<Task>(std::unique_ptr<BallSkill>(nullptr));
                    emit<Task>(std::make_unique<WalkToFieldPosition>(
                        pos_rpy_to_transform(rDFf, Eigen::Vector3d(0.0, 0.0, decision.walk_heading)),
                        false));
                }
                else {
                    auto task = std::make_unique<BallSkill>();
                    switch (decision.phase) {
                        case play_ball::Phase::RECEIVE: task->type = BallSkill::Type::RECEIVE; break;
                        case play_ball::Phase::DRIBBLE: task->type = BallSkill::Type::DRIBBLE; break;
                        default: task->type = BallSkill::Type::KICK; break;
                    }
                    task->velocity = decision.command_local;
                    emit<Task>(std::unique_ptr<WalkToFieldPosition>(nullptr));
                    emit<Task>(std::move(task));
                }

                auto state         = std::make_unique<PlayBallState>();
                state->timestamp   = now;
                state->phase       = PlayBallState::Phase(static_cast<int>(decision.phase));
                state->committed   = decision.committed;
                state->incoming    = decision.incoming;
                state->shot        = decision.shot;
                state->pass_target = decision.pass_target;
                state->command     = decision.command_field;
                emit(state);
            });
    }

}  // namespace module::strategy
