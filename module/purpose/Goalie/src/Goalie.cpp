/*
 * MIT License
 *
 * Copyright (c) 2023 NUbots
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
#include "Goalie.hpp"

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/input/GameState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/planning/LookAround.hpp"
#include "message/purpose/Player.hpp"
#include "message/purpose/Purpose.hpp"
#include "message/skill/Keep.hpp"
#include "message/strategy/FindBall.hpp"
#include "message/strategy/LookAtFeature.hpp"
#include "message/strategy/StandStill.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/strategy/Who.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/support/GlobalConfig.hpp"

#include "utility/math/euler.hpp"
#include "utility/strategy/soccer_strategy.hpp"

namespace module::purpose {
    using extension::Configuration;

    using Phase      = message::input::GameState::Phase;
    using GoalieTask = message::purpose::Goalie;

    using message::input::GameState;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robots;
    using message::planning::LookAround;
    using message::purpose::Attack;
    using message::purpose::FieldPlayer;
    using message::purpose::Purpose;
    using message::purpose::ReadyAttack;
    using message::purpose::SoccerPosition;
    using message::skill::Keep;
    using message::strategy::LookAtBall;
    using message::strategy::StandStill;
    using message::strategy::WalkToFieldPosition;
    using message::strategy::Who;
    using message::support::FieldDescription;
    using message::support::GlobalConfig;

    using utility::math::euler::pos_rpy_to_transform;

    Goalie::Goalie(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration>("Goalie.yaml").then([this](const Configuration& config) {
            // Use configuration here from file Goalie.yaml
            this->log_level                    = config["log_level"].as<NUClear::LogLevel>();
            cfg.equidistant_threshold          = config["equidistant_threshold"].as<double>();
            cfg.ball_threshold                 = config["ball_threshold"].as<double>();
            cfg.waiting_distance_from_line     = config["waiting_distance_from_line"].as<double>();
            cfg.goal_post_clearance            = config["goal_post_clearance"].as<double>();
            cfg.strafe_curve_depth             = config["strafe_curve_depth"].as<double>();
            cfg.localise_timeout               = std::chrono::seconds(config["localise_timeout"].as<int>());
            cfg.use_keep_policy                = config["use_keep_policy"].as<bool>();
            cfg.keep_attack_when_closest       = config["keep_attack_when_closest"].as<bool>();
            cfg.field_player_without_teammates = config["field_player_without_teammates"].as<bool>();
            const auto& clear                  = config["clear_loose_ball"];
            cfg.clear.enabled                  = clear["enabled"].as<bool>();
            cfg.clear.enter_speed              = clear["enter_speed"].as<double>();
            cfg.clear.exit_speed               = clear["exit_speed"].as<double>();
            cfg.clear.shot_speed               = clear["shot_speed"].as<double>();
            cfg.clear.exit_margin              = clear["exit_margin"].as<double>();
            cfg.clear.opponent_distance        = clear["opponent_distance"].as<double>();
            cfg.clear.ball_timeout             = clear["ball_timeout"].as<double>();
        });

        on<Provide<GoalieTask>,
           Optional<With<Ball>>,
           Optional<With<Robots>>,
           With<Sensors>,
           With<Field>,
           With<GameState>,
           With<GlobalConfig>,
           With<FieldDescription>,
           When<Phase, std::equal_to, Phase::PLAYING>>()
            .then([this](const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Robots>& robots,
                         const Sensors& sensors,
                         const Field& field,
                         const GameState& game_state,
                         const GlobalConfig& global_config,
                         const FieldDescription& fd) {
                // If play is stopped, stand still
                if (game_state.stopped) {
                    log<DEBUG>("Play is stopped, standing still.");
                    emit<Task>(std::make_unique<StandStill>());
                    return;
                }

                // Do not play until localisation has converged, e.g. when re-entering an already-playing
                // game after being unpenalised or restarted. Stand still and scan for field features so
                // the goalie doesn't walk to the wrong goal with a wrong or unconverged pose.
                if (!field.localised) {
                    // Start the timer the first time we notice we are not localised
                    if (!look_around_start) {
                        look_around_start = NUClear::clock::now();
                    }
                    // Only stand and look around for a limited time, then give up and play anyway
                    if (NUClear::clock::now() - *look_around_start < cfg.localise_timeout) {
                        log<DEBUG>("Not localised, standing still and looking around to localise.");
                        emit(std::make_unique<Purpose>(global_config.player_id,
                                                       SoccerPosition::UNKNOWN,
                                                       true,
                                                       false,
                                                       game_state.team.team_colour));
                        emit<Task>(std::make_unique<LookAround>(), 1);
                        emit<Task>(std::make_unique<StandStill>(), 1);
                        return;
                    }
                    log<DEBUG>("Look around timed out without localising, playing anyway.");
                }
                else {
                    // Localised, reset the timer for the next time localisation is lost
                    look_around_start.reset();
                }

                // Determine if the game is in a set play situation
                bool set_play = game_state.mode.value >= GameState::Mode::DIRECT_FREEKICK
                                && game_state.mode.value <= GameState::Mode::THROW_IN;

                bool teammates_exist =
                    robots && std::find_if(robots->robots.begin(), robots->robots.end(), [](const auto& robot) {
                                  return robot.teammate;
                              }) != robots->robots.end();

                // Act like a field player
                if (!teammates_exist && cfg.field_player_without_teammates) {
                    log<DEBUG>("No teammates, act as field player.");
                    emit<Task>(std::make_unique<FieldPlayer>());
                    return;
                }

                // General tasks
                emit<Task>(std::make_unique<LookAround>(), 1);  // Look around if can't see the ball
                emit<Task>(std::make_unique<LookAtBall>(), 2);  // Track the ball

                // The goalkeeper policy positions itself from the ball and its goal pose, so it guards the goal
                // whether or not the ball has been seen or is in our half. It only hands over to Attack when
                // configured to and closest to the ball.
                if (cfg.use_keep_policy) {
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::GOALIE,
                                                   true,
                                                   ball != nullptr,
                                                   game_state.team.team_colour));
                    // A loose ball in our penalty area: the keeper policy guards but does not go around a ball to
                    // clear it, so walk to it and play it up the field like a field player
                    const bool clear_now = cfg.clear.enabled && ball != nullptr && !set_play
                                           && should_clear(*ball, robots.get(), field, fd);
                    if (clear_now) {
                        std::vector<unsigned int> ignore{};
                        emit<Task>(std::make_unique<Attack>(utility::strategy::ball_possession(ball->rBWw,
                                                                                               robots ? *robots : Robots{},
                                                                                               field.Hfw,
                                                                                               sensors.Hrw,
                                                                                               cfg.ball_threshold,
                                                                                               cfg.equidistant_threshold,
                                                                                               global_config.player_id,
                                                                                               ignore)));
                        return;
                    }
                    if (cfg.clear.enabled && clearing) {
                        clearing = false;
                    }
                    if (cfg.keep_attack_when_closest && ball != nullptr && robots != nullptr && !set_play) {
                        const Eigen::Vector3d rBFf_keep = field.Hfw * ball->rBWw;
                        std::vector<unsigned int> ignore{};
                        const bool closest = rBFf_keep.x() > 0.0
                                             && utility::strategy::closest_to_ball_on_team(ball->rBWw,
                                                                                           *robots,
                                                                                           field.Hfw,
                                                                                           sensors.Hrw,
                                                                                           cfg.equidistant_threshold,
                                                                                           global_config.player_id,
                                                                                           ignore)
                                                    == global_config.player_id;
                        if (closest) {
                            log<DEBUG>("Goalie (keeper policy) is attacking.");
                            emit<Task>(
                                std::make_unique<Attack>(utility::strategy::ball_possession(ball->rBWw,
                                                                                            *robots,
                                                                                            field.Hfw,
                                                                                            sensors.Hrw,
                                                                                            cfg.ball_threshold,
                                                                                            cfg.equidistant_threshold,
                                                                                            global_config.player_id,
                                                                                            ignore)));
                            return;
                        }
                    }
                    emit<Task>(std::make_unique<Keep>());
                    return;
                }

                // If there's no ball message, we can't play, just look for the ball
                if (ball == nullptr) {
                    Eigen::Vector3d rPFf(fd.dimensions.field_length / 2.0 - cfg.waiting_distance_from_line, 0.0, 0.0);
                    Eigen::Isometry3d Hfr = pos_rpy_to_transform(rPFf, Eigen::Vector3d(0.0, 0.0, -M_PI));
                    emit<Task>(std::make_unique<WalkToFieldPosition>(Hfr, true));
                    log<DEBUG>("No ball message, waiting in middle of goals.");
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::GOALIE,
                                                   true,
                                                   false,
                                                   game_state.team.team_colour));
                    return;
                }

                emit(std::make_unique<Purpose>(global_config.player_id,
                                               SoccerPosition::GOALIE,
                                               true,
                                               true,
                                               game_state.team.team_colour));

                // If the ball is in our half, play
                Eigen::Vector3d rBFf = field.Hfw * ball->rBWw;
                if (rBFf.x() < 0.0) {
                    // Not in our half, just stay in spot and keep looking
                    Eigen::Vector3d rPFf(fd.dimensions.field_length / 2.0 - cfg.waiting_distance_from_line, 0.0, 0.0);
                    Eigen::Isometry3d Hfr = pos_rpy_to_transform(rPFf, Eigen::Vector3d(0.0, 0.0, -M_PI));
                    emit<Task>(std::make_unique<WalkToFieldPosition>(Hfr, true));
                    log<DEBUG>("Ball not in our half, waiting in middle of goals.");

                    return;
                }

                // Make an ignore list with inactive teammates
                std::vector<unsigned int> ignore_ids{};
                // Add inactive robots to the ignore list
                if (robots) {
                    for (const auto& robot : robots->robots) {
                        if (robot.teammate && !robot.purpose.active) {
                            ignore_ids.push_back(robot.purpose.player_id);
                        }
                    }
                }

                // The ball is in our half, so we can play
                const unsigned int closest_to_ball =
                    robots ? utility::strategy::closest_to_ball_on_team(ball->rBWw,
                                                                        *robots,
                                                                        field.Hfw,
                                                                        sensors.Hrw,
                                                                        cfg.equidistant_threshold,
                                                                        global_config.player_id,
                                                                        ignore_ids)
                           : global_config.player_id;
                bool is_closest = closest_to_ball == global_config.player_id;

                // Find who has the ball, if any
                // If there are no robots, use an empty vector
                Who ball_pos = utility::strategy::ball_possession(ball->rBWw,
                                                                  (robots ? *robots : Robots{}),
                                                                  field.Hfw,
                                                                  sensors.Hrw,
                                                                  cfg.ball_threshold,
                                                                  cfg.equidistant_threshold,
                                                                  global_config.player_id,
                                                                  ignore_ids);
                // The ball is in our half, and we are closest to the ball, defend the goals!
                if (is_closest && !set_play) {
                    log<DEBUG>("Goalie is attacking.");
                    emit<Task>(std::make_unique<Attack>(ball_pos));
                    return;
                }

                // Only ready to take the set play if it is ours, otherwise fall through and defend the goals
                if (is_closest && set_play && game_state.our_kick_off) {
                    log<DEBUG>("Goalie is in the best position to take our set play, readying attack.");
                    emit<Task>(std::make_unique<ReadyAttack>());
                    return;
                }

                // We are not the closest, but the ball is in our half, so we should defend the goals.
                // To do this we stay within the goals, following the ball's y position but bowing forward off the
                // line in a parabola as we approach the posts, and staying cfg.goal_post_clearance away from them
                double y_max      = fd.dimensions.goal_width / 2.0 - cfg.goal_post_clearance;
                double y_position = std::clamp(rBFf.y(), -y_max, y_max);
                double x_offset   = cfg.strafe_curve_depth * (y_position / y_max) * (y_position / y_max);
                Eigen::Vector3d rPFf(fd.dimensions.field_length / 2.0 - x_offset, y_position, 0.0);
                Eigen::Isometry3d Hfr = pos_rpy_to_transform(rPFf, Eigen::Vector3d(0.0, 0.0, -M_PI));
                emit<Task>(std::make_unique<WalkToFieldPosition>(Hfr, true));
            });

        on<Provide<GoalieTask>,
           With<FieldDescription>,
           With<GameState>,
           With<GlobalConfig>,
           When<Phase, std::equal_to, Phase::READY>>()
            .then([this](const FieldDescription& fd, const GameState& game_state, const GlobalConfig& global_config) {
                // Walk to middle of goals
                Eigen::Vector3d rPFf(fd.dimensions.field_length / 2.0 - cfg.waiting_distance_from_line, 0.0, 0.0);
                Eigen::Isometry3d Hfr = pos_rpy_to_transform(rPFf, Eigen::Vector3d(0.0, 0.0, -M_PI));
                emit<Task>(std::make_unique<WalkToFieldPosition>(Hfr, true));

                // Send purpose
                emit(std::make_unique<Purpose>(global_config.player_id,
                                               SoccerPosition::GOALIE,
                                               true,
                                               true,
                                               game_state.team.team_colour));
            });

        // When not in playing or ready state, send off the team colour and unknown state
        on<Provide<GoalieTask>, With<GameState>, With<GlobalConfig>>().then(
            [this](const GameState& game_state, const GlobalConfig& global_config) {
                emit(std::make_unique<Purpose>(global_config.player_id,
                                               SoccerPosition::UNKNOWN,
                                               true,
                                               true,
                                               game_state.team.team_colour));
            });
    }

    bool Goalie::should_clear(const Ball& ball, const Robots* robots, const Field& field, const FieldDescription& fd) {
        const auto& c = cfg.clear;
        // Field frame {f}: our goal is on +x, its line at field_length / 2
        const Eigen::Vector3d rBFf = field.Hfw * ball.rBWw;
        const Eigen::Vector3d vBf  = field.Hfw.linear() * ball.vBw;
        const double line_x        = fd.dimensions.field_length / 2.0;
        const double margin        = clearing ? c.exit_margin : 0.0;
        const double age = std::chrono::duration<double>(NUClear::clock::now() - ball.time_of_measurement).count();

        const bool fresh   = age < c.ball_timeout;
        const bool in_area = rBFf.x() > line_x - fd.dimensions.penalty_area_length - margin
                             && rBFf.x() < line_x + fd.dimensions.goal_depth
                             && std::abs(rBFf.y()) < fd.dimensions.penalty_area_width / 2.0 + margin;
        const double speed = vBf.head<2>().norm();
        const bool slow    = speed < (clearing ? c.exit_speed : c.enter_speed);
        const bool shot    = vBf.x() > c.shot_speed;
        bool opponent_near = false;
        if (robots != nullptr) {
            for (const auto& robot : robots->robots) {
                const Eigen::Vector3d rRFf = field.Hfw * robot.rRWw;
                if (!robot.teammate && (rRFf - rBFf).head<2>().norm() < c.opponent_distance) {
                    opponent_near = true;
                    log<DEBUG>("Opponent near the ball at", rRFf.x(), rRFf.y(), "id", robot.id);
                }
            }
        }

        const bool clear = field.localised && fresh && in_area && slow && !shot && !opponent_near;
        if (clear != clearing) {
            log<INFO>(clear ? "Clearing the loose ball from the penalty area at" : "Back to keeping goal; ball at",
                      rBFf.x(),
                      rBFf.y(),
                      "speed",
                      speed,
                      clear ? "" : (!fresh ? "(ball lost)" : !in_area ? "(out of the area)" : opponent_near ? "(opponent near)" : "(ball moving)"));
        }
        clearing = clear;
        return clear;
    }

}  // namespace module::purpose
