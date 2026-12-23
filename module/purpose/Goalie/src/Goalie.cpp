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
#include "message/strategy/FindBall.hpp"
#include "message/strategy/LookAtFeature.hpp"
#include "message/strategy/PlayBall.hpp"
#include "message/strategy/StandStill.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/strategy/Who.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/support/GlobalConfig.hpp"

#include "utility/math/euler.hpp"
#include "utility/strategy/play_evaluation.hpp"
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
    using message::purpose::SoccerPosition;
    using message::strategy::LookAtBall;
    using message::strategy::PlayBallState;
    using message::strategy::StandStill;
    using message::strategy::WalkToFieldPosition;
    using message::strategy::Who;
    using message::support::FieldDescription;
    using message::support::GlobalConfig;

    using utility::math::euler::pos_rpy_to_transform;

    Goalie::Goalie(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration>("Goalie.yaml").then([this](const Configuration& config) {
            // Use configuration here from file Goalie.yaml
            this->log_level                = config["log_level"].as<NUClear::LogLevel>();
            cfg.equidistant_threshold      = config["equidistant_threshold"].as<double>();
            cfg.ball_threshold             = config["ball_threshold"].as<double>();
            cfg.waiting_distance_from_line = config["waiting_distance_from_line"].as<double>();
            cfg.goal_post_clearance        = config["goal_post_clearance"].as<double>();
            cfg.distance_out               = config["distance_out"].as<double>();
            cfg.stop_threshold             = config["stop_threshold"].as<double>();
            cfg.stopped_threshold          = config["stopped_threshold"].as<double>();
            cfg.play_hysteresis            = config["play_hysteresis"].as<double>();
            cfg.localise_timeout           = std::chrono::seconds(config["localise_timeout"].as<int>());

            const auto& up        = config["come_up"];
            cfg.come_up           = up["enabled"].as<bool>();
            cfg.up.behind         = up["behind"].as<double>();
            cfg.up.furthest       = up["furthest"].as<double>();
            cfg.up.fan            = up["fan"].as<double>();
            cfg.up.off_line       = up["off_line"].as<double>();
            cfg.up.room           = up["room"].as<double>();
            cfg.up_hold           = up["hold"].as<double>();
            cfg.pass_expect_time  = up["pass_expect_time"].as<double>();
            cfg.pass_follow_time  = up["pass_follow_time"].as<double>();
            cfg.committed_timeout = up["committed_timeout"].as<double>();
        });

        on<Provide<GoalieTask>,
           Optional<With<Ball>>,
           Optional<With<Robots>>,
           Optional<With<PlayBallState>>,
           With<Sensors>,
           With<Field>,
           With<GameState>,
           With<GlobalConfig>,
           With<FieldDescription>,
           When<Phase, std::equal_to, Phase::PLAYING>>()
            .then([this](const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Robots>& robots,
                         const std::shared_ptr<const PlayBallState>& play_ball_state,
                         const Sensors& sensors,
                         const Field& field,
                         const GameState& game_state,
                         const GlobalConfig& global_config,
                         const FieldDescription& fd) {
                const bool was_attacking = attacking;
                attacking                = false;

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
                if (!teammates_exist) {
                    log<DEBUG>("No teammates, act as field player.");
                    emit<Task>(std::make_unique<FieldPlayer>());
                    return;
                }

                // General tasks
                emit<Task>(std::make_unique<LookAround>(), 1);  // Look around if can't see the ball
                emit<Task>(std::make_unique<LookAtBall>(), 2);  // Track the ball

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

                Eigen::Vector3d rBFf = field.Hfw * ball->rBWw;

                // Where we defend the goal from: out towards the ball, between it and the middle of our goal, where we
                // cover more of the goal than on its line, facing the ball
                utility::strategy::evaluation::Model model{};
                model.field_length   = fd.dimensions.field_length;
                model.field_width    = fd.dimensions.field_width;
                model.goal_width     = fd.dimensions.goal_width;
                Eigen::Vector2d spot = utility::strategy::evaluation::goalie_spot(rBFf.head<2>(),
                                                                                  cfg.distance_out,
                                                                                  cfg.waiting_distance_from_line,
                                                                                  cfg.goal_post_clearance,
                                                                                  model);
                // A ball on its way into our goal: get in front of it
                const auto save = utility::strategy::evaluation::save_spot(
                    (field.Hfw * sensors.Hrw.inverse().translation()).head<2>(),
                    rBFf.head<2>(),
                    (field.Hfw.linear() * ball->vBw).head<2>(),
                    cfg.waiting_distance_from_line,
                    model);
                if (save.has_value() != saving) {
                    log<INFO>(save ? "Moving to stop a ball going in" : "No ball going in any more");
                    saving = save.has_value();
                }

                // A teammate has the ball: come up to where it can pass back to us, and play the ball if it does
                if (cfg.come_up && !set_play) {
                    const auto now   = NUClear::clock::now();
                    const auto since = [&](const NUClear::clock::time_point& t) {
                        return std::chrono::duration<double>(now - t).count();
                    };
                    const Eigen::Vector2d rGFf = (field.Hfw * sensors.Hrw.inverse().translation()).head<2>();
                    std::vector<Eigen::Vector2d> opponents{};
                    bool nearer_has_ball = false;
                    for (const auto& robot : robots->robots) {
                        const Eigen::Vector2d rRFf = (field.Hfw * robot.rRWw).head<2>();
                        if (!robot.teammate) {
                            opponents.push_back(rRFf);
                            continue;
                        }
                        const double distance = (rRFf - rBFf.head<2>()).norm();
                        const double ours     = (rGFf - rBFf.head<2>()).norm();
                        if (robot.purpose.has_ball) {
                            last_ours       = now;
                            nearer_has_ball = nearer_has_ball || distance < ours;
                        }
                        if (robot.purpose.pass_target == global_config.player_id
                            && utility::strategy::can_be_passer(distance, ours)) {
                            told_of_pass = now;
                        }
                    }
                    const double told        = since(told_of_pass);
                    constexpr double ROLLING = 0.4;  // m/s
                    const bool pass_coming   = told < cfg.pass_expect_time
                                             || (told < cfg.pass_follow_time && ball->vBw.head<2>().norm() > ROLLING);
                    const bool committed = play_ball_state != nullptr && play_ball_state->committed
                                           && since(play_ball_state->timestamp) < cfg.committed_timeout;
                    if (pass_coming || (committed && !nearer_has_ball)) {
                        log<DEBUG>("Goalie is playing a pass.");
                        attacking = true;
                        emit<Task>(
                            std::make_unique<Attack>(utility::strategy::ball_possession(ball->rBWw,
                                                                                        *robots,
                                                                                        field.Hfw,
                                                                                        sensors.Hrw,
                                                                                        cfg.ball_threshold,
                                                                                        cfg.equidistant_threshold,
                                                                                        global_config.player_id,
                                                                                        std::vector<unsigned int>{})),
                            3);
                        return;
                    }
                    const auto up_spot =
                        since(last_ours) < cfg.up_hold
                            ? utility::strategy::evaluation::goalie_up_spot(rBFf.head<2>(), opponents, cfg.up, model)
                            : std::nullopt;
                    if (up_spot.has_value() != up) {
                        up = up_spot.has_value();
                        log<INFO>(up ? "Coming up to be passed to" : "Back to the goal");
                    }
                    spot = up_spot.value_or(spot);
                }
                if (save) {
                    spot = *save;
                }
                const Eigen::Isometry3d Hfg = pos_rpy_to_transform(
                    Eigen::Vector3d(spot.x(), spot.y(), 0.0),
                    Eigen::Vector3d(0.0, 0.0, std::atan2(rBFf.y() - spot.y(), rBFf.x() - spot.x())));

                if (rBFf.x() < 0.0) {
                    // Not in our half, just stay in spot and keep looking
                    emit<Task>(
                        std::make_unique<WalkToFieldPosition>(Hfg, true, cfg.stop_threshold, cfg.stopped_threshold));
                    log<DEBUG>("Ball not in our half, minding the goal.");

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
                // (in our third only: further out it is the field players' ball, and our goal would be left open. Nor
                // is it ours if a teammate says it has it)
                const bool teammate_has_ball =
                    std::any_of(robots->robots.begin(), robots->robots.end(), [](const auto& robot) {
                        return robot.teammate && robot.purpose.has_ball;
                    });
                const bool ours_to_play =
                    utility::strategy::goalie_plays_ball(rBFf.x(),
                                                         fd.dimensions.field_length,
                                                         was_attacking ? cfg.play_hysteresis : 0.0);
                if (is_closest && !set_play && ours_to_play && !teammate_has_ball) {
                    log<DEBUG>("Goalie is attacking.");
                    attacking = true;
                    // Above the looks, as the ball skills look for the ball themselves and need the head to run
                    emit<Task>(std::make_unique<Attack>(ball_pos), 3);
                    return;
                }

                // A goal kick is ours to take. Any other set play is the field players', and we defend the goals
                if (set_play && game_state.our_kick_off
                    && utility::strategy::goalie_takes_restart(game_state.mode.value == GameState::Mode::GOAL_KICK,
                                                               rBFf.x(),
                                                               fd.dimensions.field_length)
                    && !teammate_has_ball) {
                    log<DEBUG>("Goalie is taking our goal kick.");
                    emit<Task>(std::make_unique<Attack>(ball_pos), 3);
                    return;
                }

                // We are not the closest, but the ball is in our half, so we should defend the goals.
                emit<Task>(std::make_unique<WalkToFieldPosition>(Hfg, true, cfg.stop_threshold, cfg.stopped_threshold));
            });

        on<Provide<GoalieTask>,
           With<FieldDescription>,
           With<GameState>,
           With<GlobalConfig>,
           When<Phase, std::equal_to, Phase::READY>>()
            .then([this](const FieldDescription& fd, const GameState& game_state, const GlobalConfig& global_config) {
                // Walk to middle of goals: on the line for the opponents' penalty kick, as the rules want
                const bool their_penalty = game_state.mode == GameState::Mode::PENALTYKICK && !game_state.our_kick_off;
                const double off_line    = their_penalty ? 0.0 : cfg.waiting_distance_from_line;
                Eigen::Vector3d rPFf(fd.dimensions.field_length / 2.0 - off_line, 0.0, 0.0);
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

}  // namespace module::purpose
