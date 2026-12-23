/*
 * MIT License
 *
 * Copyright (c) 2025 NUbots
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
#include "FieldPlayer.hpp"

#include "roles.hpp"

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
#include "message/strategy/TimeToBall.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/strategy/Who.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/support/GlobalConfig.hpp"

#include "utility/strategy/play_evaluation.hpp"
#include "utility/strategy/positioning.hpp"
#include "utility/strategy/soccer_strategy.hpp"

namespace module::purpose {

    using extension::Configuration;

    using FieldPlayerMsg = message::purpose::FieldPlayer;
    using Phase          = message::input::GameState::Phase;

    using message::input::GameState;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robots;
    using message::planning::LookAround;
    using message::purpose::Attack;
    using message::purpose::Defend;
    using message::purpose::Formation;
    using message::purpose::Purpose;
    using message::purpose::ReadyAttack;
    using message::purpose::SoccerPosition;
    using message::purpose::Support;
    using message::strategy::FindBall;
    using message::strategy::LookAtBall;
    using message::strategy::LookForStaleFeatures;
    using message::strategy::PlayBallState;
    using message::strategy::StandStill;
    using message::strategy::TimeToBall;
    using message::strategy::WalkToFieldPosition;
    using message::strategy::Who;
    using message::support::FieldDescription;
    using message::support::GlobalConfig;

    FieldPlayer::FieldPlayer(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration>("FieldPlayer.yaml").then([this](const Configuration& config) {
            // Use configuration here from file FieldPlayer.yaml
            this->log_level                       = config["log_level"].as<NUClear::LogLevel>();
            cfg.ball_threshold                    = config["ball_threshold"].as<double>();
            cfg.equidistant_threshold             = config["equidistant_threshold"].as<double>();
            cfg.ball_off_center_threshold         = config["ball_off_center_threshold"].as<double>();
            cfg.estimated_walk_speed              = config["estimated_walk_speed"].as<double>();
            cfg.estimated_turn_speed              = config["estimated_turn_speed"].as<double>();
            cfg.approach_distance_behind_ball     = config["approach_distance_behind_ball"].as<double>();
            cfg.attack_equidistant_time_threshold = config["attack_equidistant_time_threshold"].as<double>();
            cfg.center_circle_offset              = config["center_circle_offset"].as<double>();
            cfg.penalty_margin                    = config["penalty_margin"].as<double>();
            cfg.max_localisation_cost             = config["max_localisation_cost"].as<double>();
            cfg.search_when_lost                  = config["search_when_lost"].as<bool>();
            cfg.localise_timeout                  = std::chrono::seconds(config["localise_timeout"].as<int>());
            cfg.ball_rolling_decel                = config["ball_rolling_decel"].as<double>();
            cfg.ball_rolling_min_speed            = config["ball_rolling_min_speed"].as<double>();
            cfg.pass_expect_time                  = config["pass_expect_time"].as<double>();
            cfg.pass_follow_time                  = config["pass_follow_time"].as<double>();
            cfg.ownership_switch_margin           = config["ownership_switch_margin"].as<double>();
            cfg.committed_timeout                 = config["committed_timeout"].as<double>();
            cfg.attack_by_ownership               = config["attack_by_ownership"].as<bool>();
            cfg.support_in_open_play              = config["support_in_open_play"].as<bool>();
            cfg.opponent_reaction                 = config["opponent_reaction"].as<double>();
            cfg.opponents_first_margin            = config["opponents_first_margin"].as<double>();
            cfg.lone_defend_hysteresis            = config["lone_defend_hysteresis"].as<double>();
        });

        on<Configuration>("Formation.yaml").then([this](const Configuration& config) {
            cfg.formation_player_ids.clear();
            for (auto mode : config["modes"]) {
                std::string mode_name = mode.first.as<std::string>();
                for (auto robot : mode.second["robots"]) {
                    cfg.formation_player_ids[mode_name].insert(std::stoi(robot.first.as<std::string>()));
                }
            }
        });

        // Whose kick-off it is, as the game controller says while the teams get ready
        on<Trigger<GameState>>().then([this](const GameState& game_state) {
            if (game_state.phase == GameState::Phase::READY || game_state.phase == GameState::Phase::SET) {
                kick_off_ours = game_state.our_kick_off;
            }
        });

        // PLAYING state
        on<Provide<FieldPlayerMsg>,
           Optional<With<Ball>>,
           Optional<With<Robots>>,
           Optional<With<Field>>,
           With<Sensors>,
           With<GameState>,
           With<GlobalConfig>,
           With<FieldDescription>,
           Optional<With<PlayBallState>>,
           When<Phase, std::equal_to, Phase::PLAYING>>()
            .then([this](const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Robots>& robots,
                         const std::shared_ptr<const Field>& field,
                         const Sensors& sensors,
                         const GameState& game_state,
                         const GlobalConfig& global_config,
                         const FieldDescription& fd,
                         const std::shared_ptr<const PlayBallState>& play_ball_state) {
                // If play is stopped, stand still
                if (game_state.stopped) {
                    log<DEBUG>("Play is stopped, standing still.");
                    emit<Task>(std::make_unique<StandStill>());
                    return;
                }

                // Do not play until localisation has converged, e.g. when re-entering an already-playing
                // game after being unpenalised or restarted. Stand still and scan for field features so
                // the robot doesn't run out with a wrong or unconverged pose.
                if (!field || !field->localised) {
                    // Start the timer the first time we notice we are not localised
                    if (!look_around_start) {
                        look_around_start = NUClear::clock::now();
                    }
                    // Only stand and look around for a limited time, then give up and play anyway
                    if (NUClear::clock::now() - *look_around_start < cfg.localise_timeout) {
                        log<DEBUG>("Not localised, standing still and looking around to localise.");
                        in_formation = false;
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

                // Search if no ball or field
                if (!field || !ball) {
                    log<DEBUG>("No field or ball, searching for landmarks to localise.");
                    emit<Task>(std::make_unique<FindBall>());
                    return;
                }

                // If the robot is uncertain about its position, it should not play
                if (cfg.search_when_lost && field->cost > cfg.max_localisation_cost) {
                    log<DEBUG>("Field cost is too high, not playing.");
                    in_formation = false;
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::UNKNOWN,
                                                   true,
                                                   false,
                                                   game_state.team.team_colour));

                    // Search for landmarks to localise
                    emit<Task>(std::make_unique<FindBall>());
                    return;
                }

                // General tasks
                emit<Task>(std::make_unique<LookAtBall>(), 1);  // Track the ball
                // Higher priority than LookAtBall so it can take the head to re-localise when needed.
                // It only emits a LookAround when the ball is stale or localisation cost is too high, so it
                // releases the head back to ball tracking as soon as features are fresh again.
                // Attack is higher than both, as the ball skills look for the ball themselves and need the head to run.
                emit<Task>(std::make_unique<LookForStaleFeatures>(), 2);

                // If there's no ball message, we can't play, just look for the ball
                if (ball == nullptr) {
                    return;
                }

                // Make an ignore list with inactive teammates
                std::vector<unsigned int> ignore_ids{};
                // Add inactive robots to the ignore list
                if (robots) {
                    for (const auto& robot : robots->robots) {
                        if (robot.teammate && !robot.purpose.active) {
                            ignore_ids.push_back(robot.purpose.player_id);
                            log<DEBUG>("Ignoring teammate", robot.purpose.player_id, "because they are inactive.");
                        }
                    }
                }

                // Find who has the ball, if any
                // If there are no robots, use an empty vector
                Who ball_pos = utility::strategy::ball_possession(ball->rBWw,
                                                                  (robots ? *robots : Robots{}),
                                                                  field->Hfw,
                                                                  sensors.Hrw,
                                                                  cfg.ball_threshold,
                                                                  cfg.equidistant_threshold,
                                                                  global_config.player_id,
                                                                  ignore_ids);

                // If we have robots, determine if we are closest to the ball
                // Otherwise assume we are alone and closest by default
                // Only consider the goalie if the ball is in the defending third
                Eigen::Vector3d rBFf = field->Hfw * ball->rBWw;
                // Teammates only say whether they are going for the ball, so the goalie is known from the game
                // controller
                auto is_goalie = [&](const auto& robot) {
                    return robot.purpose.purpose == SoccerPosition::GOALIE
                           || std::any_of(game_state.team.players.begin(),
                                          game_state.team.players.end(),
                                          [&](const auto& player) {
                                              return player.goalie && player.id == robot.purpose.player_id;
                                          });
                };
                const bool our_set_play = set_play && game_state.our_kick_off;
                const bool goalie_restart =
                    our_set_play
                    && utility::strategy::goalie_takes_restart(game_state.mode.value == GameState::Mode::GOAL_KICK,
                                                               rBFf.x(),
                                                               fd.dimensions.field_length);
                // A goalie that is there to take it
                const bool goalie_takes_it =
                    goalie_restart && robots
                    && std::any_of(robots->robots.begin(), robots->robots.end(), [&](const auto& robot) {
                           return robot.teammate && robot.purpose.active && is_goalie(robot);
                       });
                if (robots
                    && (our_set_play || !utility::strategy::goalie_plays_ball(rBFf.x(), fd.dimensions.field_length))) {
                    for (const auto& robot : robots->robots) {
                        // (one that has the ball already keeps it a little further out)
                        if (robot.teammate && is_goalie(robot) && !robot.purpose.has_ball) {
                            log<DEBUG>("Not the goalie's ball, ignoring it for closest to ball");
                            ignore_ids.push_back(robot.purpose.player_id);
                        }
                    }
                }
                // How soon a robot can be at the ball, a rolling one followed along its path. With dribbling and
                // receiving the ball is ours once we are at it, from whichever side, so there is no walking round it to
                // line up a kick.
                namespace eval              = utility::strategy::evaluation;
                const Eigen::Vector2d ballF = (field->Hfw * ball->rBWw).head<2>();
                const Eigen::Vector2d vballF =
                    (field->Hfw.linear() * Eigen::Vector3d(ball->vBw.x(), ball->vBw.y(), 0.0)).head<2>();
                auto own_time = [&](const Eigen::Vector2d& rF) {
                    return eval::ownership_time(
                        rF,
                        ballF,
                        vballF.norm() > cfg.ball_rolling_min_speed ? vballF : Eigen::Vector2d::Zero(),
                        cfg.estimated_walk_speed,
                        cfg.ball_rolling_decel);
                };
                const Eigen::Vector2d rRFf = (field->Hfw * sensors.Hrw.inverse()).translation().head<2>();

                std::vector<std::pair<unsigned int, double>> times_to_ball{};
                std::vector<unsigned int> owners{};
                unsigned int fastest_to_ball = global_config.player_id;
                if (cfg.attack_by_ownership) {
                    // Whoever can have the ball soonest. The robot that has the ball now (attacking, by the team
                    // messages, or this one) keeps it unless another is clearly quicker.
                    times_to_ball.emplace_back(global_config.player_id, own_time(rRFf));
                    if (last_owner_self) {
                        owners.push_back(global_config.player_id);
                    }
                    if (robots) {
                        for (const auto& robot : robots->robots) {
                            const unsigned int id = robot.purpose.player_id;
                            if (!robot.teammate || id == global_config.player_id
                                || std::find(ignore_ids.begin(), ignore_ids.end(), id) != ignore_ids.end()) {
                                continue;
                            }
                            times_to_ball.emplace_back(id, own_time((field->Hfw * robot.rRWw).head<2>()));
                            if (robot.purpose.purpose == SoccerPosition::ATTACK) {
                                owners.push_back(id);
                            }
                        }
                    }
                    fastest_to_ball = roles::choose_attacker(times_to_ball,
                                                             owners,
                                                             cfg.ownership_switch_margin,
                                                             cfg.attack_equidistant_time_threshold);
                }
                else if (robots) {
                    // Whoever could get kick-ready (behind the ball, facing goal) soonest - covers the "teammate
                    // already going for the ball" case too, since their head start shows up as a shorter estimated
                    // time.
                    const Eigen::Vector2d goal_rFf(-fd.dimensions.field_length / 2.0, 0.0);
                    fastest_to_ball = utility::strategy::fastest_to_ball_on_team(ball->rBWw,
                                                                                 goal_rFf,
                                                                                 cfg.approach_distance_behind_ball,
                                                                                 *robots,
                                                                                 field->Hfw,
                                                                                 sensors.Hrw,
                                                                                 cfg.estimated_walk_speed,
                                                                                 cfg.estimated_turn_speed,
                                                                                 cfg.attack_equidistant_time_threshold,
                                                                                 global_config.player_id,
                                                                                 ignore_ids,
                                                                                 &times_to_ball);
                }
                bool is_fastest_to_ball = fastest_to_ball == global_config.player_id;

                // Playing the ball (it is at our feet, a pass is rolling in, or we are mid-kick): stay the attacker
                // until done, rather than handing over halfway through a kick
                const bool committed =
                    play_ball_state != nullptr && play_ball_state->committed
                    && std::chrono::duration<double>(NUClear::clock::now() - play_ball_state->timestamp).count()
                           < cfg.committed_timeout;
                // A teammate attacker with the ball at their feet keeps it: don't go and challenge them for it
                bool teammate_has_ball = false;
                if (robots && !committed) {
                    for (const auto& robot : robots->robots) {
                        if (robot.teammate && robot.purpose.player_id != global_config.player_id
                            && robot.purpose.purpose == SoccerPosition::ATTACK
                            && (robot.rRWw - ball->rBWw).head<2>().norm() < cfg.ball_threshold) {
                            teammate_has_ball = true;
                        }
                    }
                }
                // Only one robot plays the ball. A teammate that says (team message) it is dribbling or kicking it,
                // and is at least as near the ball, keeps it, even if this robot thinks it has the ball too
                const double my_ball_distance = (sensors.Hrw.inverse().translation() - ball->rBWw).head<2>().norm();
                bool teammate_dribbling       = false;
                if (robots) {
                    for (const auto& robot : robots->robots) {
                        const double theirs = (robot.rRWw - ball->rBWw).head<2>().norm();
                        if (robot.teammate && robot.purpose.player_id != global_config.player_id
                            && robot.purpose.has_ball
                            && (theirs < my_ball_distance
                                || (theirs == my_ball_distance && robot.purpose.player_id > global_config.player_id))) {
                            teammate_dribbling = true;
                        }
                    }
                }
                // A teammate told us a pass is coming: it is ours to play. The pass target is remembered for
                // pass_expect_time, as the passer stops announcing it once the ball has gone.
                if (robots) {
                    for (const auto& robot : robots->robots) {
                        if (robot.teammate && robot.purpose.pass_target == global_config.player_id
                            && utility::strategy::can_be_passer((robot.rRWw - ball->rBWw).head<2>().norm(),
                                                                my_ball_distance)) {
                            told_of_pass = NUClear::clock::now();
                        }
                    }
                }
                // Told a pass is coming: get ready for it now, in strategy::PlayBall's receive mode
                // A through ball can roll for longer than that before it is reached: it stays the receiver's while it
                // does
                const auto on_its_way = [&](const NUClear::clock::time_point& since, double least) {
                    return roles::pass_on_its_way(std::chrono::duration<double>(NUClear::clock::now() - since).count(),
                                                  ball->vBw.head<2>().norm(),
                                                  least,
                                                  std::max(cfg.pass_follow_time, least));
                };
                const bool pass_coming = on_its_way(told_of_pass, cfg.pass_expect_time);
                // ...and is not chased by the robot that played it, which supports the receiver instead
                if (play_ball_state != nullptr && play_ball_state->phase == PlayBallState::Phase::KICK
                    && play_ball_state->pass_target != 0
                    && NUClear::clock::now() - play_ball_state->timestamp < std::chrono::milliseconds(200)) {
                    passed = NUClear::clock::now();
                }
                const bool passed_on = !pass_coming && on_its_way(passed, 0.0);
                // (an announced receiver stays, waiting in the receive policy while the passer has the ball)
                if (cfg.attack_by_ownership) {
                    is_fastest_to_ball =
                        pass_coming
                        || (!teammate_dribbling
                            && (committed || (is_fastest_to_ball && !teammate_has_ball && !passed_on)));
                }
                last_owner_self = is_fastest_to_ball;
                if (log_level <= NUClear::LogLevel::DEBUG) {
                    std::string times{};
                    for (const auto& [id, time] : times_to_ball) {
                        times += fmt::format(" {}:{:.1f}s", id, time);
                    }
                    log<DEBUG>(
                        fmt::format("Times to ball{} (fastest {}, owners {}); pass coming {}, teammate "
                                    "dribbling {}, committed {}, teammate has ball {}",
                                    times,
                                    fastest_to_ball,
                                    owners.size(),
                                    pass_coming,
                                    teammate_dribbling,
                                    committed,
                                    teammate_has_ball));
                }

                // Report every candidate's estimated time to ball for debugging/visualisation in NUsight
                if (!times_to_ball.empty()) {
                    auto time_to_ball_msg = std::make_unique<TimeToBall>();
                    for (const auto& [id, time] : times_to_ball) {
                        time_to_ball_msg->estimates.emplace_back(id, static_cast<float>(time));
                    }
                    emit(std::move(time_to_ball_msg));
                }

                // Determine if we need to wait for the other team to kick off
                // If the ball moves, it is in play
                bool ball_moved = (field->Hfw * ball->rBWw).norm() > cfg.ball_off_center_threshold;
                // Whose kick-off it is is taken from ready and set: the game controller stops saying it is ours a
                // moment into playing, before the ball has moved
                const bool kick_off_pending =
                    !ball_moved && (game_state.secondary_time - NUClear::clock::now()).count() > 0;
                const bool kickoff_wait = kick_off_pending && !kick_off_ours;

                // Only wait if the opponent hasn't kicked off yet
                bool allowed_to_attack = !kickoff_wait;
                log<DEBUG>("Allowed to attack:", allowed_to_attack, "is fastest to ball:", is_fastest_to_ball);

                // Whether this robot is the closest to our own goal, leaving the goalie and those in `leave_out` out of
                // it. If there's no robots, assume we are alone and are the furthest back
                auto furthest_back = [&](std::vector<unsigned int> leave_out) {
                    if (!robots) {
                        return true;
                    }
                    for (const auto& robot : robots->robots) {
                        if (robot.teammate && is_goalie(robot)) {
                            leave_out.push_back(robot.purpose.player_id);
                        }
                    }
                    return utility::strategy::furthest_back(*robots,
                                                            field->Hfw,
                                                            sensors.Hrw,
                                                            cfg.equidistant_threshold,
                                                            global_config.player_id,
                                                            leave_out);
                };

                // If it's the opponent's set play, position defensively
                if (set_play && !game_state.our_kick_off) {
                    log<DEBUG>("Opponent set play, defending.");
                    if (furthest_back(ignore_ids)) {
                        in_formation = false;
                        emit(std::make_unique<Purpose>(global_config.player_id,
                                                       SoccerPosition::DEFEND,
                                                       true,
                                                       true,
                                                       game_state.team.team_colour));
                        emit<Task>(std::make_unique<Defend>());
                    }
                    else {
                        if (!in_formation) {
                            log<INFO>("Opponent set play, moving into formation.");
                            in_formation = true;
                        }
                        emit<Task>(std::make_unique<Formation>());
                        emit(std::make_unique<Purpose>(global_config.player_id,
                                                       SoccerPosition::FORMATION,
                                                       true,
                                                       true,
                                                       game_state.team.team_colour));
                    }
                    return;
                }

                // If it's our set play, whoever is fastest to the ball takes the kick (the goalie a goal kick) and
                // everyone else offers a pass
                if (set_play && game_state.our_kick_off) {
                    if (is_fastest_to_ball && (!goalie_takes_it || pass_coming)) {
                        log<DEBUG>("Our set play, taking the kick.");
                        in_formation = false;
                        emit(std::make_unique<Purpose>(global_config.player_id,
                                                       SoccerPosition::ATTACK,
                                                       true,
                                                       true,
                                                       game_state.team.team_colour));
                        emit<Task>(std::make_unique<Attack>(ball_pos), 3);
                    }
                    else {
                        // Somewhere it can be passed to: the formation's places can be further from the ball than a
                        // pass can be received from
                        log<DEBUG>("Our set play, offering a pass.");
                        in_formation = false;
                        emit<Task>(std::make_unique<Support>(false));
                        emit(std::make_unique<Purpose>(global_config.player_id,
                                                       SoccerPosition::SUPPORT,
                                                       true,
                                                       true,
                                                       game_state.team.team_colour));
                    }
                    return;
                }

                // Attack if we are fastest to the ball BUT we have to be in a situation where we are allowed
                // to attack, eg not in penalty set up phase.
                if (is_fastest_to_ball && allowed_to_attack) {
                    log<DEBUG>("Attack!");
                    in_formation = false;
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::ATTACK,
                                                   true,
                                                   true,
                                                   game_state.team.team_colour));
                    // Emit attack task with ball position information
                    emit<Task>(std::make_unique<Attack>(ball_pos), 3);
                    return;
                }

                // If we are in the best position to attack, but we can't because of the situation, eg penalty
                // positioning or opponent kickoff, then we should stick to a good spot and be ready to attack
                if (is_fastest_to_ball && !allowed_to_attack) {
                    log<DEBUG>("Ready attack!");
                    in_formation = false;
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::READY_ATTACK,
                                                   true,
                                                   true,
                                                   game_state.team.team_colour));
                    emit<Task>(std::make_unique<ReadyAttack>());
                    return;
                }

                // Until a kick-off is taken, everyone but the kicker holds the kick-off formation, which keeps them to
                // our own half
                if (kick_off_pending) {
                    if (!in_formation) {
                        log<INFO>("Holding the kick-off formation.");
                        in_formation = true;
                    }
                    emit<Task>(std::make_unique<Formation>(true, kick_off_ours));
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::FORMATION,
                                                   true,
                                                   true,
                                                   game_state.team.team_colour));
                    return;
                }

                // Whether the opponents will have the ball, by who can be at it first
                double our_time   = own_time(rRFf);
                double their_time = std::numeric_limits<double>::infinity();
                if (robots) {
                    for (const auto& robot : robots->robots) {
                        const double time = own_time((field->Hfw * robot.rRWw).head<2>());
                        if (!robot.teammate) {
                            their_time = std::min(their_time, time + cfg.opponent_reaction);
                        }
                        else if (robot.purpose.active) {
                            our_time = std::min(our_time, time);
                        }
                    }
                }
                opponents_have_ball =
                    !teammate_has_ball && !teammate_dribbling
                    && roles::opponents_first(our_time, their_time, cfg.opponents_first_margin, opponents_have_ball);

                // If we can't attack, eg another robot is attacking, we don't want to get in the way.
                // Leave the attacker out from here on, so it isn't considered for furthest back
                ignore_ids.push_back(fastest_to_ball);
                bool others_spare = false;
                if (robots) {
                    for (const auto& robot : robots->robots) {
                        const unsigned int id = robot.purpose.player_id;
                        if (!robot.teammate || id == global_config.player_id) {
                            continue;
                        }
                        if (robot.purpose.purpose == SoccerPosition::ATTACK || robot.purpose.has_ball) {
                            ignore_ids.push_back(id);
                        }
                        // Anyone else to share defending and supporting with
                        else if (robot.purpose.active && !is_goalie(robot)
                                 && std::find(ignore_ids.begin(), ignore_ids.end(), id) == ignore_ids.end()) {
                            others_spare = true;
                        }
                    }
                }

                // The robot closest to our goals stands back to defend. If it is the only one besides the attacker and
                // the goalie, it only defends when it has to and supports otherwise.
                lone_defending = roles::lone_player_defends(rBFf.x(),
                                                            fd.dimensions.field_length,
                                                            opponents_have_ball,
                                                            cfg.lone_defend_hysteresis,
                                                            lone_defending);
                const bool defend =
                    furthest_back(ignore_ids) && (others_spare || !cfg.support_in_open_play || lone_defending);

                if (defend) {
                    log<DEBUG>("Defend!");
                    in_formation = false;
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::DEFEND,
                                                   true,
                                                   true,
                                                   game_state.team.team_colour));
                    emit<Task>(std::make_unique<Defend>());
                    return;
                }

                // If we're not the attacker, nor are we the robot hanging back to protect in case the opponent takes
                // the ball up towards our goal, we should help out the attacker however makes sense in the situation
                if (cfg.support_in_open_play) {
                    log<DEBUG>("Support!");
                    in_formation = false;
                    emit<Task>(std::make_unique<Support>(opponents_have_ball));
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::SUPPORT,
                                                   true,
                                                   true,
                                                   game_state.team.team_colour));
                    return;
                }

                // Otherwise fall back to the formation
                if (!in_formation) {
                    log<INFO>("Moving into formation.");
                    in_formation = true;
                }
                emit<Task>(std::make_unique<Formation>());
                emit(std::make_unique<Purpose>(global_config.player_id,
                                               SoccerPosition::FORMATION,
                                               true,
                                               true,
                                               game_state.team.team_colour));
            });

        // READY state
        on<Provide<FieldPlayerMsg>,
           Optional<With<Robots>>,
           With<FieldDescription>,
           With<Field>,
           With<Sensors>,
           With<GameState>,
           With<GlobalConfig>,
           When<Phase, std::equal_to, Phase::READY>>()
            .then([this](const std::shared_ptr<const Robots>& robots,
                         const FieldDescription& field_desc,
                         const Field& field,
                         const Sensors& sensors,
                         const GameState& game_state,
                         const GlobalConfig& global_config) {
                // A penalty kick also uses the READY state, but the kick-off formation doesn't apply
                if (game_state.mode == GameState::Mode::PENALTYKICK) {
                    const auto& d              = field_desc.dimensions;
                    const bool ours            = game_state.our_kick_off;
                    const Eigen::Vector2d rRFf = (field.Hfw * sensors.Hrw.inverse().translation()).head<2>();
                    const Eigen::Vector2d mark((ours ? -1.0 : 1.0) * (d.field_length / 2.0 - d.penalty_mark_distance),
                                               0.0);
                    // The field player nearest the mark takes ours. The others wait each on their own side
                    bool kicker = ours;
                    int side    = rRFf.y() >= 0.0 ? 1 : -1;
                    if (robots) {
                        for (const auto& robot : robots->robots) {
                            if (!robot.teammate || robot.purpose.purpose == SoccerPosition::GOALIE) {
                                continue;
                            }
                            const Eigen::Vector2d rMFf = (field.Hfw * robot.rRWw).head<2>();
                            if ((rMFf - mark).norm() < (rRFf - mark).norm()) {
                                kicker = false;
                            }
                            if (!ours) {
                                side = rRFf.y() >= rMFf.y() ? 1 : -1;
                            }
                        }
                    }
                    const Eigen::Vector2d position = utility::strategy::penalty_position(ours,
                                                                                         kicker,
                                                                                         side,
                                                                                         d.field_length,
                                                                                         d.penalty_mark_distance,
                                                                                         d.penalty_area_length,
                                                                                         cfg.penalty_margin);
                    const double yaw               = std::atan2(mark.y() - position.y(), mark.x() - position.x());
                    emit<Task>(std::make_unique<WalkToFieldPosition>(
                        utility::math::euler::pos_rpy_to_transform(Eigen::Vector3d(position.x(), position.y(), 0.0),
                                                                   Eigen::Vector3d(0.0, 0.0, yaw)),
                        true));
                    emit(std::make_unique<Purpose>(global_config.player_id,
                                                   SoccerPosition::FORMATION,
                                                   true,
                                                   true,
                                                   game_state.team.team_colour));
                    return;
                }

                // Use formation if this player has a slot, otherwise fall back to dynamic ready position
                std::string mode_name = game_state.our_kick_off ? "kickoff_us" : "kickoff_them";
                auto mode_it          = cfg.formation_player_ids.find(mode_name);
                bool has_slot =
                    mode_it != cfg.formation_player_ids.end() && mode_it->second.count(global_config.player_id);

                if (has_slot) {
                    emit<Task>(std::make_unique<Formation>());
                }
                else {
                    // Collect up teammates; empty if no one is around
                    std::vector<Eigen::Vector3d> teammates{};
                    if (robots) {
                        // Collect all teammates in a vector, ignore the goalie
                        for (const auto& robot : robots->robots) {
                            if (robot.teammate && robot.purpose.purpose != SoccerPosition::GOALIE) {
                                teammates.push_back(field.Hfw * robot.rRWw);
                            }
                        }
                    }

                    // Calculate optimal ready position based on everyone's position
                    Eigen::Isometry3d Hfr = utility::strategy::ready_position(field.Hfw,
                                                                              sensors.Hrw,
                                                                              teammates,
                                                                              field_desc,
                                                                              game_state.our_kick_off,
                                                                              cfg.center_circle_offset);
                    emit<Task>(std::make_unique<WalkToFieldPosition>(Hfr, true));
                }

                // Send purpose. Both branches above put us in formation for kickoff (either the formation
                // slot or the dynamic ready position), so report FORMATION rather than UNKNOWN.
                emit(std::make_unique<Purpose>(global_config.player_id,
                                               SoccerPosition::FORMATION,
                                               true,
                                               true,
                                               game_state.team.team_colour));
            });

        // When not in playing or ready state, send off the team colour and unknown state
        on<Provide<FieldPlayerMsg>, With<GameState>, With<GlobalConfig>>().then(
            [this](const GameState& game_state, const GlobalConfig& global_config) {
                emit(std::make_unique<Purpose>(global_config.player_id,
                                               SoccerPosition::UNKNOWN,
                                               true,
                                               true,
                                               game_state.team.team_colour));
            });
    }
}  // namespace module::purpose
