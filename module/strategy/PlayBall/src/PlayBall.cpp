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

#include <algorithm>
#include <fmt/format.h>
#include <limits>

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/behaviour/state/Stability.hpp"
#include "message/input/GameState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/planning/DribblePath.hpp"
#include "message/skill/BallSkills.hpp"
#include "message/strategy/PlayBall.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/support/GlobalConfig.hpp"

#include "utility/math/euler.hpp"
#include "utility/strategy/soccer_strategy.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::strategy {

    using extension::Configuration;

    using PlayBallTask = message::strategy::PlayBall;
    using message::behaviour::state::Stability;
    using message::input::GameState;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robots;
    using message::planning::DribbleTo;
    using message::skill::Dribble;
    using message::skill::FirstPass;
    using message::skill::GroundKick;
    using message::skill::Receive;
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
            const auto& a                = config["approach"];
            c.approach_offset            = a["offset"].as<double>();
            c.approach_goal_weight       = a["goal_weight"].as<double>();
            c.approach_opponent_weight   = a["opponent_weight"].as<double>();
            c.approach_opponent_distance = a["opponent_distance"].as<double>();
            c.approach_line_weight       = a["line_weight"].as<double>();
            c.approach_line_distance     = a["line_distance"].as<double>();
            c.cut_off_lead               = a["cut_off_lead"].as<double>();
            c.hold_off_distance          = a["hold_off_distance"].as<double>();
            c.hold_off_time              = a["hold_off_time"].as<double>();
            c.hold_off_range             = a["hold_off_range"].as<double>();
            c.hold_off_lead              = a["hold_off_lead"].as<double>();
            c.hold_off_pickup            = a["hold_off_pickup"].as<bool>() ? 1.0 : 0.0;
            c.give_up_lead               = a["give_up_lead"].as<double>();
            c.hold_off_own_goal          = a["hold_off_own_goal"].as<double>();
            c.hold_off_ahead             = a["hold_off_ahead"].as<double>();
            c.hold_off_slack             = a["hold_off_slack"].as<double>();
            c.hold_off_stay              = a["hold_off_stay"].as<double>();
            c.pickup_distance            = a["pickup_distance"].as<double>();
            c.pickup_cone                = a["pickup_cone"].as<double>();
            c.pickup_max_ball_speed      = a["pickup_max_ball_speed"].as<double>();

            const auto& i           = config["incoming"];
            c.incoming_min_speed    = i["min_speed"].as<double>();
            c.incoming_radius       = i["radius"].as<double>();
            c.incoming_cone         = i["cone"].as<double>();
            c.incoming_horizon      = i["horizon"].as<double>();
            c.incoming_max_distance = i["max_distance"].as<double>();
            c.intercept_reach       = i["intercept_reach"].as<double>();
            c.intercept_speed       = i["intercept_speed"].as<double>();

            const auto& r        = config["receive"];
            c.zone               = Eigen::Vector2d(r["zone"].as<Expression>());
            c.zone_radius        = r["zone_radius"].as<double>();
            c.trap_speed         = r["trap_speed"].as<double>();
            c.settle_time        = r["settle_time"].as<double>();
            c.takeover_distance  = r["takeover_distance"].as<double>();
            c.takeover_speed     = r["takeover_speed"].as<double>();
            c.takeover_time      = r["takeover_time"].as<double>();
            c.miss_distance      = r["miss_distance"].as<double>();
            c.miss_closing_speed = r["miss_closing_speed"].as<double>();
            c.miss_grace         = r["miss_grace"].as<double>();
            c.receive_timeout    = r["timeout"].as<double>();
            c.takeover_angle     = r["takeover_angle"].as<double>();

            const auto& d               = config["dribble"];
            c.dribble_speed             = d["speed"].as<double>();
            c.dribble_fast_speed        = d["fast_speed"].as<double>();
            c.fast_clearance            = d["fast_clearance"].as<double>();
            c.lost_distance             = d["lost_distance"].as<double>();
            c.dribble_horizon           = d["horizon"].as<double>();
            c.dribble_fan               = d["fan"].as<double>();
            c.dribble_fan_step          = d["fan_step"].as<double>();
            c.field_margin              = d["field_margin"].as<double>();
            c.dribble_stickiness        = d["stickiness"].as<double>();
            c.dribble_turn_time         = d["turn_time"].as<double>();
            c.dribble_pass_weight       = d["pass_weight"].as<double>();
            c.dribble_contact_cost      = d["contact_cost"].as<double>();
            c.dribble_contact_distance  = d["contact_distance"].as<double>();
            c.release_distance          = d["release_distance"].as<double>();
            c.release_angle             = d["release_angle"].as<double>();
            c.release_margin            = d["release_margin"].as<double>();
            cfg.dribble_planner         = d["planner"].as<bool>();
            cfg.dribble_target_distance = d["planner_target_distance"].as<double>();

            const auto& k          = config["kick"];
            c.kick_reach           = k["reach"].as<double>();
            c.kick_good_near       = k["good_near"].as<double>();
            c.kick_good_far        = k["good_far"].as<double>();
            c.kick_good_side       = k["good_side"].as<double>();
            c.kick_good_ball_speed = k["good_ball_speed"].as<double>();
            c.kick_good_wait       = k["good_wait"].as<double>();
            c.kick_cone            = k["cone"].as<double>();
            c.kick_max_angle       = k["max_angle"].as<double>();
            c.power_speed          = k["power_speed"].as<double>();
            c.power_angle          = k["power_angle"].as<double>();
            c.off_heading_error    = k["off_heading_error"].as<double>();
            c.kick_max_ball_speed  = k["max_ball_speed"].as<double>();
            c.kick_stand_cone      = k["stand_cone"].as<double>();
            c.kick_stand_time      = k["stand_time"].as<double>();
            c.kick_lockout         = k["lockout"].as<double>();
            c.kick_gone_distance   = k["gone_distance"].as<double>();
            c.kick_timeout         = k["timeout"].as<double>();

            const auto& st             = config["strike"];
            c.strike_near              = st["near"].as<double>();
            c.strike_far               = st["far"].as<double>();
            c.strike_cone              = st["cone"].as<double>();
            c.strike_max_ball_speed    = st["max_ball_speed"].as<double>();
            c.strike_max_angle         = st["max_angle"].as<double>();
            c.strike_pressure          = st["pressure"].as<double>();
            c.strike_race              = st["race"].as<double>();
            c.strike_shot_min          = st["shot_min"].as<double>();
            c.space_min_probability    = st["space_min_probability"].as<double>();
            c.strike_timeout           = st["timeout"].as<double>();
            c.strike_finish            = st["finish"].as<double>();
            c.strike_announce_distance = st["announce_distance"].as<double>();

            const auto& th            = config["through"];
            c.through                 = th["enabled"].as<bool>();
            c.through_min_probability = th["min_probability"].as<double>();
            c.through_gain            = th["gain"].as<double>();
            c.through_space           = th["space"].as<double>();
            c.model.run_speed         = th["run_speed"].as<double>();
            c.model.run_reaction      = th["run_reaction"].as<double>();
            c.model.through_speed_min = th["speed_min"].as<double>();
            c.model.through_speed_max = th["speed_max"].as<double>();
            c.model.through_fan       = th["fan"].as<double>();
            c.model.through_margin    = th["field_margin"].as<double>();
            c.chase_speed             = th["chase_speed"].as<double>();
            c.model.lane_clearance    = th["lane_clearance"].as<double>();
            c.model.lane_spread       = th["lane_spread"].as<double>();

            const auto& dc         = config["decide"];
            c.shot_take            = dc["shot_take"].as<double>();
            c.shot_min             = dc["shot_min"].as<double>();
            c.shoot_distance       = dc["shoot_distance"].as<double>();
            c.pass_discount        = dc["pass_discount"].as<double>();
            c.dribble_discount     = dc["dribble_discount"].as<double>();
            c.loss_weight          = dc["loss_weight"].as<double>();
            c.pass_min_probability = dc["pass_min_probability"].as<double>();
            c.pass_possession      = dc["pass_possession"].as<double>();
            c.pass_gain            = dc["pass_gain"].as<double>();
            c.pass_early_bonus     = dc["pass_early_bonus"].as<double>();
            c.pass_early_distance  = dc["pass_early_distance"].as<double>();
            c.pass_free_bonus      = dc["pass_free_bonus"].as<double>();
            c.pass_free_distance   = dc["pass_free_distance"].as<double>();
            c.min_possession       = dc["min_possession"].as<double>();
            c.pressure_distance    = dc["pressure_distance"].as<double>();
            c.pressed_possession   = dc["pressed_possession"].as<double>();
            c.pass_min_distance    = dc["pass_min_distance"].as<double>();
            c.pass_max_distance    = dc["pass_max_distance"].as<double>();
            c.own_goal_spread      = dc["own_goal_spread"].as<double>();
            c.clear_distance       = dc["clear_distance"].as<double>();
            c.clear_pressure       = dc["clear_pressure"].as<double>();
            c.clear_speed          = dc["clear_speed"].as<double>();

            const auto& rs              = config["restart"];
            cfg.restart_ball_radius     = rs["ball_radius"].as<double>();
            cfg.restart_kicked_speed    = rs["kicked_speed"].as<double>();
            cfg.restart_place_time      = rs["place_time"].as<double>();
            c.restart_switch_margin     = rs["switch_margin"].as<double>();
            c.restart_announce_distance = rs["announce_distance"].as<double>();
            c.restart_max_angle         = rs["max_angle"].as<double>();
            c.restart_clearance         = rs["clearance"].as<double>();
            cfg.restart_touch_moved     = rs["touch_moved"].as<double>();
            cfg.restart_dribble_radius  = rs["dribble_radius"].as<double>();
            c.restart_min_distance      = rs["min_distance"].as<double>();
            c.restart_max_wait          = rs["max_wait"].as<double>();
            c.penalty_patience          = rs["penalty_patience"].as<double>();
            c.other_touch_distance      = rs["other_touch_distance"].as<double>();
            c.no_touch_timeout          = rs["no_touch_timeout"].as<double>();

            const auto& aim           = config["aim"];
            c.aim_speed               = aim["speed"].as<double>();
            c.aim_tolerance           = aim["tolerance"].as<double>();
            c.aim_timeout             = aim["timeout"].as<double>();
            c.aim_settle              = aim["settle"].as<double>();
            c.aim_abandon_probability = aim["abandon_probability"].as<double>();
            c.ready_timeout           = aim["ready_timeout"].as<double>();
            c.pass_ready_timeout      = aim["pass_ready_timeout"].as<double>();
            c.shot_aim_tolerance      = aim["shot_tolerance"].as<double>();
            c.shot_aim_settle         = aim["shot_settle"].as<double>();
            c.aim_give_up             = aim["give_up"].as<double>();
            c.shot_aim_timeout        = aim["shot_timeout"].as<double>();
            c.pressed_tolerance       = aim["pressed_tolerance"].as<double>();

            const auto& rc   = config["receive_pass"];
            c.face_tolerance = rc["face_tolerance"].as<double>();
            c.face_timeout   = rc["face_timeout"].as<double>();
            c.reface_angle   = rc["reface_angle"].as<double>();
            c.expect_grace   = rc["expect_grace"].as<double>();

            const auto& ft               = config["first_time"];
            c.first_time                 = ft["enabled"].as<bool>();
            c.first_time_lead            = ft["lead"].as<double>();
            c.first_time_gain            = ft["gain"].as<double>();
            c.first_time_min_probability = ft["min_probability"].as<double>();
            c.first_time_speed_min       = ft["speed"][0].as<double>();
            c.first_time_speed_max       = ft["speed"][1].as<double>();
            c.first_time_max_angle       = ft["max_angle"].as<double>();
            c.first_time_success         = ft["success"].as<double>();
            c.first_time_direction_sd    = ft["direction_sd"].as<double>();
            c.trap_success               = ft["trap_success"].as<double>();
            c.trapped_time               = ft["trapped_time"].as<double>();
            c.first_time_lockout         = ft["lockout"].as<double>();

            const auto& mo                 = config["model"];
            c.model.rolling_decel          = mo["rolling_decel"].as<double>();
            c.model.kick_roll              = mo["kick_roll"].as<double>();
            c.model.kick_speed_min         = mo["kick_speed_min"].as<double>();
            c.model.kick_speed_max         = mo["kick_speed_max"].as<double>();
            c.model.pass_arrival_speed     = mo["pass_arrival_speed"].as<double>();
            c.model.shot_speed             = mo["shot_speed"].as<double>();
            c.model.kick_direction_sd      = mo["kick_direction_sd"].as<double>();
            c.model.receive_reach          = mo["receive_reach"].as<double>();
            c.model.receiver_speed         = mo["receiver_speed"].as<double>();
            c.model.receiver_reaction      = mo["receiver_reaction"].as<double>();
            c.model.opponent_speed         = mo["opponent_speed"].as<double>();
            c.model.opponent_reaction      = mo["opponent_reaction"].as<double>();
            c.model.opponent_reach         = mo["opponent_reach"].as<double>();
            c.model.dribble_clearance      = mo["dribble_clearance"].as<double>();
            c.model.dribble_opponent_speed = mo["dribble_opponent_speed"].as<double>();
            c.model.margin_scale           = mo["margin_scale"].as<double>();
            c.model.keeper_zone            = mo["keeper_zone"].as<double>();
            c.model.keeper_reach           = mo["keeper_reach"].as<double>();
            c.model.keeper_reaction        = mo["keeper_reaction"].as<double>();
            c.model.free_shot_distance     = mo["free_shot_distance"].as<double>();
            c.model.shot_distance_scale    = mo["shot_distance_scale"].as<double>();
            c.model.progress_weight        = mo["progress_weight"].as<double>();

            logic.configure(c);
        });

        on<Trigger<GameState>>().then([this](const GameState& game_state) {
            if (game_state.phase != GameState::Phase::PLAYING) {
                play_stopped = true;
            }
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
           Optional<With<GameState>>,
           Single>()
            .then([this](const Sensors& sensors,
                         const Field& field,
                         const FieldDescription& fd,
                         const GlobalConfig& global_config,
                         const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Robots>& robots,
                         const std::shared_ptr<const Stability>& stability,
                         const std::shared_ptr<const GameState>& game_state) {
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
                w.field_length              = fd.dimensions.field_length;
                w.field_width               = fd.dimensions.field_width;
                w.goal_width                = fd.dimensions.goal_width;
                if (ball != nullptr) {
                    const double age = std::chrono::duration<double>(now - ball->time_of_measurement).count();
                    w.ball_valid     = age < cfg.ball_timeout;
                    w.ball           = (field.Hfw * ball->rBWw).head<2>();
                    w.ball_vel       = (field.Hfw.linear() * ball->vBw).head<2>();
                    // Our restart: from when it is called (a kick-off with the ball on the centre spot, or a set play)
                    // until the ball leaves the spot it was on, or play stops (the game controller does not keep
                    // saying it is ours)
                    using Mode             = GameState::Mode;
                    const bool playing     = game_state != nullptr && game_state->phase == GameState::Phase::PLAYING;
                    const Mode::Value mode = game_state != nullptr ? game_state->mode.value : Mode::UNKNOWN_MODE;
                    const bool set_play    = mode == Mode::DIRECT_FREEKICK || mode == Mode::INDIRECT_FREEKICK
                                          || mode == Mode::CORNER_KICK || mode == Mode::GOAL_KICK
                                          || mode == Mode::THROW_IN || mode == Mode::PENALTYKICK;
                    using Restart = play_ball::World::Restart;
                    // A set play is taken once: the mode can outlast the kick. Once play has stopped it is another one,
                    // such as a penalty taken again
                    if (play_stopped.exchange(false) || !playing) {
                        restart    = Restart::NONE;
                        taken_mode = Mode::UNKNOWN_MODE;
                    }
                    if (mode == Mode::NORMAL) {
                        taken_mode = Mode::UNKNOWN_MODE;
                    }
                    // Another set play called before the last restart was taken: that one instead
                    if (restart != Restart::NONE && set_play && mode != restart_mode) {
                        restart = Restart::NONE;
                    }
                    if (playing && game_state->our_kick_off && restart == Restart::NONE && mode != taken_mode) {
                        restart_mode = mode;
                        if (mode == Mode::NORMAL && w.ball.norm() < cfg.restart_ball_radius) {
                            restart = Restart::KICK_OFF;
                        }
                        else if (set_play) {
                            restart = mode == Mode::PENALTYKICK                                   ? Restart::PENALTY
                                      : mode == Mode::INDIRECT_FREEKICK || mode == Mode::THROW_IN ? Restart::INDIRECT
                                                                                                  : Restart::DIRECT;
                        }
                        restart_spot = w.ball;
                        restart_age  = 0.0;
                    }
                    // A direct restart is over once the ball leaves its spot. A kick-off or indirect one is not
                    // over until it is kicked, another robot touches it, or it is dribbled well away: no goal can
                    // come from it until another player has played the ball, and the taker aims its pass with it
                    bool restart_over = !playing;
                    // The ball is placed after the restart is called, so its spot is only known once that has settled
                    restart_age = restart == Restart::NONE ? 0.0 : restart_age + dt;
                    if (set_play && restart_age < cfg.restart_place_time) {
                        restart_spot = w.ball;
                    }
                    const double moved = (w.ball - restart_spot).norm();
                    if (restart == Restart::DIRECT || restart == Restart::PENALTY) {
                        restart_over = restart_over || moved > cfg.restart_ball_radius;
                    }
                    else if (restart != Restart::NONE) {
                        bool touched = false;
                        if (robots != nullptr) {
                            for (const auto& robot : robots->robots) {
                                touched = touched
                                          || ((field.Hfw * robot.rRWw).head<2>() - w.ball).norm()
                                                 < logic.config().other_touch_distance;
                            }
                        }
                        // (a touch moves the ball: a robot track near a ball still on its spot is not one, as tracks
                        // can be wrong, and phantom ones would end the restart before it is taken)
                        touched = touched && moved > cfg.restart_touch_moved;
                        // (nor is a ball that seems fast without having left its spot: that is the estimate catching up
                        // with the referee placing it)
                        const bool kicked =
                            moved > cfg.restart_touch_moved && w.ball_vel.norm() > cfg.restart_kicked_speed;
                        restart_over = restart_over || touched || kicked || moved > cfg.restart_dribble_radius;
                    }
                    if (restart != Restart::NONE && restart_over) {
                        restart    = Restart::NONE;
                        taken_mode = set_play ? mode : Mode::UNKNOWN_MODE;
                    }
                    w.restart = restart;
                }
                if (robots != nullptr) {
                    for (const auto& robot : robots->robots) {
                        const Eigen::Vector2d position = (field.Hfw * robot.rRWw).head<2>();
                        if (!robot.teammate) {
                            w.opponents.push_back(position);
                        }
                        else if (robot.purpose.player_id != global_config.player_id && robot.purpose.active) {
                            // (team messages don't say who keeps goal, the game controller does)
                            const bool is_goalie =
                                game_state != nullptr
                                && std::any_of(game_state->team.players.begin(),
                                               game_state->team.players.end(),
                                               [&](const auto& player) {
                                                   return player.goalie && player.id == robot.purpose.player_id;
                                               });
                            w.teammates.push_back({robot.purpose.player_id,
                                                   position,
                                                   robot.purpose.pass_target,
                                                   robot.purpose.ready_for,
                                                   robot.purpose.has_ball,
                                                   {},
                                                   is_goalie});
                            if (robot.purpose.pass_target == global_config.player_id
                                && utility::strategy::can_be_passer((position - w.ball).norm(), w.ball_distance())) {
                                w.expect_from = robot.purpose.player_id;
                                if (robot.purpose.through_ball) {
                                    w.expect_spot = robot.purpose.pass_spot;
                                }
                            }
                        }
                    }
                }
                w.self_id = global_config.player_id;
                if (w.expect_from != 0) {
                    w.restart = play_ball::World::Restart::NONE;  // receiving, not taking the restart
                }

                const play_ball::Decision decision = logic.tick(w, dt);

                const bool ours = game_state != nullptr && game_state->our_kick_off;
                if (decision.waiting != last_waiting) {
                    log<INFO>(decision.waiting ? "Keeping off the ball (a teammate has it, or our restart kick)"
                                               : "Free to play the ball again");
                    last_waiting = decision.waiting;
                }
                if (decision.standing_off != last_standing_off) {
                    double from_ball = std::numeric_limits<double>::infinity();
                    double from_us   = std::numeric_limits<double>::infinity();
                    for (const auto& opponent : w.opponents) {
                        from_ball = std::min(from_ball, (opponent - w.ball).norm());
                        from_us   = std::min(from_us, (opponent - w.robot).norm());
                    }
                    log<INFO>(fmt::format(
                        "{} standing off ({}: nearest opponent {:.2f} m from the ball and {:.2f} m from "
                        "us, we are {:.2f} m from the ball, which goes at {:.2f} m/s, {:.1f} m from our goal)",
                        decision.standing_off ? "Started" : "Stopped",
                        play_ball::name(decision.phase),
                        from_ball,
                        from_us,
                        w.ball_distance(),
                        w.ball_vel.norm(),
                        (w.ball + w.goal()).norm()));
                    last_standing_off = decision.standing_off;
                }
                if (w.restart != last_restart) {
                    const char* names[] = {"none", "kick-off", "indirect", "direct", "penalty"};
                    log<INFO>(
                        fmt::format("Restart {} (our_kick_off {}, phase {}, mode {}, ball {:.2f} m from centre, "
                                    "{} teammates, {} opponents)",
                                    names[static_cast<int>(w.restart)],
                                    ours,
                                    game_state ? static_cast<std::string>(game_state->phase) : std::string("none"),
                                    game_state ? static_cast<std::string>(game_state->mode) : std::string("none"),
                                    w.ball.norm(),
                                    w.teammates.size(),
                                    w.opponents.size()));
                    last_restart = w.restart;
                }

                const unsigned int aiming_at = decision.aiming ? decision.pass_target : 0;
                if (aiming_at != last_aiming_at) {
                    if (aiming_at != 0) {
                        log<INFO>(
                            fmt::format("Aiming a pass at {} (p {:.2f})", aiming_at, decision.choice.pass_probability));
                    }
                    last_aiming_at = aiming_at;
                }

                if (w.expect_from != last_expect_from) {
                    if (w.expect_from != 0) {
                        log<INFO>(w.expect_spot
                                      ? fmt::format("Told of a through ball from {}, running on to ({:.1f}, {:.1f})",
                                                    w.expect_from,
                                                    w.expect_spot->x(),
                                                    w.expect_spot->y())
                                      : fmt::format("Told a pass is coming from {}", w.expect_from));
                    }
                    last_expect_from = w.expect_from;
                }

                if (decision.ready_for != last_ready_for) {
                    if (decision.ready_for != 0) {
                        log<INFO>("Ready in the receive policy for a pass from", decision.ready_for);
                    }
                    last_ready_for = decision.ready_for;
                }

                if (decision.intercepting != last_intercepting) {
                    log<INFO>(decision.intercepting ? "Walking to meet a pass" : "Stopped walking to meet a pass");
                    last_intercepting = decision.intercepting;
                }

                if (decision.first_time && !last_first_time) {
                    log<INFO>(
                        decision.shot ? std::string("First-time shot")
                                      : fmt::format("First-time pass to {}", decision.pass_target),
                        fmt::format("at {:.1f} m/s (value {:.2f}, p {:.2f}, ball {:.1f} m away at {:.1f} m/s)",
                                    decision.command_field.norm(),
                                    decision.shot ? decision.choice.shoot_value : decision.choice.pass_value,
                                    decision.shot ? decision.choice.shoot_value : decision.choice.pass_probability,
                                    w.ball_distance(),
                                    w.ball_vel.norm()));
                }
                last_first_time = decision.first_time;

                kick_ball_speed = std::max(kick_ball_speed, w.ball_vel.norm());
                if (decision.phase != last_phase) {
                    std::string why{};
                    const auto& c = decision.choice;
                    if (decision.phase == play_ball::Phase::KICK) {
                        double pass_distance = 0.0;
                        for (const auto& mate : w.teammates) {
                            if (mate.id == decision.pass_target) {
                                pass_distance = (mate.position - w.ball).norm();
                            }
                        }
                        why = c.kind == play_ball::Choice::Kind::CLEAR
                                  ? fmt::format(" (clearing at {:.1f} m/s", decision.command_field.norm())
                              : c.kind == play_ball::Choice::Kind::SPACE
                                  ? fmt::format(" (into space at {:.1f} m/s, p {:.2f}",
                                                decision.command_field.norm(),
                                                c.pass_probability)
                              : decision.shot ? fmt::format(" (shot at {:.1f} m/s, {:.1f} m from goal",
                                                            decision.command_field.norm(),
                                                            (w.goal() - w.ball).norm())
                                              : fmt::format(" ({} to {} at {:.1f} m/s over {:.1f} m, p {:.2f}",
                                                            decision.pass_spot ? "through ball" : "pass",
                                                            decision.pass_target,
                                                            decision.command_field.norm(),
                                                            pass_distance,
                                                            c.pass_probability);
                        why += fmt::format("; values shoot {:.2f} pass {:.2f} dribble {:.2f}, {} opponents",
                                           c.shoot_value,
                                           c.pass_value,
                                           c.dribble_value,
                                           w.opponents.size());
                        // The state it was struck from, to find what makes a clean strike
                        const auto to_robot = [&](const Eigen::Vector2d& v) {
                            return Eigen::Vector2d(Eigen::Rotation2Dd(-w.yaw) * v);
                        };
                        const Eigen::Vector2d ball_vel = to_robot(w.ball_vel);
                        const Eigen::Vector2d aim      = to_robot(decision.command_field);
                        double nearest                 = 99.0;
                        for (const auto& o : w.opponents) {
                            nearest = std::min(nearest, (o - w.ball).norm());
                        }
                        why += fmt::format(
                            "; ball at ({:.2f}, {:.2f}) going ({:.2f}, {:.2f}), aim {:.0f} deg, opponent {:.1f} m)",
                            w.ball_local().x(),
                            w.ball_local().y(),
                            ball_vel.x(),
                            ball_vel.y(),
                            std::atan2(aim.y(), aim.x()) * 180.0 / M_PI,
                            nearest);
                        why += decision.striking ? " struck from the walk" : "";
                        kick_ball_speed = 0.0;
                    }
                    else if (last_phase == play_ball::Phase::KICK) {
                        why = fmt::format(" (the ball went at up to {:.1f} m/s)", kick_ball_speed);
                    }
                    else if (decision.phase == play_ball::Phase::RECEIVE && decision.incoming) {
                        why = " (pass rolling in)";
                    }
                    log<INFO>(play_ball::name(last_phase), "->", play_ball::name(decision.phase) + why);
                    last_phase = decision.phase;
                }

                // A dribble on the move goes through the dribble planner, which turns the ball no tighter than the
                // policy holds it. Holding the ball and aiming a pass turn it on the spot, so are commanded directly.
                const bool planned_dribble = cfg.dribble_planner && decision.phase == play_ball::Phase::DRIBBLE
                                             && !decision.aiming && decision.command_field.norm() > 0.0;
                // One Task for the phase. The Director removes the last phase's, as it is not emitted again.
                switch (decision.phase) {
                    case play_ball::Phase::APPROACH: {
                        const Eigen::Vector3d rDFf(decision.walk_position.x(), decision.walk_position.y(), 0.0);
                        emit<Task>(std::make_unique<WalkToFieldPosition>(
                            pos_rpy_to_transform(rDFf, Eigen::Vector3d(0.0, 0.0, decision.walk_heading)),
                            false));
                        break;
                    }
                    case play_ball::Phase::RECEIVE:
                        if (decision.first_time) {
                            emit<Task>(std::make_unique<FirstPass>(decision.command_local));
                        }
                        else {
                            emit<Task>(std::make_unique<Receive>());
                        }
                        break;
                    case play_ball::Phase::DRIBBLE:
                        if (planned_dribble) {
                            auto task   = std::make_unique<DribbleTo>();
                            task->rTFf  = w.ball + cfg.dribble_target_distance * decision.command_field.normalized();
                            task->speed = decision.command_field.norm();
                            emit<Task>(std::move(task));
                        }
                        else {
                            emit<Task>(std::make_unique<Dribble>(decision.command_local));
                        }
                        break;
                    default: emit<Task>(std::make_unique<GroundKick>(decision.command_local)); break;
                }

                auto state         = std::make_unique<PlayBallState>();
                state->timestamp   = now;
                state->phase       = PlayBallState::Phase(static_cast<int>(decision.phase));
                state->committed   = decision.committed;
                state->incoming    = decision.incoming;
                state->shot        = decision.shot;
                state->pass_target = decision.pass_target;
                state->command     = decision.command_field;
                state->ready_for   = decision.ready_for;
                state->has_ball    = decision.has_ball;
                if (decision.pass_spot) {
                    state->through_ball = true;
                    state->pass_spot    = *decision.pass_spot;
                }
                emit(state);
            });
    }

}  // namespace module::strategy
