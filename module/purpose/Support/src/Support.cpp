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
#include "Support.hpp"

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/input/GameState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/purpose/Player.hpp"
#include "message/purpose/SupportPosition.hpp"
#include "message/strategy/LookAtFeature.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/support/GlobalConfig.hpp"

#include "utility/math/euler.hpp"

namespace module::purpose {

    using extension::Configuration;

    using SupportMsg = message::purpose::Support;

    using message::input::GameState;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robots;
    using message::purpose::SoccerPosition;
    using message::purpose::SupportPosition;
    using message::strategy::LookAtBall;
    using message::strategy::WalkToFieldPosition;
    using message::support::FieldDescription;
    using message::support::GlobalConfig;

    using utility::math::euler::pos_rpy_to_transform;

    Support::Support(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration>("Support.yaml").then([this](const Configuration& config) {
            // Use configuration here from file Support.yaml
            this->log_level       = config["log_level"].as<NUClear::LogLevel>();
            cfg.stop_threshold    = config["stop_threshold"].as<double>();
            cfg.stopped_threshold = config["stopped_threshold"].as<double>();

            const auto& po                           = config["pass_options"];
            cfg.pass_options                         = po["enabled"].as<bool>();
            cfg.pass_options_cfg.ahead               = po["ahead"].as<double>();
            cfg.pass_options_cfg.wide                = po["wide"].as<double>();
            cfg.pass_options_cfg.behind              = po["behind"].as<double>();
            cfg.pass_options_cfg.safety_from_x       = po["safety_from_x"].as<double>();
            cfg.pass_options_cfg.field_margin        = po["field_margin"].as<double>();
            cfg.pass_options_cfg.goal_area_margin    = po["goal_area_margin"].as<double>();
            cfg.pass_options_cfg.min_ball_distance   = po["min_ball_distance"].as<double>();
            cfg.pass_options_cfg.search_radius       = po["search_radius"].as<double>();
            cfg.kick_off_ball_free_time              = config["kick_off"]["ball_free_time"].as<double>();
            cfg.kick_off_ball_moved                  = config["kick_off"]["ball_moved"].as<double>();
            cfg.kick_off_half_margin                 = config["kick_off"]["half_margin"].as<double>();
            cfg.pass_options_cfg.search_step         = po["search_step"].as<double>();
            cfg.pass_options_cfg.space_weight        = po["space_weight"].as<double>();
            cfg.pass_options_cfg.space_range         = po["space_range"].as<double>();
            cfg.pass_options_cfg.crowd_weight        = po["crowd_weight"].as<double>();
            cfg.pass_options_cfg.crowd_range         = po["crowd_range"].as<double>();
            cfg.pass_options_cfg.anchor_weight       = po["anchor_weight"].as<double>();
            cfg.pass_options_cfg.cover_margin        = po["cover_margin"].as<double>();
            cfg.pass_options_cfg.cover_fraction      = po["cover_fraction"].as<double>();
            cfg.pass_options_cfg.cover_fraction_deep = po["cover_fraction_deep"].as<double>();
            cfg.pass_options_cfg.cover_offset        = po["cover_offset"].as<double>();
        });

        on<Configuration, With<FieldDescription>>("Formation.yaml")
            .then([this](const Configuration& config, const FieldDescription& fd) {
                // Resolves a YAML coord node: scalar, { field, scale }, or { position[, offset] }
                auto resolve = [&fd](const YAML::Node& n) -> double {
                    if (n.IsScalar())
                        return n.as<double>();
                    if (n["field"]) {
                        std::string dim = n["field"].as<std::string>();
                        return (dim == "length" ? fd.dimensions.field_length : fd.dimensions.field_width)
                               * n["scale"].as<double>();
                    }
                    std::string pos = n["position"].as<std::string>();
                    double off      = n["offset"] ? n["offset"].as<double>() : 0.0;
                    if (pos == "field_min_x")
                        return -fd.dimensions.field_length / 2.0 + off;
                    if (pos == "field_max_x")
                        return fd.dimensions.field_length / 2.0 + off;
                    if (pos == "field_min_y")
                        return -fd.dimensions.field_width / 2.0 + off;
                    if (pos == "field_max_y")
                        return fd.dimensions.field_width / 2.0 + off;
                    if (pos == "left_goal_area_max_x")
                        return -fd.dimensions.field_length / 2.0 + fd.dimensions.goal_area_length + off;
                    if (pos == "goal_area_min_y")
                        return -fd.dimensions.goal_area_width / 2.0 + off;
                    if (pos == "goal_area_max_y")
                        return fd.dimensions.goal_area_width / 2.0 + off;
                    return off;
                };

                // Read top-level defaults (used when mode or robot doesn't specify their own)
                Eigen::Vector2d default_attraction{config["defaults"]["attraction"]["x"].as<double>(),
                                                   config["defaults"]["attraction"]["y"].as<double>()};
                double default_min_x = resolve(config["defaults"]["minX"]);
                double default_max_x = resolve(config["defaults"]["maxX"]);
                double default_min_y = resolve(config["defaults"]["minY"]);
                double default_max_y = resolve(config["defaults"]["maxY"]);

                cfg.modes.clear();

                for (auto mode : config["modes"]) {
                    std::string mode_name = mode.first.as<std::string>();

                    // Some modes define their own defaults that override the top-level ones
                    Eigen::Vector2d mode_attraction =
                        mode.second["defaults"]["attraction"]
                            ? Eigen::Vector2d{mode.second["defaults"]["attraction"]["x"].as<double>(),
                                              mode.second["defaults"]["attraction"]["y"].as<double>()}
                            : default_attraction;
                    double mode_min_x =
                        mode.second["defaults"]["minX"] ? resolve(mode.second["defaults"]["minX"]) : default_min_x;
                    double mode_max_x =
                        mode.second["defaults"]["maxX"] ? resolve(mode.second["defaults"]["maxX"]) : default_max_x;
                    double mode_min_y =
                        mode.second["defaults"]["minY"] ? resolve(mode.second["defaults"]["minY"]) : default_min_y;
                    double mode_max_y =
                        mode.second["defaults"]["maxY"] ? resolve(mode.second["defaults"]["maxY"]) : default_max_y;

                    for (auto robot : mode.second["robots"]) {
                        int id  = std::stoi(robot.first.as<std::string>());
                        auto& n = robot.second;

                        // Robot-level values override mode defaults if present
                        RobotSlot slot;
                        slot.offset     = {resolve(n["offset"]["x"]), resolve(n["offset"]["y"])};
                        slot.attraction = n["attraction"] ? Eigen::Vector2d{n["attraction"]["x"].as<double>(),
                                                                            n["attraction"]["y"].as<double>()}
                                                          : mode_attraction;
                        slot.min_x      = n["minX"] ? resolve(n["minX"]) : mode_min_x;
                        slot.max_x      = n["maxX"] ? resolve(n["maxX"]) : mode_max_x;
                        slot.min_y      = n["minY"] ? resolve(n["minY"]) : mode_min_y;
                        slot.max_y      = n["maxY"] ? resolve(n["maxY"]) : mode_max_y;

                        cfg.modes[mode_name][id] = slot;
                    }
                }
            });

        on<Provide<SupportMsg>,
           Optional<With<Ball>>,
           With<Field>,
           With<GameState>,
           With<GlobalConfig>,
           With<FieldDescription>,
           With<Sensors>,
           Optional<With<Robots>>>()
            .then([this](const std::shared_ptr<const Ball>& ball,
                         const Field& field,
                         const GameState& game_state,
                         const GlobalConfig& global_config,
                         const FieldDescription& fd,
                         const Sensors& sensors,
                         const std::shared_ptr<const Robots>& robots) {
                auto position =
                    calculate_support_position(ball, field, game_state, global_config, fd, robots, sensors.Hrw);

                // A teammate is about to pass to this robot: stop where it is and face the ball, so the passer has a
                // still target and it is plain who the pass is for
                unsigned int passer = 0;
                if (robots && ball && game_state.phase.value == GameState::Phase::PLAYING) {
                    for (const auto& robot : robots->robots) {
                        if (robot.teammate && robot.purpose.pass_target == global_config.player_id) {
                            passer = robot.purpose.player_id;
                        }
                    }
                }
                if (passer != last_passer) {
                    if (passer != 0) {
                        log<INFO>("Ready to receive a pass from", passer);
                    }
                    last_passer = passer;
                }
                if (passer != 0) {
                    position = (field.Hfw * sensors.Hrw.inverse()).translation();
                }

                if (!position)
                    return;  // no slot for this robot (or config not yet loaded)

                // Make robot always face ball while playing
                double yaw = M_PI;
                if (ball && game_state.phase.value == GameState::Phase::PLAYING) {
                    Eigen::Vector3d rBFf = field.Hfw * ball->rBWw;
                    yaw                  = std::atan2(rBFf.y() - position->y(), rBFf.x() - position->x());
                }

                emit<Task>(
                    std::make_unique<WalkToFieldPosition>(pos_rpy_to_transform(*position, Eigen::Vector3d(0, 0, yaw)),
                                                          true,
                                                          cfg.stop_threshold,
                                                          cfg.stopped_threshold));

                // Always track the ball with the head, regardless of game phase.
                emit<Task>(std::make_unique<LookAtBall>());
            });

        // Continuously compute and emit what this robot's support position would be right now, even when
        // it isn't currently assigned the Support purpose - lets NUsight show a live "what if" preview
        // regardless of which robot is actually supporting.
        on<Every<10, Per<std::chrono::seconds>>,
           Optional<With<Ball>>,
           With<Field>,
           With<GameState>,
           With<GlobalConfig>,
           With<FieldDescription>,
           With<Sensors>,
           Optional<With<Robots>>>()
            .then([this](const std::shared_ptr<const Ball>& ball,
                         const Field& field,
                         const GameState& game_state,
                         const GlobalConfig& global_config,
                         const FieldDescription& fd,
                         const Sensors& sensors,
                         const std::shared_ptr<const Robots>& robots) {
                auto position =
                    calculate_support_position(ball, field, game_state, global_config, fd, robots, sensors.Hrw);
                if (!position)
                    return;  // no slot for this robot (or config not yet loaded)

                auto support_position       = std::make_unique<SupportPosition>();
                support_position->player_id = global_config.player_id;
                support_position->position  = position->head<2>();
                emit(support_position);
            });
    }

    std::optional<Eigen::Vector3d> Support::calculate_support_position(const std::shared_ptr<const Ball>& ball,
                                                                       const Field& field,
                                                                       const GameState& game_state,
                                                                       const GlobalConfig& global_config,
                                                                       const FieldDescription& fd,
                                                                       const std::shared_ptr<const Robots>& robots,
                                                                       const Eigen::Isometry3d& Hrw) const {
        // Open play: stand where the player with the ball can pass to
        const bool open_play = game_state.phase.value == GameState::Phase::PLAYING
                               && game_state.mode.value == GameState::Mode::NORMAL && !game_state.stopped;
        // A kick-off is under way until the ball is in play: kicked and moving off the centre spot, or
        // kick_off_ball_free_time after play started (HSL rules). Until then everyone but the kicker keeps to our own
        // half, and out of the centre circle at the other team's kick-off.
        const auto now = NUClear::clock::now();
        if (game_state.phase.value != GameState::Phase::PLAYING) {
            kick_off_pending = game_state.phase.value == GameState::Phase::SET;
            kick_off_since   = now;
        }
        if (kick_off_pending && game_state.phase.value == GameState::Phase::PLAYING && ball) {
            const double off_centre = (field.Hfw * ball->rBWw).head<2>().norm();
            if (off_centre > cfg.kick_off_ball_moved
                || std::chrono::duration<double>(now - kick_off_since).count() > cfg.kick_off_ball_free_time) {
                kick_off_pending = false;
            }
        }

        if (cfg.pass_options && open_play && ball) {
            auto spot = pass_option(*ball, field, global_config, fd, robots, Hrw);
            if (spot && kick_off_pending) {
                spot->x()             = std::max(spot->x(), cfg.kick_off_half_margin);
                const double keep_out = fd.dimensions.center_circle_diameter / 2.0 + cfg.kick_off_half_margin;
                if (!game_state.our_kick_off && spot->head<2>().norm() < keep_out) {
                    const Eigen::Vector2d out = spot->head<2>().norm() > 1e-3
                                                    ? Eigen::Vector2d(spot->head<2>().normalized())
                                                    : Eigen::Vector2d(1.0, 0.0);
                    spot->head<2>()           = out * keep_out;
                    spot->x()                 = std::max(spot->x(), cfg.kick_off_half_margin);
                }
            }
            return spot;
        }

        // Select the formation mode matching the current set play, with the kicking team
        // (our_kick_off tracks the GameController's kicking_team) picking the us/them variant
        const std::string suffix = game_state.our_kick_off ? "_us" : "_them";
        std::string mode_name;
        switch (game_state.mode.value) {
            case GameState::Mode::DIRECT_FREEKICK: mode_name = "direct_free_kick" + suffix; break;
            case GameState::Mode::INDIRECT_FREEKICK: mode_name = "indirect_free_kick" + suffix; break;
            case GameState::Mode::PENALTYKICK: mode_name = "penalty_kick" + suffix; break;
            case GameState::Mode::CORNER_KICK: mode_name = "corner_kick" + suffix; break;
            case GameState::Mode::GOAL_KICK: mode_name = "goal_kick" + suffix; break;
            case GameState::Mode::THROW_IN: mode_name = "throw_in" + suffix; break;
            default:
                // No set play: kickoff formation while positioning in ready, normal play otherwise
                mode_name = game_state.phase.value == GameState::Phase::READY ? "kickoff" + suffix : "normal_play";
                break;
        }

        // Look up this robot's slot; bail out if the formation config cannot supply one
        const RobotSlot* slot_ptr = find_slot(mode_name, global_config.player_id);
        if (slot_ptr == nullptr)
            return std::nullopt;  // no slot for this robot (or config not yet loaded)
        const auto& slot = *slot_ptr;

        // Calculate target position
        Eigen::Vector3d position{slot.offset.x(), slot.offset.y(), 0};
        if (ball) {
            Eigen::Vector3d rBFf = field.Hfw * ball->rBWw;
            // Formation.yaml uses a mirrored x-axis, so flip the ball's x to match before combining it
            // with the formation coefficients
            double ball_x = -rBFf.x();
            position.x()  = std::clamp(slot.offset.x() + slot.attraction.x() * ball_x, slot.min_x, slot.max_x);
            position.y()  = std::clamp(slot.offset.y() + slot.attraction.y() * rBFf.y(), slot.min_y, slot.max_y);
        }

        // Clamp to field
        double half_length = fd.dimensions.field_length / 2.0;
        double half_width  = fd.dimensions.field_width / 2.0;
        position.x()       = std::clamp(position.x(), -half_length, half_length);
        position.y()       = std::clamp(position.y(), -half_width, half_width);

        // Convert out of Formation.yaml's mirrored x convention and into our own field frame
        position.x() = -position.x();

        return position;
    }

    std::optional<Eigen::Vector3d> Support::pass_option(const Ball& ball,
                                                        const Field& field,
                                                        const GlobalConfig& global_config,
                                                        const FieldDescription& fd,
                                                        const std::shared_ptr<const Robots>& robots,
                                                        const Eigen::Isometry3d& Hrw) const {
        const Eigen::Vector2d rBFf = (field.Hfw * ball.rBWw).head<2>();

        // The players without the ball: this robot and every active teammate that isn't attacking or in goal
        std::vector<pass_options::Player> players{
            {global_config.player_id, (field.Hfw * Hrw.inverse()).translation().head<2>()}};
        if (robots) {
            for (const auto& robot : robots->robots) {
                if (robot.teammate && robot.purpose.active && robot.purpose.player_id != global_config.player_id
                    && robot.purpose.purpose != SoccerPosition::ATTACK
                    && robot.purpose.purpose != SoccerPosition::GOALIE) {
                    players.push_back({robot.purpose.player_id, (field.Hfw * robot.rRWw).head<2>()});
                }
            }
        }

        const pass_options::FieldSize size{fd.dimensions.field_length,
                                           fd.dimensions.field_width,
                                           fd.dimensions.goal_area_length,
                                           fd.dimensions.goal_area_width,
                                           fd.dimensions.goal_width};
        // Who gets to the ball first: if the opponents will, cover our goal instead of offering passes
        namespace eval            = utility::strategy::evaluation;
        const Eigen::Vector2d vBF = (field.Hfw.linear() * Eigen::Vector3d(ball.vBw.x(), ball.vBw.y(), 0.0)).head<2>();
        const eval::Model model{};
        double t_us =
            eval::ownership_time(players.front().position, rBFf, vBF, model.opponent_speed, model.rolling_decel);
        double t_them = std::numeric_limits<double>::infinity();
        if (robots) {
            for (const auto& robot : robots->robots) {
                const Eigen::Vector2d r = (field.Hfw * robot.rRWw).head<2>();
                const double t          = eval::ownership_time(r, rBFf, vBF, model.opponent_speed, model.rolling_decel);
                if (robot.teammate && robot.purpose.active) {
                    t_us = std::min(t_us, t);
                }
                else if (!robot.teammate) {
                    t_them = std::min(t_them, t + model.opponent_reaction);
                }
            }
        }
        const bool covering = t_them + cfg.pass_options_cfg.cover_margin < t_us;
        if (covering != last_covering) {
            log<INFO>(covering ? "They will have the ball: covering" : "We will have the ball: offering passes");
            last_covering = covering;
        }

        const auto spots      = covering ? pass_options::cover_spots(rBFf, players.size(), cfg.pass_options_cfg, size)
                                         : pass_options::spots(rBFf, players.size(), cfg.pass_options_cfg, size);
        const auto assignment = pass_options::assign(players, spots);
        const auto mine       = assignment.find(global_config.player_id);
        if (mine == assignment.end()) {
            return std::nullopt;
        }

        // Move this robot's spot to where a pass would do the most good, away from opponents and the other spots
        std::vector<Eigen::Vector2d> opponents{};
        if (robots) {
            for (const auto& robot : robots->robots) {
                if (!robot.teammate) {
                    opponents.push_back((field.Hfw * robot.rRWw).head<2>());
                }
            }
        }
        std::vector<Eigen::Vector2d> others{};
        for (const auto& [id, spot] : assignment) {
            if (id != global_config.player_id) {
                others.push_back(spot);
            }
        }
        const Eigen::Vector2d spot =
            covering ? mine->second
                     : pass_options::refine(mine->second, rBFf, opponents, others, cfg.pass_options_cfg, size);
        return Eigen::Vector3d(spot.x(), spot.y(), 0.0);
    }

    auto Support::find_slot(const std::string& mode_name, int player_id) const -> const RobotSlot* {
        // Select the requested formation mode, falling back to normal_play when it is not defined
        auto mode_it = cfg.modes.find(mode_name);
        if (mode_it == cfg.modes.end())
            mode_it = cfg.modes.find("normal_play");

        // Neither the mode nor the normal_play fallback exists (e.g. Formation.yaml not loaded yet)
        if (mode_it == cfg.modes.end())
            return nullptr;

        // Look up this robot's slot within the selected mode
        const auto& robots = mode_it->second;
        auto slot_it       = robots.find(player_id);
        return slot_it == robots.end() ? nullptr : &slot_it->second;
    }

}  // namespace module::purpose
