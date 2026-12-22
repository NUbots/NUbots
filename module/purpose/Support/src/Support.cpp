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
#include "Support.hpp"

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/input/GameState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/purpose/Player.hpp"
#include "message/purpose/Purpose.hpp"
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

            auto& p             = cfg.positions;
            p.field_margin      = config["field_margin"].as<double>();
            p.goal_area_margin  = config["goal_area_margin"].as<double>();
            p.min_ball_distance = config["min_ball_distance"].as<double>();

            const auto& offer    = config["offer_pass"];
            p.ahead              = offer["ahead"].as<double>();
            p.wide               = offer["wide"].as<double>();
            p.search_radius      = offer["search_radius"].as<double>();
            p.search_step        = offer["search_step"].as<double>();
            p.space_weight       = offer["space_weight"].as<double>();
            p.space_range        = offer["space_range"].as<double>();
            p.crowd_weight       = offer["crowd_weight"].as<double>();
            p.crowd_range        = offer["crowd_range"].as<double>();
            p.anchor_weight      = offer["anchor_weight"].as<double>();
            p.through_weight     = offer["through_weight"].as<double>();
            p.opponent_clearance = offer["opponent_clearance"].as<double>();

            const auto& block      = config["block_pass"];
            p.block_distance       = block["distance"].as<double>();
            p.block_behind         = block["behind"].as<double>();
            p.block_walk_weight    = block["walk_weight"].as<double>();
            p.block_cover_fraction = block["cover_fraction"].as<double>();
            p.block_cover_offset   = block["cover_offset"].as<double>();
        });

        on<Provide<SupportMsg>,
           With<Ball>,
           With<Field>,
           With<Sensors>,
           Optional<With<Robots>>,
           With<GameState>,
           With<GlobalConfig>,
           With<FieldDescription>>()
            .then([this](const SupportMsg& support,
                         const Ball& ball,
                         const Field& field,
                         const Sensors& sensors,
                         const std::shared_ptr<const Robots>& robots,
                         const GameState& game_state,
                         const GlobalConfig& global_config,
                         const FieldDescription& fd) {
                const Eigen::Vector2d rBFf = (field.Hfw * ball.rBWw).head<2>();

                if (support.opponents_have_ball != blocking) {
                    blocking = support.opponents_have_ball;
                    log<INFO>(blocking ? "The opponents have the ball: blocking passes" : "Offering a pass");
                }

                // The players to share the spots out among: this robot and every active teammate that isn't attacking,
                // defending or in goal, as far as we know
                std::vector<positions::Player> players{
                    {global_config.player_id, (field.Hfw * sensors.Hrw.inverse()).translation().head<2>()}};
                std::vector<Eigen::Vector2d> opponents{};
                std::vector<Eigen::Vector2d> others{};
                if (robots) {
                    positions::Player furthest_back{};
                    std::vector<positions::Player> spare{};
                    for (const auto& robot : robots->robots) {
                        const Eigen::Vector2d rRFf = (field.Hfw * robot.rRWw).head<2>();
                        if (!robot.teammate) {
                            opponents.push_back(rRFf);
                            continue;
                        }
                        const unsigned int id = robot.purpose.player_id;
                        if (id == global_config.player_id) {
                            continue;
                        }
                        others.push_back(rRFf);
                        const bool goalie =
                            robot.purpose.purpose == SoccerPosition::GOALIE
                            || std::any_of(game_state.team.players.begin(),
                                           game_state.team.players.end(),
                                           [&](const auto& player) { return player.goalie && player.id == id; });
                        if (!robot.purpose.active || goalie || robot.purpose.purpose == SoccerPosition::ATTACK) {
                            continue;
                        }
                        spare.push_back({id, rRFf});
                        if (furthest_back.id == 0 || rRFf.x() > furthest_back.position.x()) {
                            furthest_back = spare.back();
                        }
                    }
                    // Team messages don't say who defends, but it is the one furthest back (see purpose::FieldPlayer)
                    for (const auto& player : spare) {
                        if (player.id != furthest_back.id) {
                            players.push_back(player);
                        }
                    }
                }

                const positions::FieldSize size{fd.dimensions.field_length,
                                                fd.dimensions.field_width,
                                                fd.dimensions.goal_area_length,
                                                fd.dimensions.goal_area_width,
                                                fd.dimensions.goal_width};
                const auto spots      = blocking ? positions::block_spots(rBFf, opponents, players, cfg.positions, size)
                                                 : positions::pass_spots(rBFf, players.size(), cfg.positions, size);
                const auto assignment = positions::assign(players, spots);
                Eigen::Vector2d rPFf  = assignment.at(global_config.player_id);
                if (!blocking) {
                    // Move to where a pass would do the most good, clear of teammates and where they are going
                    for (const auto& [id, spot] : assignment) {
                        if (id != global_config.player_id) {
                            others.push_back(spot);
                        }
                    }
                    rPFf = positions::refine(rPFf, rBFf, opponents, others, cfg.positions, size);
                }

                // Face the ball, ready to receive it
                const double yaw = std::atan2(rBFf.y() - rPFf.y(), rBFf.x() - rPFf.x());
                emit<Task>(std::make_unique<WalkToFieldPosition>(
                    pos_rpy_to_transform(Eigen::Vector3d(rPFf.x(), rPFf.y(), 0.0), Eigen::Vector3d(0.0, 0.0, yaw)),
                    true,
                    cfg.stop_threshold,
                    cfg.stopped_threshold));
                // Track the ball with the head. Optional, as purpose::FieldPlayer looks at the ball itself while
                // playing: a required task that loses to it would stop the walk above as well.
                emit<Task>(std::make_unique<LookAtBall>(), 0, true);

                // For NUsight
                emit(std::make_unique<SupportPosition>(global_config.player_id, rPFf));
            });
    }

}  // namespace module::purpose
