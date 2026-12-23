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
#include "WalkToFieldPosition.hpp"

#include <fmt/format.h>

#include "keep_out.hpp"

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/input/GameState.hpp"
#include "message/input/Sensors.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/localisation/Robot.hpp"
#include "message/planning/WalkPath.hpp"
#include "message/skill/Walk.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/support/FieldDescription.hpp"

namespace module::strategy {

    using extension::Configuration;
    using message::input::GameState;
    using message::input::Sensors;
    using message::localisation::Ball;
    using message::localisation::Field;
    using message::localisation::Robots;
    using message::planning::WalkTo;
    using message::skill::Walk;
    using message::support::FieldDescription;
    using WalkToFieldPositionTask = message::strategy::WalkToFieldPosition;

    WalkToFieldPosition::WalkToFieldPosition(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration>("WalkToFieldPosition.yaml").then([this](const Configuration& config) {
            // Use configuration here from file WalkToFieldPosition.yaml
            this->log_level          = config["log_level"].as<NUClear::LogLevel>();
            cfg.stop_threshold       = config["stop_threshold"].as<double>();
            cfg.stopped_threshold    = config["stopped_threshold"].as<double>();
            cfg.field_border         = config["field_border"].as<double>();
            cfg.beside_ball          = config["beside_ball"].as<double>();
            cfg.make_way_distance    = config["make_way_distance"].as<double>();
            cfg.hold_ground_distance = config["hold_ground_distance"].as<double>();
            cfg.ball_margin          = config["keep_out"]["ball_margin"].as<double>();
            cfg.area_margin          = config["keep_out"]["area_margin"].as<double>();
            cfg.walk_on_entry        = config["walk_on"]["entry"].as<double>();
            cfg.walk_on_goalie_wait  = std::chrono::duration_cast<NUClear::clock::duration>(
                std::chrono::duration<double>(config["walk_on"]["goalie_wait"].as<double>()));
        });

        on<Start<WalkToFieldPositionTask>>().then([this](const WalkToFieldPositionTask& walk_to_field_position) {
            current_threshold = walk_to_field_position.stop_threshold_override > 0.0
                                    ? walk_to_field_position.stop_threshold_override
                                    : cfg.stop_threshold;
        });

        on<Provide<WalkToFieldPositionTask>,
           With<Field>,
           With<Sensors>,
           Optional<With<Ball>>,
           Optional<With<Robots>>,
           Optional<With<GameState>>,
           Optional<With<FieldDescription>>>()
            .then([this](const WalkToFieldPositionTask& walk_to_field_position,
                         const Field& field,
                         const Sensors& sensors,
                         const std::shared_ptr<const Ball>& ball,
                         const std::shared_ptr<const Robots>& robots,
                         const std::shared_ptr<const GameState>& game_state,
                         const std::shared_ptr<const FieldDescription>& fd) {
                // While the opponents take a restart, the rules keep us away from the ball
                constexpr double EDGE    = 0.2;
                Eigen::Isometry3d Hfd    = walk_to_field_position.Hfd;
                bool detour              = false;
                const bool their_restart = game_state && game_state->mode.value >= GameState::Mode::DIRECT_FREEKICK
                                           && game_state->mode.value <= GameState::Mode::THROW_IN
                                           && !game_state->our_kick_off;
                // Never leave the field, e.g. after a ball that has gone out: that is a penalty. Only to stand behind a
                // ball on the line that we may play
                if (fd) {
                    const auto& d = fd->dimensions;
                    std::optional<Eigen::Vector2d> rBFf{};
                    if (ball && !their_restart) {
                        rBFf = (field.Hfw * ball->rBWw).head<2>();
                    }
                    const Eigen::Vector2d rDFf  = Hfd.translation().head<2>();
                    Hfd.translation().head<2>() = keep_out::on_field(
                        rDFf,
                        d.field_length,
                        d.field_width,
                        keep_out::border_at(rDFf, rBFf, d.field_length, d.field_width, cfg.field_border));
                }
                // Walking on from the touchlines: straight in first, the goalie after the others
                const bool walking_on = fd && game_state && game_state->phase == GameState::Phase::READY;
                if (!walking_on) {
                    ready_since.reset();
                }
                else {
                    if (!ready_since) {
                        ready_since = NUClear::clock::now();
                    }
                    const Eigen::Vector2d rRFf = (field.Hfw * sensors.Hrw.inverse().translation()).head<2>();
                    const double width         = fd->dimensions.field_width;
                    if (game_state->self.goalie && std::abs(rRFf.y()) > width / 2.0
                        && NUClear::clock::now() - *ready_since < cfg.walk_on_goalie_wait) {
                        emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()));
                        return;
                    }
                    const Eigen::Vector2d rDFf = Hfd.translation().head<2>();
                    const Eigen::Vector2d rPFf = keep_out::walk_on(rRFf, rDFf, width, cfg.walk_on_entry);
                    if (rPFf != rDFf) {
                        detour                      = true;
                        Hfd.translation().head<2>() = rPFf;
                        Hfd.linear() = Eigen::AngleAxisd(std::copysign(M_PI_2, -rRFf.y()), Eigen::Vector3d::UnitZ())
                                           .toRotationMatrix();
                    }
                }
                if (ball && fd && their_restart) {
                    const auto& d = fd->dimensions;
                    keep_out::Zone zone{};
                    zone.ball         = (field.Hfw * ball->rBWw).head<2>();
                    zone.radius       = d.center_circle_diameter / 2.0 + cfg.ball_margin;
                    zone.field_length = d.field_length;
                    zone.field_width  = d.field_width;
                    zone.area_length  = d.penalty_area_length;
                    zone.area_width   = d.penalty_area_width;
                    zone.goal_width   = d.goal_width;
                    zone.area_margin  = cfg.area_margin;
                    zone.behind_ball  = game_state->mode == GameState::Mode::PENALTYKICK;
                    zone.own_area     = zone.behind_ball
                                    || (zone.ball.x() >= d.field_length / 2.0 - d.penalty_area_length
                                        && std::abs(zone.ball.y()) <= d.penalty_area_width / 2.0);
                    zone.opponent_area = game_state->mode == GameState::Mode::GOAL_KICK;

                    const Eigen::Vector2d rRFf = (field.Hfw * sensors.Hrw.inverse().translation()).head<2>();
                    const Eigen::Vector2d rDFf =
                        keep_out::nearest_legal(zone, Hfd.translation().head<2>(), game_state->self.goalie);
                    const Eigen::Vector2d rPFf = keep_out::way_round(zone, rRFf, rDFf);
                    // The target is at the edge of the zone, so allow a little before saying we are in it
                    keep_out::Zone inner = zone;
                    inner.radius -= EDGE;
                    inner.area_margin -= EDGE;
                    const bool too_close = !keep_out::legal(inner, rRFf);
                    if (too_close != clearing) {
                        log<INFO>(fmt::format("Opponents' restart: {} ({:.1f} m from the ball)",
                                              too_close ? "moving out of the way" : "out of the way",
                                              (rRFf - zone.ball).norm()));
                        clearing = too_close;
                    }
                    // Keep walking, however close to the target, until we are out and there
                    detour = rPFf != rDFf || (too_close && (rRFf - rDFf).norm() > cfg.stop_threshold);
                    Hfd.translation().head<2>() = rPFf;
                }
                else {
                    clearing = false;
                }

                // Over the line, and not to play a ball on it: come back in before anything else, as being out is a
                // penalty
                if (fd && !walking_on && !(game_state && game_state->self.goalie)) {
                    const auto& d              = fd->dimensions;
                    const Eigen::Vector2d rRFf = (field.Hfw * sensors.Hrw.inverse().translation()).head<2>();
                    std::optional<Eigen::Vector2d> rBFf{};
                    if (ball) {
                        rBFf = (field.Hfw * ball->rBWw).head<2>();
                    }
                    const bool playing_it = !their_restart && rBFf && (rRFf - *rBFf).norm() < cfg.beside_ball;
                    if (const auto in = keep_out::come_in(rRFf, rBFf, d.field_length, d.field_width);
                        in && !playing_it) {
                        detour                      = true;
                        Hfd.translation().head<2>() = *in;
                    }
                }

                // Transform from desired field position into robot space
                Eigen::Isometry3d Hrd      = sensors.Hrw * field.Hfw.inverse() * Hfd;
                double translational_error = Hrd.translation().norm();

                // Compute the error between the desired heading and the measured heading
                Eigen::Isometry3d Hfr          = field.Hfw * sensors.Hrw.inverse();
                Eigen::Vector3d desired_unit_x = Hfd.linear().col(0);
                double desired_heading         = std::atan2(desired_unit_x.y(), desired_unit_x.x());
                double measured_heading        = std::atan2(Hfr.linear().col(0).y(), Hfr.linear().col(0).x());

                double angle_error = std::abs(desired_heading - measured_heading);
                // Normalize the angle error to be within the range [-pi, pi]
                angle_error = std::atan2(std::sin(angle_error), std::cos(angle_error));

                // Standing somewhere, rather than going for the ball: make way for a robot that comes too near. The
                // goalie stays in its goal.
                const bool at_ball = ball && (sensors.Hrw * ball->rBWw).head<2>().norm() < cfg.hold_ground_distance;
                const bool make_way =
                    walk_to_field_position.stop_at_target && !at_ball && !(game_state && game_state->self.goalie);
                const bool crowded =
                    make_way && robots
                    && std::any_of(robots->robots.begin(), robots->robots.end(), [&](const auto& robot) {
                           return (sensors.Hrw * robot.rRWw).template head<2>().norm() < cfg.make_way_distance;
                       });

                // If the robot is close enough to the target and the angle error is small enough, stop the robot
                if (translational_error < current_threshold && std::abs(angle_error) < current_threshold
                    && walk_to_field_position.stop_at_target && !detour && !crowded) {
                    emit<Task>(std::make_unique<Walk>(Eigen::Vector3d::Zero()));
                    // Increase the threshold to the stopped threshold to prevent oscillations
                    current_threshold = walk_to_field_position.stopped_threshold_override > 0.0
                                            ? walk_to_field_position.stopped_threshold_override
                                            : cfg.stopped_threshold;
                    log<DEBUG>("Stopped at field position");
                }
                else {
                    log<DEBUG>("Walking to field position");
                    emit<Task>(std::make_unique<WalkTo>(Hrd, make_way));
                }
            });
    }

}  // namespace module::strategy
