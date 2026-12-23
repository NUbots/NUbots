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
#include "Defend.hpp"

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/purpose/Player.hpp"
#include "message/strategy/WalkToFieldPosition.hpp"
#include "message/support/FieldDescription.hpp"

#include "utility/math/euler.hpp"
#include "utility/strategy/play_evaluation.hpp"

namespace module::purpose {

    using extension::Configuration;

    using DefendMsg = message::purpose::Defend;

    using message::localisation::Ball;
    using message::localisation::Field;
    using message::strategy::WalkToFieldPosition;
    using message::support::FieldDescription;
    using utility::math::euler::pos_rpy_to_transform;

    Defend::Defend(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration>("Defend.yaml").then([this](const Configuration& config) {
            // Use configuration here from file Defend.yaml
            this->log_level = config["log_level"].as<NUClear::LogLevel>();
            cfg.ball_gap    = config["ball_gap"].as<double>();
        });

        on<Provide<DefendMsg>, With<Ball>, With<Field>, With<FieldDescription>>().then(
            [this](const Ball& ball, const Field& field, const FieldDescription& fd) {
                // In this state, we are expected to hang back in the case that we become the attacking robot
                // Stay in the line of sight between the ball and the goal

                // Ball position in field frame
                const Eigen::Vector3d rBFf = field.Hfw * ball.rBWw;

                // On the line from the ball to our goal at the edge of the penalty area, but always between the two
                utility::strategy::evaluation::Model model{};
                model.field_length = fd.dimensions.field_length;
                model.field_width  = fd.dimensions.field_width;
                const Eigen::Vector2d spot =
                    utility::strategy::evaluation::defend_spot(rBFf.head<2>(),
                                                               fd.dimensions.penalty_area_length,
                                                               cfg.ball_gap,
                                                               model);
                const Eigen::Vector2d to_ball = rBFf.head<2>() - spot;

                // Walk to the optimal position
                emit<Task>(std::make_unique<WalkToFieldPosition>(
                    pos_rpy_to_transform(Eigen::Vector3d(spot.x(), spot.y(), 0.0),
                                         Eigen::Vector3d(0, 0, std::atan2(to_ball.y(), to_ball.x()))),
                    true));
            });
    }


}  // namespace module::purpose
