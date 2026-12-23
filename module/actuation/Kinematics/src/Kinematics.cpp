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
#include "Kinematics.hpp"

#include "extension/Behaviour.hpp"
#include "extension/Configuration.hpp"

#include "message/actuation/Limbs.hpp"
#include "message/actuation/LimbsIK.hpp"
#include "message/actuation/ServoCommand.hpp"
#include "message/booster/BoosterHeadRot.hpp"
#include "message/booster/BoosterMode.hpp"

#include "utility/input/ServoID.hpp"
#include "utility/math/comparison.hpp"
#include "utility/math/coordinates.hpp"

namespace module::actuation {

    using extension::Configuration;
    using message::actuation::Head;
    using message::actuation::HeadIK;
    using message::actuation::ServoCommand;
    using message::booster::BoosterHeadRot;
    using message::booster::K1Mode;
    using utility::input::ServoID;
    using utility::math::coordinates::screen_angular_from_object_direction;

    Kinematics::Kinematics(std::unique_ptr<NUClear::Environment> environment)
        : BehaviourReactor(std::move(environment)) {

        on<Configuration>("Kinematics.yaml").then([this](const Configuration& config) {
            // Use configuration here from file Kinematics.yaml
            this->log_level = config["log_level"].as<NUClear::LogLevel>();
            cfg.min_yaw     = config["head"]["min_yaw"].as<double>();
            cfg.max_yaw     = config["head"]["max_yaw"].as<double>();
            cfg.min_pitch   = config["head"]["min_pitch"].as<double>();
            cfg.max_pitch   = config["head"]["max_pitch"].as<double>();
        });

        /// @brief Calculates head kinematics and makes a task for the Head servos, in CUSTOM mode
        on<Provide<HeadIK>, When<K1Mode, std::equal_to, K1Mode::CUSTOM>, Needs<Head>>().then(
            [this](const HeadIK& head_ik, const RunReason& run_reason) {
                // If the head is done moving, then IK is done
                if (run_reason == RunReason::SUBTASK_DONE) {
                    emit<Task>(std::make_unique<Done>());
                    return;
                }

                const Eigen::Vector2d angles = head_angles(head_ik.uPCt);

                auto head = std::make_unique<Head>();
                head->servos[ServoID::HEAD_YAW] =
                    ServoCommand(head_ik.time, angles.x(), head_ik.servos.at(ServoID::HEAD_YAW));
                head->servos[ServoID::HEAD_PITCH] =
                    ServoCommand(head_ik.time, angles.y(), head_ik.servos.at(ServoID::HEAD_PITCH));
                emit<Task>(head);
            });

        /// @brief Calculates head kinematics and requests the SDK head rotation, when not in CUSTOM mode
        on<Provide<HeadIK>, When<K1Mode, std::not_equal_to, K1Mode::CUSTOM>>().then(
            [this](const HeadIK& head_ik) { emit(std::make_unique<BoosterHeadRot>(head_angles(head_ik.uPCt))); });
    }

    Eigen::Vector2d Kinematics::head_angles(const Eigen::Vector3d& uPCt) const {
        // {atan2(y, x), atan2(z, x)} = {yaw, pitch}, with pitch negated as the K1's head pitch is downward positive
        Eigen::Vector2d angles = screen_angular_from_object_direction(uPCt);
        angles.y()             = -angles.y();
        return {utility::math::clamp(cfg.min_yaw, angles.x(), cfg.max_yaw),
                utility::math::clamp(cfg.min_pitch, angles.y(), cfg.max_pitch)};
    }

}  // namespace module::actuation
