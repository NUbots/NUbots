/*
 * MIT License
 *
 * Copyright (c) 2022 NUbots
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

#include "Servos.hpp"

#include <algorithm>

#include "extension/Configuration.hpp"

#include "message/actuation/Limbs.hpp"
#include "message/actuation/Servos.hpp"
#include "message/booster/BoosterHeadRot.hpp"
#include "message/booster/BoosterLowCmd.hpp"
#include "message/input/Sensors.hpp"

#include "utility/input/ServoID.hpp"

namespace module::actuation {

    using extension::Configuration;
    using message::actuation::Head;
    using message::booster::BoosterHeadRot;
    using message::booster::BoosterLowCmd;
    using message::input::Sensors;
    using utility::input::ServoID;
    using ServosTask = message::actuation::Servos;

    Servos::Servos(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration, Sync<Servos>>("Servos.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();
            if (const auto head = config.config["look_head"]; head.IsDefined()) {
                head_kp = head["kp"].as<float>(10.0F);
                head_kd = head["kd"].as<float>(0.5F);
            }
        });

        on<Provide<Head>, Sync<Servos>>().then([this](const Head& head) {
            const auto yaw   = head.servos.find(ServoID::HEAD_YAW);
            const auto pitch = head.servos.find(ServoID::HEAD_PITCH);
            if (yaw == head.servos.end() || pitch == head.servos.end()) {
                head_target.reset();
                return;
            }
            Eigen::Vector2d target(yaw->second.position, pitch->second.position);
            if (!target.allFinite()) {
                head_target.reset();
                return;
            }
            target.x() = std::clamp(target.x(), -0.785, 0.785);
            target.y() = std::clamp(target.y(), -0.3, 1.0);
            head_target = target;
            // Firmware gait and existing walk adapters consume the Director-selected head target.
            // HardwareIO suppresses the RotateHead RPC in CUSTOM, which uses the joint packet.
            emit(std::make_unique<BoosterHeadRot>(target));
        });

        on<Stop<Head>, Sync<Servos>>().then([this] { head_target.reset(); });

        on<Provide<ServosTask>, Optional<With<Sensors>>, Sync<Servos>, Priority::HIGH>().then(
            [this](const ServosTask& servos, const std::shared_ptr<const Sensors>& sensors) {
                auto cmd = std::make_unique<BoosterLowCmd>(servos.command);
                if (!servos.head_from_task) {
                    emit(std::move(cmd));
                    return;
                }
                if (cmd->cmd_type != BoosterLowCmd::CmdType::SERIAL || cmd->motor_cmd.size() != 22) {
                    log<ERROR>("A Look-controlled head requires a 22-joint K1 serial command");
                    return;
                }
                // The SDK packet begins with yaw and pitch. Without a Head owner, fall back to
                // measured angles, indexed in Sensors by ServoID. Body targets are independent.
                auto target = head_target;
                if (!target && sensors && sensors->servo.size() > std::max(ServoID::HEAD_YAW, ServoID::HEAD_PITCH)) {
                    target.emplace(sensors->servo[ServoID::HEAD_YAW].present_position,
                                   sensors->servo[ServoID::HEAD_PITCH].present_position);
                }
                if (!target || !target->allFinite()) {
                    cmd->motor_cmd[0] = {};
                    cmd->motor_cmd[1] = {};
                    emit(std::move(cmd));
                    return;
                }
                target->x() = std::clamp(target->x(), -0.785, 0.785);
                // The K1 serial pitch joint reaches its upper limit before the SDK RotateHead limit.
                target->y() = std::clamp(target->y(), -0.3, 0.855);
                for (int j = 0; j < 2; ++j) {
                    auto& motor = cmd->motor_cmd[j];
                    motor       = {};
                    motor.mode  = 1;
                    motor.q     = static_cast<float>((*target)[j]);
                    motor.kp    = head_kp;
                    motor.kd    = head_kd;
                }
                emit(std::move(cmd));
            });
    }

}  // namespace module::actuation
