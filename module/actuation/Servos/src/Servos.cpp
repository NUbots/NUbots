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
#include <map>
#include <memory>
#include <optional>

#include "extension/Configuration.hpp"

#include "message/actuation/Limbs.hpp"
#include "message/actuation/Servos.hpp"
#include "message/booster/BoosterLowCmd.hpp"

#include "utility/input/LimbID.hpp"

namespace module::actuation {

    using extension::Configuration;
    using message::actuation::ServoCommand;
    using message::booster::BoosterLowCmd;
    using utility::input::LimbID;
    using ServosTask = message::actuation::Servos;

    namespace {

        using ServoMap = std::map<uint32_t, ServoCommand>;

        template <typename Sequence>
        using Frame = typename decltype(Sequence::frames)::value_type;

        // The Director owns each limb as a unit, even for a single-axis request.
        template <typename S, LimbID::Value ID>
        struct Limb {
            using Sequence = S;
            using Type     = Frame<Sequence>;

            static auto targets(const ServoMap& commands) {
                static const auto ids = LimbID::servos_for_limb(ID);
                auto target           = std::make_unique<Type>();
                for (const auto& id : ids) {
                    if (auto it = commands.find(id.value); it != commands.end()) {
                        target->servos.insert(*it);
                    }
                }
                return target;
            }
        };

        // An untimed command holds the limb until the requester replaces or releases it.
        std::optional<NUClear::clock::time_point> completion_time(const ServoMap& commands) {
            auto finish = NUClear::clock::time_point::min();
            for (const auto& [id, command] : commands) {
                if (command.done_type != ServoCommand::DoneType::TIME) {
                    return std::nullopt;
                }
                finish = std::max(finish, command.time);
            }
            return finish;
        }

    }  // namespace

    template <typename Limb>
    void Servos::add_servo_provider() {
        using TaskType = typename Limb::Type;
        add_sequence_provider<typename Limb::Sequence>();

        on<Provide<TaskType>, Sync<TaskType>, Priority::HIGH>().then(
            [this](const TaskType& task, const RunReason& reason) {
                if (reason == RunReason::SUBTASK_DONE) {
                    emit<Task>(std::make_unique<Done>());
                    return;
                }

                auto target       = Limb::targets(task.servos);
                const auto finish = completion_time(target->servos);
                emit(std::move(target));

                if (!finish) {
                    return;
                }
                if (*finish > NUClear::clock::now()) {
                    emit<Task>(std::make_unique<Wait>(*finish));
                }
                else {
                    emit<Task>(std::make_unique<Done>());
                }
            });

        // Clear the platform's cached target when the Director releases the limb.
        on<Stop<TaskType>, Sync<TaskType>, Priority::HIGH>().then([this] { emit(std::make_unique<TaskType>()); });
    }

    template <typename Sequence, typename... Limbs>
    void Servos::add_group_provider() {
        using Group = Frame<Sequence>;
        add_sequence_provider<Sequence>();

        on<Provide<Group>, Needs<typename Limbs::Type>..., Priority::HIGH>().then(
            [this](const Group& group, const RunReason& reason, const Uses<typename Limbs::Type>&... limbs) {
                if (reason == RunReason::SUBTASK_DONE) {
                    if (((limbs.run_state == RunState::NO_TASK || limbs.done) && ...)) {
                        emit<Task>(std::make_unique<Done>());
                    }
                    else {
                        emit<Task>(std::make_unique<Continue>());
                    }
                    return;
                }

                bool sent = false;
                auto send = [this, &sent](auto target) {
                    if (!target->servos.empty()) {
                        emit<Task>(std::move(target));
                        sent = true;
                    }
                };
                (send(Limbs::targets(group.servos)), ...);
                if (!sent) {
                    emit<Task>(std::make_unique<Done>());
                }
            });
    }

    template <typename Sequence>
    void Servos::add_sequence_provider() {
        using TaskType = Frame<Sequence>;
        on<Provide<Sequence>, Needs<TaskType>, Sync<Sequence>, Priority::HIGH>().then(
            [this, next = std::make_shared<std::size_t>(0)](const Sequence& sequence, const RunReason& reason) {
                if (reason == RunReason::NEW_TASK) {
                    *next = 0;
                }
                else if (reason != RunReason::SUBTASK_DONE) {
                    emit<Task>(std::make_unique<Continue>());
                    return;
                }

                if (*next >= sequence.frames.size()) {
                    emit<Task>(std::make_unique<Done>());
                }
                else {
                    emit<Task>(std::make_unique<TaskType>(sequence.frames[*next]));
                    ++(*next);
                }
            });
    }

    Servos::Servos(std::unique_ptr<NUClear::Environment> environment) : BehaviourReactor(std::move(environment)) {

        on<Configuration>("Servos.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();
        });

        namespace actuation = message::actuation;
        using Head          = Limb<actuation::HeadSequence, LimbID::HEAD>;
        using LeftArm       = Limb<actuation::LeftArmSequence, LimbID::LEFT_ARM>;
        using RightArm      = Limb<actuation::RightArmSequence, LimbID::RIGHT_ARM>;
        using LeftLeg       = Limb<actuation::LeftLegSequence, LimbID::LEFT_LEG>;
        using RightLeg      = Limb<actuation::RightLegSequence, LimbID::RIGHT_LEG>;

        add_servo_provider<Head>();
        add_servo_provider<LeftArm>();
        add_servo_provider<RightArm>();
        add_servo_provider<LeftLeg>();
        add_servo_provider<RightLeg>();

        add_group_provider<actuation::ArmsSequence, LeftArm, RightArm>();
        add_group_provider<actuation::LegsSequence, LeftLeg, RightLeg>();
        add_group_provider<actuation::LimbsSequence, LeftArm, RightArm, LeftLeg, RightLeg>();
        add_group_provider<actuation::UpperBodySequence, Head, LeftArm, RightArm>();
        add_group_provider<actuation::BodySequence, Head, LeftArm, RightArm, LeftLeg, RightLeg>();

        on<Provide<ServosTask>, Priority::HIGH>().then(
            [this](const ServosTask& servos) { emit(std::make_unique<BoosterLowCmd>(servos.command)); });
    }

}  // namespace module::actuation
