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
#include "Servos.hpp"

#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <nuclear>
#include <vector>

#include "Director.hpp"
#include "TestBase.hpp"

#include "message/actuation/Limbs.hpp"
#include "message/actuation/Servos.hpp"

#include "utility/input/ServoID.hpp"

namespace {
    using message::actuation::Head;
    using message::actuation::HeadSequence;
    using message::actuation::LeftArm;
    using message::actuation::ServoCommand;
    using message::actuation::UpperBody;
    using message::actuation::UpperBodySequence;
    using message::booster::BoosterLowCmd;
    using utility::input::ServoID;

    struct Trace {
        std::vector<Head> heads;
        std::vector<LeftArm> arms;
        std::vector<BoosterLowCmd> packets;
    };

    struct Handover : public TestBase<Handover, 6> {
        Handover(std::unique_ptr<NUClear::Environment> env, Trace& trace) : TestBase(std::move(env)) {
            on<Trigger<Head>>().then([&trace](const Head& head) { trace.heads.push_back(head); });
            on<Trigger<LeftArm>>().then([&trace](const LeftArm& arm) { trace.arms.push_back(arm); });
            on<Trigger<BoosterLowCmd>>().then([&trace](const BoosterLowCmd& cmd) { trace.packets.push_back(cmd); });

            on<Trigger<Step<1>>>().then([this] {
                auto head                                = std::make_unique<Head>();
                head->servos[ServoID::HEAD_YAW].position = 0.25F;
                emit<Task>(std::move(head), 1);

                auto packet                   = std::make_unique<message::actuation::Servos>();
                packet->command.use_head_task = true;
                packet->command.motor_cmd.resize(22);
                emit<Task>(std::move(packet));
            });
            on<Trigger<Step<2>>>().then([this] {
                auto group                                   = std::make_unique<UpperBody>();
                group->servos[ServoID::HEAD_PITCH].position  = 0.5F;
                group->servos[ServoID::L_ELBOW_YAW].position = 0.125F;
                group->servos[ServoID::L_KNEE].position      = 1.0F;
                emit<Task>(std::move(group), 2);
            });
            on<Trigger<Step<3>>>().then([this] { emit<Task>(std::unique_ptr<UpperBody>()); });
            on<Trigger<Step<4>>>().then([this] {
                emit<Task>(std::unique_ptr<Head>());
                emit<Task>(std::unique_ptr<message::actuation::Servos>());
            });
            on<Trigger<Step<5>>>().then([this] {
                auto sequence = std::make_unique<HeadSequence>();
                for (float yaw : {-0.25F, -0.5F}) {
                    auto& command     = sequence->frames.emplace_back().servos[ServoID::HEAD_YAW];
                    command.position  = yaw;
                    command.done_type = ServoCommand::DoneType::TIME;
                    command.time      = NUClear::clock::now();
                }
                emit<Task>(std::move(sequence));
            });
            on<Trigger<Step<6>>>().then([this] { emit<Task>(std::make_unique<HeadSequence>()); });
        }
    };

    struct TimedSequence : public TestBase<TimedSequence, 4> {
        using TimeTravel = NUClear::message::TimeTravel;
        using Time       = NUClear::clock::time_point;

        TimedSequence(std::unique_ptr<NUClear::Environment> env, std::vector<Time>& starts)
            : TestBase(std::move(env), false) {
            using namespace std::chrono_literals;
            on<Trigger<Head>>().then([this, &starts](const Head& head) {
                if (!head.servos.empty()) {
                    starts.push_back(NUClear::clock::now());
                    if (starts.size() == 2) {
                        powerplant.shutdown();
                    }
                }
            });
            on<Trigger<Step<1>>>().then([this] {
                emit(std::make_unique<TimeTravel>(Time{}, 0.0, TimeTravel::Action::RELATIVE));
                auto sequence = std::make_unique<UpperBodySequence>();
                auto& frame   = sequence->frames.emplace_back();
                auto set_time = [&frame](ServoID::Value id, Time time) {
                    frame.servos[id].done_type = ServoCommand::DoneType::TIME;
                    frame.servos[id].time      = time;
                };
                set_time(ServoID::HEAD_YAW, Time{} + 100ms);
                set_time(ServoID::L_ELBOW_YAW, Time{} + 200ms);
                set_time(ServoID::HEAD_PITCH, Time{} + 300ms);
                sequence->frames.emplace_back().servos[ServoID::HEAD_YAW].position = 0.5F;
                emit<Task>(std::move(sequence));
            });
            on<Trigger<Step<2>>>().then([this] { advance(); });
            on<Trigger<Step<3>>>().then([this] { advance(); });
            on<Trigger<Step<4>>>().then([this] { advance(); });
        }

        void advance() {
            emit(std::make_unique<TimeTravel>(NUClear::clock::now() + std::chrono::milliseconds(100),
                                              0.0,
                                              TimeTravel::Action::ABSOLUTE));
        }
    };
}  // namespace

TEST_CASE("Limb requests hand over to groups and release after a sequence", "[servos]") {
    Trace trace;
    NUClear::Configuration config;
    config.default_pool_concurrency = 1;
    NUClear::PowerPlant plant(config);
    plant.install<module::extension::Director>();
    plant.install<module::actuation::Servos>();
    plant.install<Handover>(trace);
    plant.start();

    REQUIRE(trace.packets.size() == 1);
    CHECK(trace.packets.front().use_head_task);
    CHECK(trace.packets.front().motor_cmd.size() == 22);
    REQUIRE(trace.arms.size() == 2);
    REQUIRE(trace.arms.front().servos.size() == 1);
    CHECK(trace.arms.front().servos.at(ServoID::L_ELBOW_YAW).position == 0.125F);
    CHECK(trace.arms.back().servos.empty());

    REQUIRE(trace.heads.size() == 7);
    CHECK(trace.heads[0].servos.at(ServoID::HEAD_YAW).position == 0.25F);
    REQUIRE(trace.heads[1].servos.size() == 1);
    CHECK(trace.heads[1].servos.at(ServoID::HEAD_PITCH).position == 0.5F);
    CHECK(trace.heads[2].servos.at(ServoID::HEAD_YAW).position == 0.25F);
    CHECK(trace.heads[3].servos.empty());
    CHECK(trace.heads[4].servos.at(ServoID::HEAD_YAW).position == -0.25F);
    CHECK(trace.heads[5].servos.at(ServoID::HEAD_YAW).position == -0.5F);
    CHECK(trace.heads[6].servos.empty());
}

TEST_CASE("A group sequence waits for the last joint across all active limbs", "[servos]") {
    std::vector<NUClear::clock::time_point> starts;
    NUClear::Configuration config;
    config.default_pool_concurrency = 1;
    NUClear::PowerPlant plant(config);
    plant.install<NUClear::extension::ChronoController>();
    plant.install<module::extension::Director>();
    plant.install<module::actuation::Servos>();
    plant.install<TimedSequence>(starts);
    plant.start();

    REQUIRE(starts.size() == 2);
    CHECK(starts[1] - starts[0] == std::chrono::milliseconds(300));
}
