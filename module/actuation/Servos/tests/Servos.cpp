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
#include <nuclear>
#include <string>
#include <vector>

#include "Director.hpp"
#include "TestBase.hpp"

#include "message/actuation/Servos.hpp"
#include "message/booster/BoosterLowCmd.hpp"
#include "message/booster/BoosterMode.hpp"

namespace {

    using message::booster::BoosterLowCmd;
    using message::booster::BoosterMode;
    using message::booster::K1Mode;
    using ServosTask = message::actuation::Servos;

    /// Two skills that need the servos, as the walk and a kick do
    struct Low {};
    struct High {};

    std::vector<std::string> events;

    class TestReactor : public TestBase<TestReactor, 7> {
    public:
        explicit TestReactor(std::unique_ptr<NUClear::Environment> environment) : TestBase(std::move(environment)) {

            on<Provide<Low>, Needs<ServosTask>>().then([this] {
                events.emplace_back("low runs");
                emit<Task>(std::make_unique<ServosTask>());
            });
            on<Provide<High>, Needs<ServosTask>>().then([this] {
                events.emplace_back("high runs");
                emit<Task>(std::make_unique<ServosTask>());
            });

            on<Trigger<BoosterLowCmd>>().then([] { events.emplace_back("command"); });
            on<Trigger<BoosterMode>>().then(
                [](const BoosterMode& mode) { events.emplace_back("ask for " + std::string(mode.mode)); });

            on<Trigger<Step<1>>>().then([this] {
                events.emplace_back("1: mode not known");
                emit<Task>(std::make_unique<Low>(), 1);
            });
            on<Trigger<Step<2>>>().then([this] {
                events.emplace_back("2: asked again straight away");
                emit<Task>(std::make_unique<Low>(), 1);
            });
            on<Trigger<Step<3>>>().then([this] { emit(std::make_unique<K1Mode>(K1Mode::CUSTOM)); });
            on<Trigger<Step<4>>>().then([this] {
                events.emplace_back("4: in CUSTOM");
                emit<Task>(std::make_unique<Low>(), 1);
            });
            on<Trigger<Step<5>>>().then([this] {
                events.emplace_back("5: higher priority");
                emit<Task>(std::make_unique<High>(), 2);
            });
            on<Trigger<Step<6>>>().then([this] {
                events.emplace_back("6: low cannot run");
                emit<Task>(std::make_unique<Low>(), 1);
            });
            on<Trigger<Step<7>>>().then([this] {
                events.emplace_back("7: high gone");
                emit<Task>(std::unique_ptr<High>(nullptr));
            });
        }
    };

}  // namespace

TEST_CASE("The servos ask for CUSTOM mode and go to one skill at a time", "[actuation][Servos]") {
    NUClear::Configuration config;
    config.default_pool_concurrency = 1;
    NUClear::PowerPlant powerplant(config);
    powerplant.install<module::extension::Director>();
    powerplant.install<module::actuation::Servos>();
    powerplant.install<TestReactor>();
    powerplant.start();

    const std::vector<std::string> expected = {
        "1: mode not known",
        "low runs",
        "command",
        "ask for CUSTOM",
        "2: asked again straight away",
        "low runs",
        "command",
        "4: in CUSTOM",
        "low runs",
        "command",
        "5: higher priority",
        "high runs",
        "command",
        "6: low cannot run",
        "7: high gone",
        "low runs",
        "command",
    };
    REQUIRE(events == expected);
}
