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
#include "utility/skill/policy.hpp"

#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <memory>

#include "message/actuation/ServoTarget.hpp"

#include "utility/actuation/K1Joints.hpp"

namespace utility::skill::test {
    using message::actuation::ServoTarget;
    using message::actuation::ServoTargets;
    using utility::actuation::k1::JOINT_COUNT;
    using utility::actuation::k1::SDK_ORDER;

    SCENARIO("A policy continues from the last servo targets", "[utility][skill][policy]") {
        const auto now = NUClear::clock::now();

        GIVEN("A recent target for every servo") {
            auto targets = std::make_shared<ServoTargets>();
            for (std::size_t id = 0; id < JOINT_COUNT; ++id) {
                targets->targets.push_back(ServoTarget(now, id, static_cast<float>(id), 10.0f, 100.0f, 1.0f));
            }

            THEN("They are given in the SDK's joint order") {
                const auto positions = last_targets(targets, now - std::chrono::milliseconds(100));
                REQUIRE(positions.has_value());
                for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
                    CHECK((*positions)[j] == static_cast<double>(SDK_ORDER[j]));
                }
            }

            WHEN("One of them is old") {
                targets->targets[3].time = now - std::chrono::seconds(1);

                THEN("There is nothing to continue from") {
                    CHECK_FALSE(last_targets(targets, now - std::chrono::milliseconds(100)).has_value());
                }
            }
        }

        GIVEN("No targets") {
            THEN("There is nothing to continue from") {
                CHECK_FALSE(last_targets(nullptr, now).has_value());
            }
        }
    }

    SCENARIO("A joint target is written as a policy's action", "[utility][skill][policy]") {
        CHECK(to_action(0.5, 0.1, 0.2) == 2.0f);
        CHECK(to_action(0.5, 0.1, 0.0) == 0.0f);
    }

}  // namespace utility::skill::test
