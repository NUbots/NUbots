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

#include <catch2/catch_test_macros.hpp>
#include <map>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

#include "utility/support/yaml_environment.hpp"

using utility::support::substitute_environment;

namespace {
    /// A fake environment holding only the given variables
    utility::support::EnvironmentLookup environment(const std::map<std::string, std::string>& variables) {
        return [variables](const std::string& name) -> std::optional<std::string> {
            const auto found = variables.find(name);
            return found == variables.end() ? std::nullopt : std::optional<std::string>(found->second);
        };
    }
}  // namespace

SCENARIO("Configuration values can come from environment variables", "[utility][support][yaml_environment]") {
    GIVEN("a config with references at every depth") {
        YAML::Node config = YAML::Load(R"(
            plain: 3
            set: ${CAMERA}
            unset_with_default: ${GROUND_TRUTH:-false}
            empty_default: ${MISSING:-}
            inside_text: prefix ${CAMERA}
            nested:
              list:
                - ${CAMERA}
                - other
              flow: ["${CAMERA}"]
        )");

        WHEN("the variables it needs are set") {
            substitute_environment(config, environment({{"CAMERA", "_segment"}}));

            THEN("whole-value references are replaced") {
                CHECK(config["set"].as<std::string>() == "_segment");
                CHECK(config["nested"]["list"][0].as<std::string>() == "_segment");
                CHECK(config["nested"]["flow"][0].as<std::string>() == "_segment");
            }
            THEN("an unset variable takes its default, which converts like any other value") {
                CHECK(config["unset_with_default"].as<bool>() == false);
                CHECK(config["empty_default"].as<std::string>().empty());
            }
            THEN("everything else is left as it is") {
                CHECK(config["plain"].as<int>() == 3);
                CHECK(config["inside_text"].as<std::string>() == "prefix ${CAMERA}");
                CHECK(config["nested"]["list"][1].as<std::string>() == "other");
            }
        }

        WHEN("a variable with no default is unset") {
            THEN("loading fails and names the variable") {
                CHECK_THROWS_AS(substitute_environment(config, environment({})), std::runtime_error);
            }
        }
    }

    GIVEN("a numeric value from the environment") {
        YAML::Node config = YAML::Load("yaw: ${YAW:-0.0}");
        substitute_environment(config, environment({{"YAW", "3.5"}}));
        THEN("it converts to a number") {
            CHECK(config["yaw"].as<double>() == 3.5);
        }
    }
}
