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

#ifndef UTILITY_SUPPORT_YAML_ENVIRONMENT_HPP
#define UTILITY_SUPPORT_YAML_ENVIRONMENT_HPP

#include <functional>
#include <optional>
#include <string>
#include <yaml-cpp/yaml.h>

namespace utility::support {

    /// @brief Looks up an environment variable, or std::nullopt if it is unset
    using EnvironmentLookup = std::function<std::optional<std::string>(const std::string&)>;

    /// @brief Looks up a variable in this process's environment
    /// @param name The variable's name
    /// @return Its value, or std::nullopt if it is unset
    [[nodiscard]] std::optional<std::string> process_environment(const std::string& name);

    /// @brief Replaces every scalar in a YAML tree that is exactly `${NAME}` or `${NAME:-default}` with the value of
    /// the environment variable NAME, or with `default` when NAME is unset. Only whole values are replaced, so
    /// `${NAME}` inside a longer string is left as it is. Inside a flow sequence or map (`[...]`, `{...}`) the reference
    /// must be quoted, as `{` would otherwise start a flow map.
    /// @param node The tree to change in place
    /// @param lookup Finds a variable's value; this process's environment unless given
    /// @throws std::runtime_error if a variable is unset and has no default
    void substitute_environment(YAML::Node node, const EnvironmentLookup& lookup = process_environment);

}  // namespace utility::support

#endif  // UTILITY_SUPPORT_YAML_ENVIRONMENT_HPP
