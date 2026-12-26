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

#include "yaml_environment.hpp"

#include <cstdlib>
#include <regex>
#include <stdexcept>

namespace utility::support {

    std::optional<std::string> process_environment(const std::string& name) {
        const char* value = std::getenv(name.c_str());
        return value == nullptr ? std::nullopt : std::optional<std::string>(value);
    }

    void substitute_environment(YAML::Node node, const EnvironmentLookup& lookup) {
        if (node.IsMap() || node.IsSequence()) {
            for (auto child : node) {
                substitute_environment(node.IsMap() ? child.second : YAML::Node(child), lookup);
            }
            return;
        }
        if (!node.IsScalar()) {
            return;
        }

        // ${NAME} or ${NAME:-default}, as the whole value
        static const std::regex reference(R"(^\$\{([A-Za-z_][A-Za-z0-9_]*)(:-(.*))?\}$)");
        std::smatch match;
        const std::string text = node.Scalar();
        if (!std::regex_match(text, match, reference)) {
            return;
        }

        const std::string name = match[1].str();
        if (const auto value = lookup(name)) {
            node = *value;
        }
        else if (match[2].matched) {
            node = match[3].str();
        }
        else {
            throw std::runtime_error("The configuration value " + text + " needs the environment variable " + name
                                     + ", which is not set");
        }
    }

}  // namespace utility::support
