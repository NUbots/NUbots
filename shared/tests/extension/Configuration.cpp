/*
 * MIT License
 *
 * Copyright (c) 2024 NUbots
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
#include "extension/Configuration.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Resolve a watched file inside a multi-component role override", "[configuration]") {
    using NUClear::dsl::operation::config_file_under;
    CHECK(config_file_under("bin/k1/robocup/motions/front.yaml", "bin/k1/robocup") == "motions/front.yaml");
    CHECK(config_file_under("bin/k1/robocup2/Walk.yaml", "bin/k1/robocup") == "bin/k1/robocup2/Walk.yaml");
    CHECK(config_file_under("Walk.yaml", "bin/k1/robocup") == "Walk.yaml");
    CHECK(config_file_under("robot1/Walk.yaml", "robot1") == "Walk.yaml");
    CHECK(config_file_under("Walk.yaml", "") == "Walk.yaml");
}
