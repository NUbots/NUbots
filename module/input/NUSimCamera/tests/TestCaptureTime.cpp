/*
 * MIT License
 *
 * Copyright (c) 2015 NUbots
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
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdint>
#include <cstring>

#include "CaptureTime.hpp"

TEST_CASE("NUSim image time comes from the scene snapshot when available", "[NUSimCamera]") {
    using namespace std::chrono_literals;
    using module::input::nusim::capture_time;

    const NUClear::clock::time_point received(42s);
    std::array<uint8_t, sizeof(int64_t)> trailer{};
    CHECK(capture_time({}, received, 1s) == received);
    CHECK(capture_time(trailer, received, 1s) == received);

    const int64_t stamp_ns = 41'900'000'000;
    std::memcpy(trailer.data(), &stamp_ns, sizeof(stamp_ns));
    CHECK(capture_time(trailer, received, 1s) == received - 100ms);
    CHECK(capture_time(trailer, received + 2s, 1s) == received + 2s);
    CHECK(capture_time(trailer, received, 50ms) == received);
}
