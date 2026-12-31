/*
 * MIT License
 *
 * Copyright (c) 2020 NUbots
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
#ifndef MODULE_INPUT_NUSIMCAMERA_CAPTURETIME_HPP
#define MODULE_INPUT_NUSIMCAMERA_CAPTURETIME_HPP

#include <chrono>
#include <cstdint>
#include <cstring>
#include <nuclear>
#include <span>

namespace module::input::nusim {

    /// @brief Read the optional Unix nanosecond timestamp following the v2 image pixels.
    /// @param trailer The bytes after the pixels, eight if the writer recorded a capture time
    /// @param received When the reader copied the frame
    /// @param max_skew How far the capture time may be from received before it is distrusted
    /// @return The capture time, or received if there is none or it is too far from received
    inline NUClear::clock::time_point capture_time(std::span<const uint8_t> trailer,
                                                   NUClear::clock::time_point received,
                                                   NUClear::clock::duration max_skew) {
        int64_t stamp_ns = 0;
        if (trailer.size() != sizeof(stamp_ns)) {
            return received;
        }
        // The pixel count need not be a multiple of eight.
        std::memcpy(&stamp_ns, trailer.data(), sizeof(stamp_ns));
        if (stamp_ns <= 0) {
            return received;
        }

        const NUClear::clock::time_point captured{
            std::chrono::duration_cast<NUClear::clock::duration>(std::chrono::nanoseconds(stamp_ns))};
        return std::chrono::abs(captured - received) <= max_skew ? captured : received;
    }

}  // namespace module::input::nusim

#endif  // MODULE_INPUT_NUSIMCAMERA_CAPTURETIME_HPP
