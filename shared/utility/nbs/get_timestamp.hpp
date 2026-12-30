/*
 * MIT License
 *
 * Copyright (c) 2021 NUbots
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
#ifndef UTILITY_NBS_GET_TIMESTAMP_HPP
#define UTILITY_NBS_GET_TIMESTAMP_HPP

#include <nuclear>
#include <type_traits>

#include "utility/type_traits/has_timestamp.hpp"

namespace utility::nbs {

    /// @brief Returns the timestamp field of data or, if timestamp does not exist, it returns original, both converted
    /// to uint64_t
    template <typename T>
    std::enable_if_t<!utility::type_traits::has_timestamp<T>::value, uint64_t> get_timestamp(
        const NUClear::clock::time_point& original,
        const T& /*data*/) {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(original.time_since_epoch()).count();
    }

    /// @brief Returns the timestamp field of data, as nanoseconds since the clock's epoch
    /// @param original The time the message was emitted, unused
    /// @param data The message
    /// @return The message's timestamp
    template <typename T>
    std::enable_if_t<utility::type_traits::has_timestamp<T>::value, uint64_t> get_timestamp(
        const NUClear::clock::time_point& /*original*/,
        const T& data) {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(data.timestamp.time_since_epoch()).count();
    }

}  // namespace utility::nbs

#endif  // UTILITY_NBS_GET_TIMESTAMP_HPP
