/*
 * MIT License
 *
 * Copyright (c) 2023 NUbots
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
#ifndef UTILITY_TYPE_TRAITS_REFLECTION_EXCEPTIONS_HPP
#define UTILITY_TYPE_TRAITS_REFLECTION_EXCEPTIONS_HPP

#include <stdexcept>
#include <string>

namespace utility::reflection {
    /// @brief Thrown when a message's type hash doesn't match any known message type
    struct unknown_message : std::runtime_error {
        /// @brief Creates the exception
        /// @param hash The unknown type hash
        unknown_message(const uint64_t& hash)
            : std::runtime_error("Unknown message type with hash " + std::to_string(hash)){};
    };
}  // namespace utility::reflection

#endif  // UTILITY_TYPE_TRAITS_REFLECTION_EXCEPTIONS_HPP
