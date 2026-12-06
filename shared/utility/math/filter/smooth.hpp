/*
 * MIT License
 *
 * Copyright (c) 2009 NUbots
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

#ifndef UTILITY_MATH_FILTER_SMOOTH_HPP
#define UTILITY_MATH_FILTER_SMOOTH_HPP

namespace utility::math::filter {

    /**
     * @brief Exponential smoothing (a first-order low pass filter) step.
     *
     * @tparam Scalar   The type of the value being smoothed
     * @param value     The current smoothed value
     * @param new_value The new raw measurement
     * @param alpha     The smoothing factor in [0, 1]; higher values weight the history more heavily
     * @return The updated smoothed value
     */
    template <typename Scalar>
    [[nodiscard]] constexpr Scalar smooth(const Scalar& value, const Scalar& new_value, const Scalar& alpha) {
        return alpha * value + (Scalar(1) - alpha) * new_value;
    }

}  // namespace utility::math::filter

#endif  // UTILITY_MATH_FILTER_SMOOTH_HPP
