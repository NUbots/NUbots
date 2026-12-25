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
#ifndef UTILITY_AUDIO_FFT_HPP
#define UTILITY_AUDIO_FFT_HPP

#include <complex>
#include <numbers>
#include <vector>

namespace utility::audio {

    /// @brief In-place radix-2 fast Fourier transform
    /// @tparam Scalar The floating point type of the samples
    /// @param x The samples to transform, replaced by their spectrum. Its size must be a power of two
    template <typename Scalar>
    void fft(std::vector<std::complex<Scalar>>& x) {
        const size_t N = x.size();

        // Bit-reversal permutation
        for (size_t i = 1, j = 0; i < N; i++) {
            size_t bit = N >> 1U;
            for (; (j & bit) != 0; bit >>= 1U) {
                j ^= bit;
            }
            j ^= bit;
            if (i < j) {
                std::swap(x[i], x[j]);
            }
        }

        // Butterfly stages
        for (size_t len = 2; len <= N; len <<= 1U) {
            const Scalar ang = Scalar(-2) * std::numbers::pi_v<Scalar> / static_cast<Scalar>(len);
            const std::complex<Scalar> wlen(std::cos(ang), std::sin(ang));
            for (size_t i = 0; i < N; i += len) {
                std::complex<Scalar> w(1.0f, 0.0f);
                for (size_t j = 0; j < len / 2; j++) {
                    const auto u         = x[i + j];
                    const auto v         = x[i + j + (len / 2)] * w;
                    x[i + j]             = u + v;
                    x[i + j + (len / 2)] = u - v;
                    w *= wlen;
                }
            }
        }
    }
}  // namespace utility::audio

#endif  // UTILITY_AUDIO_FFT_HPP
