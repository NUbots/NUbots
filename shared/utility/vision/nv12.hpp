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
#ifndef UTILITY_VISION_NV12_HPP
#define UTILITY_VISION_NV12_HPP

#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

// Header only, so the utility library doesn't need to link OpenCV. Modules that include this must link OpenCV.
namespace utility::vision {

    /**
     * The number of bytes in an NV12 image: a full resolution Y plane followed by a half resolution interleaved UV
     * plane.
     *
     * @param width  Image width in pixels
     * @param height Image height in pixels
     *
     * @return The size of the image in bytes
     */
    inline std::size_t nv12_size(const uint32_t width, const uint32_t height) {
        return static_cast<std::size_t>(width) * height * 3 / 2;
    }

    /**
     * Convert an NV12 image to packed 8 bit RGB (fourcc RGB3).
     *
     * @param nv12   The NV12 pixels, at least nv12_size(width, height) bytes
     * @param width  Image width in pixels
     * @param height Image height in pixels
     *
     * @return The RGB pixels, width * height * 3 bytes
     *
     * @throws std::invalid_argument if nv12 is too small for the given dimensions
     */
    inline std::vector<uint8_t> nv12_to_rgb(const std::vector<uint8_t>& nv12,
                                            const uint32_t width,
                                            const uint32_t height) {
        if (nv12.size() < nv12_size(width, height)) {
            throw std::invalid_argument("NV12 buffer is smaller than its dimensions require");
        }

        // Size the output first and point a Mat at it, so cvtColor writes the pixels straight into the vector
        std::vector<uint8_t> rgb(static_cast<std::size_t>(width) * height * 3);
        // cv::Mat has no const constructor, but cvtColor only reads its source
        const cv::Mat src(static_cast<int>(height * 3 / 2),
                          static_cast<int>(width),
                          CV_8UC1,
                          const_cast<uint8_t*>(nv12.data()));
        cv::Mat dst(static_cast<int>(height), static_cast<int>(width), CV_8UC3, rgb.data());
        cv::cvtColor(src, dst, cv::COLOR_YUV2RGB_NV12);
        return rgb;
    }

}  // namespace utility::vision

#endif  // UTILITY_VISION_NV12_HPP
