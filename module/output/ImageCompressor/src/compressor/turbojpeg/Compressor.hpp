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
#ifndef MODULE_OUTPUT_IMAGECOMPRESSOR_COMPRESSOR_TURBOJPEG_COMPRESSOR_HPP
#define MODULE_OUTPUT_IMAGECOMPRESSOR_COMPRESSOR_TURBOJPEG_COMPRESSOR_HPP

#include "../Compressor.hpp"

#include "utility/vision/mosaic.hpp"

namespace module::output::compressor::turbojpeg {

    class Compressor : public compressor::Compressor {
    public:
        /// @brief Creates a compressor for images with the given dimensions and format
        /// @param quality The JPEG quality to compress with, from 0 to 100
        /// @param width Width of the images in pixels
        /// @param height Height of the images in pixels
        /// @param format FOURCC code of the raw images
        Compressor(const int& quality, const uint32_t& width, const uint32_t& height, const uint32_t& format);
        /// @brief Compresses an image into a JPEG
        /// @param data The raw image data
        /// @return The JPEG image data
        std::vector<uint8_t> compress(const std::vector<uint8_t>& data) override;

    private:
        /// @brief The JPEG quality to compress with
        int quality = 0;
        /// @brief The image width
        uint32_t width = 0;
        /// @brief The image height
        uint32_t height = 0;
        /// @brief The image format
        uint32_t format = 0;
        /// @brief The mosaic permutation table if this is a mosaic pattern
        utility::vision::Mosaic mosaic;
    };

}  // namespace module::output::compressor::turbojpeg

#endif  // MODULE_OUTPUT_IMAGECOMPRESSOR_COMPRESSOR_TURBOJPEG_COMPRESSOR_HPP
