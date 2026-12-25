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
#ifndef UTILITY_VISION_FOURCC
#define UTILITY_VISION_FOURCC

#include <cstdint>
#include <stdexcept>
#include <string>

namespace utility::vision {

    /// @brief Converts a four character code such as "RGBA" into its integer form
    /// @param c The four characters, plus the null terminator
    /// @return The FOURCC code
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays)
    inline constexpr uint32_t fourcc(const char (&c)[5]) {
        return c[3] << 24 | c[2] << 16 | c[1] << 8 | c[0];
    }

    /// @brief Converts a FOURCC code into its four characters
    /// @param v The FOURCC code
    /// @return The four characters
    inline std::string fourcc(const uint32_t& v) {
        return {static_cast<char>((v >> 0) & 0xFF),
                static_cast<char>((v >> 8) & 0xFF),
                static_cast<char>((v >> 16) & 0xFF),
                static_cast<char>((v >> 24) & 0xFF)};
    }

    /**
     * @brief Get the fourcc code describing an image after it has been JPEG compressed
     *
     * Mosaic formats (Bayer and polarised) get their own compressed code so the mosaic can be restored after
     * decompression. All RGB and monochrome formats compress to plain JPEG. This is the inverse of
     * decompressed_fourcc.
     *
     * @param format the fourcc code of the uncompressed image
     * @return the fourcc code of the compressed image
     * @throws std::runtime_error if the format cannot be compressed
     */
    inline constexpr uint32_t compressed_fourcc(const uint32_t& format) {
        switch (format) {
            case fourcc("BGGR"): return fourcc("JPBG");  // Permuted Bayer
            case fourcc("RGGB"): return fourcc("JPRG");  // Permuted Bayer
            case fourcc("GRBG"): return fourcc("JPGR");  // Permuted Bayer
            case fourcc("GBRG"): return fourcc("JPGB");  // Permuted Bayer

            case fourcc("PBG8"): return fourcc("PJBG");  // Polarised Colour
            case fourcc("PRG8"): return fourcc("PJRG");  // Polarised Colour
            case fourcc("PGR8"): return fourcc("PJGR");  // Polarised Colour
            case fourcc("PGB8"): return fourcc("PJGB");  // Polarised Colour

            case fourcc("PY8 "): return fourcc("PJPG");  // Polarised Monochrome

            case fourcc("BGRA"):                         // RGB formats
            case fourcc("BGR8"):                         // RGB formats
            case fourcc("BGR3"):                         // RGB formats
            case fourcc("RGBA"):                         // RGB formats
            case fourcc("RGB8"):                         // RGB formats
            case fourcc("RGB3"):                         // RGB formats
            case fourcc("GRAY"):                         // Monochrome formats
            case fourcc("GREY"):                         // Monochrome formats
            case fourcc("Y8  "):                         // Monochrome formats
            case fourcc("Y16 "): return fourcc("JPEG");  // Monochrome formats

            default: throw std::runtime_error("Unhandled format");
        }
    }

    /**
     * @brief Get the fourcc code describing a JPEG compressed image once it has been decompressed
     *
     * This is the inverse of compressed_fourcc. Plain JPEG maps back to JPEG, as whether it decodes to colour or
     * greyscale can only be known from the JPEG data itself.
     *
     * @param format the fourcc code of the compressed image
     * @return the fourcc code of the decompressed image
     * @throws std::runtime_error if the format is not a compressed format
     */
    inline constexpr uint32_t decompressed_fourcc(const uint32_t& format) {
        switch (format) {
            case fourcc("JPBG"): return fourcc("BGGR");  // Permuted Bayer
            case fourcc("JPRG"): return fourcc("RGGB");  // Permuted Bayer
            case fourcc("JPGR"): return fourcc("GRBG");  // Permuted Bayer
            case fourcc("JPGB"): return fourcc("GBRG");  // Permuted Bayer

            case fourcc("PJBG"): return fourcc("PBG8");  // Polarised Colour
            case fourcc("PJRG"): return fourcc("PRG8");  // Polarised Colour
            case fourcc("PJGR"): return fourcc("PGR8");  // Polarised Colour
            case fourcc("PJGB"): return fourcc("PGB8");  // Polarised Colour

            case fourcc("PJPG"): return fourcc("PY8 ");  // Polarised Monochrome

            case fourcc("JPEG"): return fourcc("JPEG");  // Could be either grey or colour jpeg, work out later

            default: throw std::runtime_error("Unhandled format");
        }
    }

    /// @brief Map a ROS sensor_msgs/Image encoding string to a FOURCC code, or 0 if unsupported.
    inline uint32_t ros_encoding_to_fourcc(const std::string& enc) {
        // clang-format off
        if (enc == "rgb8")         return fourcc("RGB3");
        if (enc == "bgr8")         return fourcc("BGR3");
        if (enc == "mono8")        return fourcc("GREY");
        if (enc == "bayer_bggr8")  return fourcc("BGGR");
        if (enc == "bayer_grbg8")  return fourcc("GRBG");
        if (enc == "bayer_rggb8")  return fourcc("RGGB");
        if (enc == "bayer_gbrg8")  return fourcc("GBRG");
        if (enc == "nv12")         return fourcc("NV12");
        // clang-format on
        return 0;
    }

}  // namespace utility::vision

#endif  // UTILITY_VISION_FOURCC
