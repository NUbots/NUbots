/*
 * MIT License
 *
 * Copyright (c) 2017 NUbots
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
#ifndef UTILITY_VISION_VISION_HPP
#define UTILITY_VISION_VISION_HPP

#include <Eigen/Core>
#include <fmt/format.h>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "message/input/Image.hpp"

namespace utility::vision {

    /// @brief Colour class of a pixel, used by vision classification
    struct Colour {
        /// @brief The possible colour classes
        enum Value : char {
            // Main classifications
            UNCLASSIFIED = 'u',
            WHITE        = 'w',
            GREEN        = 'g',
            ORANGE       = 'o',
            YELLOW       = 'y',
            CYAN         = 'c',
            MAGENTA      = 'm',

            // Ambiguous Classifications
            WHITE_GREEN = 'f'
        };
        /// @brief The colour class
        Value value{Value::UNCLASSIFIED};

        // Constructors
        Colour() = default;
        /// @brief Creates a colour from its underlying value
        /// @param value The value
        Colour(int const& value) : value(static_cast<Value>(value)) {}
        /// @brief Creates a colour from its underlying value
        /// @param value The value
        Colour(uint8_t const& value) : value(static_cast<Value>(value)) {}
        /// @brief Creates a colour from its underlying value
        /// @param value The value
        Colour(uint32_t const& value) : value(static_cast<Value>(value)) {}
        /// @brief Creates a colour from its underlying value
        /// @param value The value
        Colour(char const& value) : value(static_cast<Value>(value)) {}
        /// @brief Creates a colour
        /// @param value The value
        Colour(Value const& value) : value(value) {}
        /// @brief Creates a colour from its name
        /// @param str The name
        Colour(std::string const& str) {
            // clang-format off
            if      (str == "UNCLASSIFIED") { value = Value::UNCLASSIFIED; }
            else if (str == "WHITE")        { value = Value::WHITE; }
            else if (str == "GREEN")        { value = Value::GREEN; }
            else if (str == "ORANGE")       { value = Value::ORANGE; }
            else if (str == "YELLOW")       { value = Value::YELLOW; }
            else if (str == "CYAN")         { value = Value::CYAN; }
            else if (str == "MAGENTA")      { value = Value::MAGENTA; }
            else if (str == "WHITE_GREEN")  { value = Value::WHITE_GREEN; }
            else {
                throw std::runtime_error("String " + str + " did not match any enum for Colour");
            }
            // clang-format on
        }


        // Operators
        /// @brief Checks if this colour is less than another
        /// @param other The colour to compare with
        /// @return True if this colour is less than other
        bool operator<(Colour const& other) const {
            return value < other.value;
        }
        /// @brief Checks if this colour is greater than another
        /// @param other The colour to compare with
        /// @return True if this colour is greater than other
        bool operator>(Colour const& other) const {
            return value > other.value;
        }
        /// @brief Checks if this colour is less than or equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is less than or equal to other
        bool operator<=(Colour const& other) const {
            return value <= other.value;
        }
        /// @brief Checks if this colour is greater than or equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is greater than or equal to other
        bool operator>=(Colour const& other) const {
            return value >= other.value;
        }
        /// @brief Checks if this colour is equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is equal to other
        bool operator==(Colour const& other) const {
            return value == other.value;
        }
        /// @brief Checks if this colour is not equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is not equal to other
        bool operator!=(Colour const& other) const {
            return value != other.value;
        }
        /// @brief Checks if this colour is less than another
        /// @param other The colour to compare with
        /// @return True if this colour is less than other
        bool operator<(Colour::Value const& other) const {
            return value < other;
        }
        /// @brief Checks if this colour is greater than another
        /// @param other The colour to compare with
        /// @return True if this colour is greater than other
        bool operator>(Colour::Value const& other) const {
            return value > other;
        }
        /// @brief Checks if this colour is less than or equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is less than or equal to other
        bool operator<=(Colour::Value const& other) const {
            return value <= other;
        }
        /// @brief Checks if this colour is greater than or equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is greater than or equal to other
        bool operator>=(Colour::Value const& other) const {
            return value >= other;
        }
        /// @brief Checks if this colour is equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is equal to other
        bool operator==(Colour::Value const& other) const {
            return value == other;
        }
        /// @brief Checks if this colour is not equal to another
        /// @param other The colour to compare with
        /// @return True if this colour is not equal to other
        bool operator!=(Colour::Value const& other) const {
            return value != other;
        }

        // Conversions
        /// @brief Converts to the enum value
        /// @return The value
        operator Value() const {
            return value;
        }
        /// @brief Converts to int
        /// @return The value
        operator int() const {
            return value;
        }
        /// @brief Converts to uint8_t
        /// @return The value
        operator uint8_t() const {
            return value;
        }
        /// @brief Converts to uint32_t
        /// @return The value
        operator uint32_t() const {
            return value;
        }

        /// @brief Gets the name of the colour
        /// @return The name
        operator std::string() const {
            switch (value) {
                case Value::UNCLASSIFIED: return "UNCLASSIFIED";
                case Value::WHITE: return "WHITE";
                case Value::GREEN: return "GREEN";
                case Value::ORANGE: return "ORANGE";
                case Value::YELLOW: return "YELLOW";
                case Value::CYAN: return "CYAN";
                case Value::MAGENTA: return "MAGENTA";
                case Value::WHITE_GREEN: return "WHITE_GREEN";
                default:
                    throw std::runtime_error("enum Colour's value is corrupt, unknown value stored"
                                             + std::to_string(static_cast<uint8_t>(value)));
            }
        }

        /// @brief Converts to char
        /// @return The value
        operator char() const {
            return static_cast<char>(value);
        }
    };

    /// @brief A pixel, which can be read as packed RGBA or as its separate components
    struct Pixel {
        Pixel() = default;
        /// @brief Creates a pixel from packed RGBA
        /// @param rgba The packed pixel
        Pixel(uint32_t rgba) : rgba(rgba) {}
        /// @brief Creates a pixel from its components
        /// @param r Red, or Y for YCbCr images
        /// @param g Green, or Cb
        /// @param b Blue, or Cr
        /// @param a Alpha
        Pixel(uint8_t r, uint8_t g, uint8_t b, uint8_t a) : components({{r}, {g}, {b}, a}) {}
        /// @brief Creates a pixel from its colour components, with zero alpha
        /// @param r Red, or Y for YCbCr images
        /// @param g Green, or Cb
        /// @param b Blue, or Cr
        Pixel(uint8_t r, uint8_t g, uint8_t b) : components({{r}, {g}, {b}, 0}) {}
        /// @brief Copies a pixel
        /// @param pixel The pixel to copy
        Pixel(const Pixel& pixel) : rgba(pixel.rgba) {}

        union {
            struct {
                union {
                    uint8_t r;
                    uint8_t y;
                };
                union {
                    uint8_t g;
                    uint8_t u;
                    uint8_t cb;
                };
                union {
                    uint8_t b;
                    uint8_t v;
                    uint8_t cr;
                };

                uint8_t a;
            } components;

            uint32_t rgba = 0;
        };
    };

    /// @brief FOURCC codes of the image formats we use
    enum FOURCC : uint32_t {
        GREY    = 0x59455247,
        Y12     = 0x20323159,
        Y16     = 0x20363159,
        GRBG    = 0x47425247,
        RGGB    = 0x42474752,
        GBRG    = 0x47524247,
        BGGR    = 0x52474742,
        GR12    = 0x32315247,
        RG12    = 0x32314752,
        GB12    = 0x32314247,
        BG12    = 0x32314742,
        GR16    = 0x36315247,
        RG16    = 0x36314752,
        GB16    = 0x36314247,
        BG16    = 0x36314742,
        Y411    = 0x31313459,
        UYVY    = 0x59565955,
        YUYV    = 0x56595559,
        YM24    = 0x34324d59,
        RGB3    = 0x33424752,
        BGR3    = 0x33524742,
        JPEG    = 0x4745504a,
        UNKNOWN = 0
    };

    /// @brief Colour of a pixel in a Bayer mosaic
    enum class BayerPixelType {
        R,   // Its red
        GR,  // Green on red row
        GB,  // Green on blue row
        B    // Its blue
    };

    // Implemented from http://www.ipol.im/pub/art/2011/g_mhcd/
    // Malvar-He-Cutler Linear Image Demosaicking
    // Bayer interpolators
    // These are masks, not matrices.
    // Green pixels at both blue and red locations.
    /// @brief Right shift that normalises the results of the demosaicking masks, whose weights sum to 2^6
    constexpr int8_t BAYER_SCALE = 6;
    // clang-format off
    /// @brief Mask for green at red and blue locations
    constexpr int8_t GREEN_AXIAL_ARR[25] = { 0,  0, -8,  0,  0,
                                             0,  0, 16,  0,  0,
                                            -8, 16, 32, 16, -8,
                                             0,  0, 16,  0,  0,
                                             0,  0, -8,  0,  0};
    // clang-format on

    /// @brief GREEN_AXIAL_ARR as a matrix
    const Eigen::Matrix<int8_t, 5, 5> GREEN_AXIAL =
        Eigen::Map<const Eigen::Matrix<int8_t, 5, 5>>(GREEN_AXIAL_ARR, 5, 5);

    // Red at blue locations and blue at red locations
    // clang-format off
    /// @brief Mask for red at blue locations, and blue at red locations
    constexpr int8_t RED_AT_BLUE_ARR[25] = {  0,  0, -12,  0,   0,
                                              0, 16,   0, 16,   0,
                                            -12,  0,  48,  0, -12,
                                              0, 16,   0, 16,   0,
                                              0,  0, -12,  0,   0};
    // clang-format on

    /// @brief RED_AT_BLUE_ARR as a matrix
    const Eigen::Matrix<int8_t, 5, 5> RED_AT_BLUE =
        Eigen::Map<const Eigen::Matrix<int8_t, 5, 5>>(RED_AT_BLUE_ARR, 5, 5);

    // Red at green locations and blue at green locations, on red rows
    // Red at green locations and blue at green locations, on blue rows are the transpose of this mask.

    // clang-format off
    /// @brief Mask for red at green locations and blue at green locations on red rows. On blue rows they use its transpose
    constexpr int8_t RED_AT_GREEN_ARR[25] = { 0,  0,  4,  0,  0,
                                              0, -8,  0, -8,  0,
                                             -8, 32, 40, 32, -8,
                                              0, -8,  0, -8,  0,
                                              0,  0,  4,  0,  0};
    // clang-format on
    /// @brief RED_AT_GREEN_ARR as a matrix
    const Eigen::Matrix<int8_t, 5, 5> RED_AT_GREEN =
        Eigen::Map<const Eigen::Matrix<int8_t, 5, 5>>(RED_AT_GREEN_ARR, 5, 5);

    /// @brief Saves an image as a PPM or PGM file
    /// @param file The file to write
    /// @param image The image to save
    void save_image(const std::string& file, const message::input::Image& image);

    /// @brief Loads a PPM or PGM image
    /// @param file The file to read
    /// @param image Set to the loaded image
    template <typename T>
    inline void load_image(const std::string& file, T& image) {
        std::ifstream ifs(file, std::ios::in | std::ios::binary);
        std::string magic_number;
        std::string width;
        std::string height;
        std::string max_val;
        uint8_t bytes_per_pixel = 0;
        bool RGB                = false;
        ifs >> magic_number;

        if (magic_number == "P6") {
            RGB = true;
        }

        else if (magic_number == "P5") {
            RGB = false;
        }

        else {
            throw std::runtime_error("Image has incorrect format.");
            return;
        }

        ifs >> width >> height >> max_val;
        image.dimensions.x() = std::stoi(width);
        image.dimensions.y() = std::stoi(height);
        bytes_per_pixel      = ((std::stoi(max_val) > 255) ? 2 : 1) * (RGB ? 3 : 1);

        image.data.resize(image.dimensions.x() * image.dimensions.y() * bytes_per_pixel, 0);

        // Skip data in file until a whitespace character is found.
        while (ifs && !std::isspace(ifs.peek())) {
            ifs.ignore();
        }

        // Skip all whitespace until we find non-whtespace.
        while (ifs && std::isspace(ifs.peek())) {
            ifs.ignore();
        }

        ifs.read(reinterpret_cast<char*>(image.data.data()), image.data.size());

        ifs.close();
    }

    /// @brief Gets the 5x5 patch centred on a pixel, clamped so it stays inside the image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return A view of the patch
    auto get_sub_image(uint x, uint y, uint width, uint height, const std::vector<uint8_t>& data);
    /// @brief Convolves a 5x5 patch with a demosaicking kernel
    /// @param patch The image patch
    /// @param kernel The kernel
    /// @param normalisation The right shift applied to the result, treated as 1 if 0
    /// @return The result, clamped to [0, 255]
    uint8_t conv2d(const Eigen::Matrix<uint8_t, 5, 5>& patch,
                   const Eigen::Matrix<int8_t, 5, 5>& kernel,
                   uint8_t normalisation = BAYER_SCALE);
    /// @brief Demosaics the centre pixel of a 5x5 Bayer patch
    /// @param patch The image patch
    /// @param type Which colour the centre pixel is
    /// @return The RGB pixel
    Pixel get_bayer_pixel(const Eigen::Matrix<uint8_t, 5, 5>& patch, const BayerPixelType& type);
    /// @brief Gets a pixel from an 8-bit greyscale image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, with the grey value in the last component
    Pixel get_grey8_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a GRBG Bayer image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as RGB
    Pixel get_grbg_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from an RGGB Bayer image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as RGB
    Pixel get_rggb_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a GBRG Bayer image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as RGB
    Pixel get_gbrg_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a BGGR Bayer image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as RGB
    Pixel get_bggr_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a 16-bit greyscale image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, with the high byte in the second component and the low byte in the third
    Pixel get_grey16_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from an RGB image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as RGB
    Pixel get_rgb3_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a packed YUV image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as YUV
    Pixel get_yuv24_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a YUYV image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as YUV
    Pixel get_yuyv_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a UYVY image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as YUV
    Pixel get_uyvy_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from a YUV 4:2:0 image
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @return The pixel, as YUV
    Pixel get_yuv12_pixel(uint x, uint y, int width, int height, const std::vector<uint8_t>& data);
    /// @brief Gets a pixel from an image of any supported format
    /// @param x The pixel column
    /// @param y The pixel row
    /// @param width The image width in pixels
    /// @param height The image height in pixels
    /// @param data The image data
    /// @param fourcc The image format
    /// @return The pixel, in the image's own colour space
    Pixel get_pixel(uint x, uint y, uint width, uint height, const std::vector<uint8_t>& data, const FOURCC& fourcc);


}  // namespace utility::vision

#endif  // UTILITY_VISION_VISION_HPP
