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

#include "utility/vision/fourcc.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <stdexcept>

using utility::vision::compressed_fourcc;
using utility::vision::decompressed_fourcc;
using utility::vision::fourcc;

SCENARIO("Mosaic formats survive a compression round trip", "[utility][vision][fourcc]") {
    const auto format = GENERATE(fourcc("BGGR"),
                                 fourcc("RGGB"),
                                 fourcc("GRBG"),
                                 fourcc("GBRG"),
                                 fourcc("PBG8"),
                                 fourcc("PRG8"),
                                 fourcc("PGR8"),
                                 fourcc("PGB8"),
                                 fourcc("PY8 "));

    GIVEN("the mosaic format " + fourcc(format)) {
        WHEN("it is compressed then decompressed") {
            const uint32_t compressed = compressed_fourcc(format);

            THEN("it gets its own compressed code") {
                REQUIRE(compressed != fourcc("JPEG"));
            }
            THEN("it decompresses back to the original format") {
                REQUIRE(decompressed_fourcc(compressed) == format);
            }
        }
    }
}

SCENARIO("Colour and monochrome formats compress to plain JPEG", "[utility][vision][fourcc]") {
    const auto format = GENERATE(fourcc("BGRA"),
                                 fourcc("BGR8"),
                                 fourcc("BGR3"),
                                 fourcc("RGBA"),
                                 fourcc("RGB8"),
                                 fourcc("RGB3"),
                                 fourcc("GRAY"),
                                 fourcc("GREY"),
                                 fourcc("Y8  "),
                                 fourcc("Y16 "));

    GIVEN("the format " + fourcc(format)) {
        THEN("it compresses to JPEG, which decompresses to JPEG to be resolved from the data") {
            REQUIRE(compressed_fourcc(format) == fourcc("JPEG"));
            REQUIRE(decompressed_fourcc(fourcc("JPEG")) == fourcc("JPEG"));
        }
    }
}

SCENARIO("Unknown formats are rejected", "[utility][vision][fourcc]") {
    GIVEN("a format that is not an image format we handle") {
        const uint32_t format = fourcc("NOPE");

        THEN("compressing it throws") {
            REQUIRE_THROWS_AS(compressed_fourcc(format), std::runtime_error);
        }
        THEN("decompressing it throws") {
            REQUIRE_THROWS_AS(decompressed_fourcc(format), std::runtime_error);
        }
    }

    GIVEN("an uncompressed format") {
        THEN("decompressing it throws") {
            REQUIRE_THROWS_AS(decompressed_fourcc(fourcc("RGB3")), std::runtime_error);
        }
    }
}
