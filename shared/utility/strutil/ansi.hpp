/*
 * MIT License
 *
 * Copyright (c) 2014 NUbots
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

#ifndef UTILITY_STRUTIL_ANSI_HPP
#define UTILITY_STRUTIL_ANSI_HPP

#include <algorithm>
#include <string>

namespace utility::strutil {

    /// @brief ANSI Select Graphic Rendition codes, for styling terminal text
    enum class ANSICode : int {
        RESET     = 0,
        BRIGHT    = 1,
        FAINT     = 2,
        UNDERLINE = 4,
        BLINK     = 5,
        INVERSE   = 7,

        BLACK   = 30,
        RED     = 31,
        GREEN   = 32,
        YELLOW  = 33,
        BLUE    = 34,
        MAGENTA = 35,
        CYAN    = 36,
        GRAY    = 37,

        BLACK_BACKGROUND   = 40,
        RED_BACKGROUND     = 41,
        GREEN_BACKGROUND   = 42,
        YELLOW_BACKGROUND  = 43,
        BLUE_BACKGROUND    = 44,
        MAGENTA_BACKGROUND = 45,
        CYAN_BACKGROUND    = 46,
        GRAY_BACKGROUND    = 47
    };

    /**
     * @brief A combination of ANSI codes that styles terminal text when streamed before it
     *
     * See: http://en.wikipedia.org/wiki/ANSI_escape_code#Colors
     * See: http://stackoverflow.com/a/3219471/868679
     *
     *
     * @author Trent Houliston
     * @author Brendan Annable
     */
    template <enum ANSICode First, enum ANSICode... Codes>
    struct ANSISGR {

        /// @brief Wraps an output stream so the next value printed to it is styled, then the style is reset
        struct Apply {
            /// @brief Wraps an output stream
            /// @param out The stream to print to
            Apply(std::ostream& out) : out(out) {}

            /// @brief Prints a value with this style, then resets the style
            /// @param el The value to print
            /// @return The underlying output stream
            template <typename T>
            std::ostream& operator<<(const T& el) {

                // Print out the start of our escape code
                out << "\033[";

                // Print out our first code
                out << static_cast<int>(First);

                // Print out our remaining codes
                for (int code : std::initializer_list<int>({static_cast<int>(Codes)...})) {
                    out << ";" << code;
                }

                // Close our code
                out << "m";

                // Print our message and reset
                return out << el << "\033[0m";
            }

            /// @brief The stream to print to
            std::ostream& out;
        };
    };

    /// @brief Starts printing styled text to a stream, as in std::cout << Colour::red << "text"
    /// @param out The stream to print to
    /// @return A wrapper that styles the next value printed
    template <enum ANSICode... Codes>
    typename ANSISGR<Codes...>::Apply operator<<(std::ostream& out, const ANSISGR<Codes...> /*codes*/) {
        return typename ANSISGR<Codes...>::Apply(out);
    }

    /// @brief Shortcuts for styling text with a colour
    struct Colour {
        /// @brief Black text
        static constexpr ANSISGR<ANSICode::BLACK> black     = ANSISGR<ANSICode::BLACK>();
        /// @brief Red text
        static constexpr ANSISGR<ANSICode::RED> red         = ANSISGR<ANSICode::RED>();
        /// @brief Green text
        static constexpr ANSISGR<ANSICode::GREEN> green     = ANSISGR<ANSICode::GREEN>();
        /// @brief Yellow text
        static constexpr ANSISGR<ANSICode::YELLOW> yellow   = ANSISGR<ANSICode::YELLOW>();
        /// @brief Blue text
        static constexpr ANSISGR<ANSICode::BLUE> blue       = ANSISGR<ANSICode::BLUE>();
        /// @brief Magenta text
        static constexpr ANSISGR<ANSICode::MAGENTA> magenta = ANSISGR<ANSICode::MAGENTA>();
        /// @brief Cyan text
        static constexpr ANSISGR<ANSICode::CYAN> cyan       = ANSISGR<ANSICode::CYAN>();
        /// @brief Grey text
        static constexpr ANSISGR<ANSICode::GRAY> gray       = ANSISGR<ANSICode::GRAY>();
        /// @brief Bright black text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::BLACK> brightblack =
            ANSISGR<ANSICode::BRIGHT, ANSICode::BLACK>();
        /// @brief Bright red text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::RED> brightred =
            ANSISGR<ANSICode::BRIGHT, ANSICode::RED>();
        /// @brief Bright green text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::GREEN> brightgreen =
            ANSISGR<ANSICode::BRIGHT, ANSICode::GREEN>();
        /// @brief Bright yellow text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::YELLOW> brightyellow =
            ANSISGR<ANSICode::BRIGHT, ANSICode::YELLOW>();
        /// @brief Bright blue text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::BLUE> brightblue =
            ANSISGR<ANSICode::BRIGHT, ANSICode::BLUE>();
        /// @brief Bright magenta text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::MAGENTA> brightmagenta =
            ANSISGR<ANSICode::BRIGHT, ANSICode::MAGENTA>();
        /// @brief Bright cyan text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::CYAN> brightcyan =
            ANSISGR<ANSICode::BRIGHT, ANSICode::CYAN>();
        /// @brief Bright grey text
        static constexpr ANSISGR<ANSICode::BRIGHT, ANSICode::GRAY> brightgray =
            ANSISGR<ANSICode::BRIGHT, ANSICode::GRAY>();
    };
}  // namespace utility::strutil
#endif
