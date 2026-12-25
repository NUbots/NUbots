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

#ifndef UTILITY_INPUT_LIMBID_HPP
#define UTILITY_INPUT_LIMBID_HPP

#include <cstdint>
#include <set>

#include "utility/input/ServoID.hpp"

namespace utility::input {
    /// @brief Servo IDs. LimbID groups them into limbs, such as an arm containing its shoulder and elbow servos
    using ServoID = utility::input::ServoID;

    /// @brief ID of each limb on the robot
    struct LimbID {
        /// @brief The limb IDs
        enum Value { UNKNOWN = 0, LEFT_LEG = 1, RIGHT_LEG = 2, LEFT_ARM = 3, RIGHT_ARM = 4, HEAD = 5 };
        /// @brief The limb ID
        Value value = Value::UNKNOWN;

        // Constructors
        LimbID() = default;
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        LimbID(uint8_t const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        LimbID(uint32_t const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        LimbID(uint64_t const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        LimbID(int const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID
        /// @param v The value
        LimbID(Value const& v) : value(v) {}
        /// @brief Creates an ID from its name
        /// @param str The name
        LimbID(std::string const& str);

        // Operators
        /// @brief Checks if this ID is less than another
        /// @param other The ID to compare with
        /// @return True if this ID is less than other
        bool operator<(LimbID const& other) const {
            return value < other.value;
        }
        /// @brief Checks if this ID is greater than another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than other
        bool operator>(LimbID const& other) const {
            return value > other.value;
        }
        /// @brief Checks if this ID is less than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is less than or equal to other
        bool operator<=(LimbID const& other) const {
            return value <= other.value;
        }
        /// @brief Checks if this ID is greater than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than or equal to other
        bool operator>=(LimbID const& other) const {
            return value >= other.value;
        }
        /// @brief Checks if this ID is equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is equal to other
        bool operator==(LimbID const& other) const {
            return value == other.value;
        }
        /// @brief Checks if this ID is not equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is not equal to other
        bool operator!=(LimbID const& other) const {
            return value != other.value;
        }
        /// @brief Checks if this ID is less than another
        /// @param other The ID to compare with
        /// @return True if this ID is less than other
        bool operator<(LimbID::Value const& other) const {
            return value < other;
        }
        /// @brief Checks if this ID is greater than another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than other
        bool operator>(LimbID::Value const& other) const {
            return value > other;
        }
        /// @brief Checks if this ID is less than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is less than or equal to other
        bool operator<=(LimbID::Value const& other) const {
            return value <= other;
        }
        /// @brief Checks if this ID is greater than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than or equal to other
        bool operator>=(LimbID::Value const& other) const {
            return value >= other;
        }
        /// @brief Checks if this ID is equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is equal to other
        bool operator==(LimbID::Value const& other) const {
            return value == other;
        }
        /// @brief Checks if this ID is not equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is not equal to other
        bool operator!=(LimbID::Value const& other) const {
            return value != other;
        }

        // Conversions
        /// @brief Converts to the enum value
        /// @return The value
        operator Value() const {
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
        /// @brief Converts to uint64_t
        /// @return The value
        operator uint64_t() const {
            return value;
        }
        /// @brief Converts to int
        /// @return The value
        operator int() const {
            return value;
        }
        /// @brief Gets the name of the ID
        /// @return The name
        operator std::string() const;

        /// @brief Gets the servos that make up a limb
        /// @param limb The limb
        /// @return The limb's servos
        static std::set<ServoID> servos_for_limb(const LimbID& limb);
        /// @brief Gets the servos in both legs
        /// @return The servos
        static std::set<ServoID> servos_for_legs();
        /// @brief Gets the servos in both arms
        /// @return The servos
        static std::set<ServoID> servos_for_arms();
        /// @brief Gets the limb a servo is part of
        /// @param servo The servo
        /// @return The limb
        static LimbID limb_for_servo(const ServoID& servo);

        /// @brief Prints the name of an ID
        /// @param out The stream to print to
        /// @param val The ID to print
        /// @return The stream
        friend std::ostream& operator<<(std::ostream& out, const LimbID& val);
    };

}  // namespace utility::input

#endif
