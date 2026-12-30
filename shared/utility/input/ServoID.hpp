/*
 * MIT License
 *
 * Copyright (c) 2013 NUbots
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

#ifndef UTILITY_INPUT_SERVOID_HPP
#define UTILITY_INPUT_SERVOID_HPP

#include <cstdint>
#include <set>
#include <string>

namespace utility::input {

    /// @brief ID of each servo on the robot
    struct ServoID {
        /// @brief The servo IDs
        enum Value {
            R_SHOULDER_PITCH = 0,
            L_SHOULDER_PITCH = 1,
            R_SHOULDER_ROLL  = 2,
            L_SHOULDER_ROLL  = 3,
            R_ELBOW          = 4,
            L_ELBOW          = 5,
            R_HIP_YAW        = 6,
            L_HIP_YAW        = 7,
            R_HIP_ROLL       = 8,
            L_HIP_ROLL       = 9,
            R_HIP_PITCH      = 10,
            L_HIP_PITCH      = 11,
            R_KNEE           = 12,
            L_KNEE           = 13,
            R_ANKLE_PITCH    = 14,
            L_ANKLE_PITCH    = 15,
            R_ANKLE_ROLL     = 16,
            L_ANKLE_ROLL     = 17,
            HEAD_YAW         = 18,
            HEAD_PITCH       = 19,
            R_ELBOW_YAW      = 20,
            L_ELBOW_YAW      = 21,
            NUMBER_OF_SERVOS = 22
        };
        /// @brief The servo ID
        Value value = Value::R_SHOULDER_PITCH;

        // Constructors
        ServoID() = default;
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        ServoID(uint8_t const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        ServoID(uint32_t const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        ServoID(uint64_t const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID from its underlying value
        /// @param v The value
        ServoID(int const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates an ID
        /// @param v The value
        ServoID(Value const& v) : value(v) {}
        /// @brief Creates an ID from its name
        /// @param str The name
        ServoID(std::string const& str);

        // Operators
        /// @brief Checks if this ID is less than another
        /// @param other The ID to compare with
        /// @return True if this ID is less than other
        bool operator<(ServoID const& other) const {
            return value < other.value;
        }
        /// @brief Checks if this ID is greater than another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than other
        bool operator>(ServoID const& other) const {
            return value > other.value;
        }
        /// @brief Checks if this ID is less than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is less than or equal to other
        bool operator<=(ServoID const& other) const {
            return value <= other.value;
        }
        /// @brief Checks if this ID is greater than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than or equal to other
        bool operator>=(ServoID const& other) const {
            return value >= other.value;
        }
        /// @brief Checks if this ID is equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is equal to other
        bool operator==(ServoID const& other) const {
            return value == other.value;
        }
        /// @brief Checks if this ID is not equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is not equal to other
        bool operator!=(ServoID const& other) const {
            return value != other.value;
        }
        /// @brief Checks if this ID is less than another
        /// @param other The ID to compare with
        /// @return True if this ID is less than other
        bool operator<(ServoID::Value const& other) const {
            return value < other;
        }
        /// @brief Checks if this ID is greater than another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than other
        bool operator>(ServoID::Value const& other) const {
            return value > other;
        }
        /// @brief Checks if this ID is less than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is less than or equal to other
        bool operator<=(ServoID::Value const& other) const {
            return value <= other;
        }
        /// @brief Checks if this ID is greater than or equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is greater than or equal to other
        bool operator>=(ServoID::Value const& other) const {
            return value >= other;
        }
        /// @brief Checks if this ID is equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is equal to other
        bool operator==(ServoID::Value const& other) const {
            return value == other;
        }
        /// @brief Checks if this ID is not equal to another
        /// @param other The ID to compare with
        /// @return True if this ID is not equal to other
        bool operator!=(ServoID::Value const& other) const {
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

        /// @brief Prints the name of an ID
        /// @param out The stream to print to
        /// @param val The ID to print
        /// @return The stream
        friend std::ostream& operator<<(std::ostream& out, const ServoID& val);

    private:
        /// @brief Every valid ID
        static const std::set<ServoID> values;
    };
}  // namespace utility::input

#endif  // UTILITY_INPUT_SERVOID_HPP
