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

#ifndef UTILITY_MATH_COORDINATES_HPP
#define UTILITY_MATH_COORDINATES_HPP

#include <Eigen/Core>
#include <cmath>


/**
 * Functions to convert between coordinate representations.
 *
 * (r,phi,theta) represent radial distance, bearing (counter-clockwise from x-axis in xy-plane) and elevation
 * (measured from the xy plane) (in radians)
 * @author Alex Biddulph
 */
namespace utility::math::coordinates {

    /// @brief Converts spherical coordinates (distance, theta, phi) to Cartesian, where theta is the azimuth and phi
    /// the elevation
    /// @param spherical_coordinates The spherical coordinates
    /// @return The Cartesian coordinates
    template <typename T, typename U = typename T::Scalar>
    [[nodiscard]] inline Eigen::Matrix<U, 3, 1> spherical_to_cartesian(
        const Eigen::MatrixBase<T>& spherical_coordinates) {
        double distance  = spherical_coordinates.x();
        double cos_theta = std::cos(spherical_coordinates.y());
        double sin_theta = std::sin(spherical_coordinates.y());
        double cos_phi   = std::cos(spherical_coordinates.z());
        double sin_phi   = std::sin(spherical_coordinates.z());
        Eigen::Matrix<U, 3, 1> result;

        result.x() = distance * cos_theta * cos_phi;
        result.y() = distance * sin_theta * cos_phi;
        result.z() = distance * sin_phi;

        return result;
    }

    /// @brief Converts Cartesian coordinates to spherical (distance, theta, phi), where theta is the azimuth and phi
    /// the elevation
    /// @param cartesian_coordinates The Cartesian coordinates
    /// @return The spherical coordinates
    template <typename T, typename U = typename T::Scalar>
    [[nodiscard]] inline Eigen::Matrix<U, 3, 1> cartesian_to_spherical(
        const Eigen::MatrixBase<T>& cartesian_coordinates) {
        const U x = cartesian_coordinates.x();
        const U y = cartesian_coordinates.y();
        const U z = cartesian_coordinates.z();
        Eigen::Matrix<U, 3, 1> result;

        result.x() = std::sqrt(x * x + y * y + z * z);                                                     // r
        result.y() = std::atan2(y, x);                                                                     // theta
        result.z() = (result.x() == static_cast<U>(0)) ? static_cast<U>(0) : std::asin(z / (result.x()));  // phi

        return result;
    }

    /// @brief Converts Cartesian coordinates to reciprocal spherical (1/distance, theta, phi)
    /// @param cartesian_coordinates The Cartesian coordinates
    /// @return The reciprocal spherical coordinates
    template <typename T, typename U = typename T::Scalar>
    [[nodiscard]] inline Eigen::Matrix<U, 3, 1> cartesian_to_reciprocal_spherical(
        const Eigen::MatrixBase<T>& cartesian_coordinates) {
        const Eigen::Matrix<U, 3, 1> spherical_coordinates = cartesian_to_spherical(cartesian_coordinates);
        return {U(1) / spherical_coordinates.x(), spherical_coordinates.y(), spherical_coordinates.z()};
    }

    /// @brief Converts reciprocal spherical coordinates (1/distance, theta, phi) to Cartesian
    /// @param reciprocal_spherical_coordinates The reciprocal spherical coordinates
    /// @return The Cartesian coordinates
    template <typename T, typename U = typename T::Scalar>
    [[nodiscard]] inline Eigen::Matrix<U, 3, 1> reciprocal_spherical_to_cartesian(
        const Eigen::MatrixBase<T>& reciprocal_spherical_coordinates) {
        Eigen::Matrix<U, 3, 1> spherical_coordinates;
        spherical_coordinates.x()                          = U(1) / reciprocal_spherical_coordinates.x();
        spherical_coordinates.y()                          = reciprocal_spherical_coordinates.y();
        spherical_coordinates.z()                          = reciprocal_spherical_coordinates.z();
        const Eigen::Matrix<U, 3, 1> cartesian_coordinates = spherical_to_cartesian(spherical_coordinates);
        return cartesian_coordinates;
    }

    /// @brief Converts the given vector from a cartesian direction vector to a 2d screen angular coordinates
    /// @tparam T scalar template for the vectors
    /// @param v The cartesian direction vector
    /// @return The screen angular coordinates
    template <typename T>
    [[nodiscard]] inline Eigen::Matrix<T, 2, 1> screen_angular_from_object_direction(const Eigen::Matrix<T, 3, 1>& v) {
        return {std::atan2(v.y(), v.x()), std::atan2(v.z(), v.x())};
    }

}  // namespace utility::math::coordinates


#endif  // UTILITY_MATH_COORDINATES_HPP
