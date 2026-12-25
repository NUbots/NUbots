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

#ifndef UTILITY_MATH_ANGLE_HPP
#define UTILITY_MATH_ANGLE_HPP

#include <Eigen/Core>
#include <cmath>

/**
 * @author Trent Houliston
 */
namespace utility::math::angle {

    /**
     * @brief Takes an angle in radians and normalizes it to be between -pi and pi
     *
     * @param value the angle in radians
     *
     * @return the angle between -pi and pi
     */
    template <typename T>
    inline T normalise_angle(const T value) {

        T angle = std::fmod(value, static_cast<T>(2 * M_PI));

        if (angle <= -M_PI) {
            angle += 2 * M_PI;
        }

        if (angle > M_PI) {
            angle -= 2 * M_PI;
        }

        return angle;
    }

    /// @brief Arc cosine, with the input clamped to [-1, 1] so rounding errors don't give NaN
    /// @param a The cosine
    /// @return The angle [rad]
    template <typename T>
    inline T acos_clamped(const T& a) {
        return std::acos(std::max(std::min(a, static_cast<T>(1.0)), static_cast<T>(-1.0)));
    }

    /// @brief Arc sine, with the input clamped to [-1, 1] so rounding errors don't give NaN
    /// @param a The sine
    /// @return The angle [rad]
    template <typename T>
    inline T asin_clamped(const T& a) {
        return std::asin(std::max(std::min(a, static_cast<T>(1.0)), static_cast<T>(-1.0)));
    }

    /**
     * @brief  Finds the angle between two vectors. This method is numerically stable when the vectors are close to
     * parallel.
     *
     * @details Based on the implementation found here https://www.plunk.org/~hatch/rightway.html
     *
     * @param u A unit vector
     * @param v A unit vector
     *
     * @tparam Derived Type derived from `Eigen::MatrixBase` (i.e. any dense matrix type)
     * @tparam Scalar  Type of each element stored in the dense matrix (must be a floating point type)
     *
     * @return The acute angle in range [0,pi] between two vectors.
     */
    template <typename DerivedU, typename DerivedV>
    auto angle_between(const Eigen::MatrixBase<DerivedU>& u, const Eigen::MatrixBase<DerivedV>& v) ->
        typename std::enable_if_t<
            std::is_floating_point_v<typename DerivedU::Scalar> && std::is_floating_point_v<typename DerivedV::Scalar>,
            typename DerivedU::Scalar> {
        using Scalar    = typename DerivedU::Scalar;
        const auto half = static_cast<Scalar>(0.5);
        const auto two  = static_cast<Scalar>(2);
        return u.dot(v) < static_cast<Scalar>(0) ? std::numbers::pi_v<Scalar> - two * std::asin((-v - u).norm() * half)
                                                 : two * std::asin((v - u).norm() * half);
    }

    /**
     * @brief Calculates the difference between two angles between -pi and pi
     * Method:
     * http://math.stackexchange.com/questions/1158223/solve-for-x-where-a-sin-x-b-cos-x-c-where-a-b-and-c-are-kno
     * @param
     */
    inline double difference(const double a, const double b) {

        return M_PI - std::fabs(std::fmod(std::fabs(a - b), (2 * M_PI)) - M_PI);
    }

    /**
     * @brief Calculates the signed angle with the smallest absolute value such
     * that: normalise_angle(b + signed_difference(a, b)) == normalise_angle(a).
     * Method: http://stackoverflow.com/a/7869457
     */
    inline double signed_difference(const double a, const double b) {

        auto x = a - b;

        auto m = x - std::floor(x / (2 * M_PI)) * 2 * M_PI;

        auto d = std::fmod(m + M_PI, (2 * M_PI)) - M_PI;

        return d;
    }

    /**
     * @brief Compute the oriented distance between the two given angle
     * in the range -PI/2:PI/2 radian from angle_src to angle_dst
     * (Better than doing angle_dst-angle_src)
     */
    template <typename Scalar>
    inline double angle_distance(const Scalar& angle_src, const Scalar& angle_dst) {
        const Scalar source = normalise_angle(angle_src);
        const Scalar dest   = normalise_angle(angle_dst);

        const Scalar max = source > dest ? source : dest;
        const Scalar min = source > dest ? dest : source;

        const Scalar dist1 = max - min;
        const Scalar dist2 = (2.0 * M_PI) - max + min;
        // Whichever distance is smaller is used, and we make sure that the rotation is in the correct direction
        // by negating the distance if it's clockwise
        return dist1 < dist2 ? (source > dest ? -dist1 : dist1) : (source > dest ? dist2 : -dist2);
    }

    /// @brief Gets the bearing of a 2D vector from the x-axis
    /// @param dir_vec The vector
    /// @return The bearing [rad]
    inline double vector_to_bearing(const Eigen::Vector2d& dir_vec) {
        return std::atan2(dir_vec.y(), dir_vec.x());
    }

    /*! @brief Solves for x in $a \sin(x) + b \cos(x) = c ; x \in [0,\pi]$
     */
    inline float solve_linear_trig_equation(float a, float b, float c) {
        float norm = std::sqrt(a * a + b * b);
        if (norm == 0) {
            throw std::domain_error(
                "utility::math::angle::solve_linear_trig_equation - std::sqrt(a*a+b*b) == 0 => Any value for x is "
                "a "
                "solution");
        }

        // Normalise equation
        float a_ = a / norm;
        float b_ = b / norm;
        float c_ = c / norm;

        if (std::fabs(c_) > 1) {
            throw std::domain_error("utility::math::angle::solve_linear_trig_equation - no solution |c_|>1");
        }

        // Find alpha such that $\sin(\alpha) = a\_$ and $\cos(\alpha) = b\_$, which is possible because $a\_^2
        // + b\_^2 = 1$
        float alpha = std::atan2(a_, b_);

        // Hence the equation becomes $\cos(\alpha)\cos(x)+\sin(\alpha)\sin(x) = cos(x-\alpha) = c\_$
        return alpha + acos_clamped(c_);
    }
}  // namespace utility::math::angle
#endif
