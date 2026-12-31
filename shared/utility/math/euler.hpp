/*
 * MIT License
 *
 * Copyright (c) 2021 NUbots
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

/*
This code is largely based on the original code by Quentin "Leph" Rouxel and Team Rhoban.
The original files can be found at:
https://github.com/Rhoban/model/
*/
#ifndef UTILITY_MATH_EULER_HPP
#define UTILITY_MATH_EULER_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

#include "utility/math/angle.hpp"

namespace utility::math::euler {

    /**
     * @brief All combinations of Euler angles types in same order as rotation application,
     * EulerYawPitchRoll is built as Roll * Pitch * Yaw.
     */
    enum EulerType {
        EulerYawPitchRoll,
        EulerYawRollPitch,
        EulerRollPitchYaw,
        EulerRollYawPitch,
        EulerPitchRollYaw,
        EulerPitchYawRoll,
    };

    /**
     * @brief Valid Euler angles (0, 1, 2) range are (bound included):
     * 0: -M_PI : M_PI
     * 1: -M_PI/2.0 : M_PI/2.0
     * 2: 0.0 : M_PI
     */

    /**
     * @brief Check if given Euler angles range are not valid
     * @param type Euler angles
     * @return false if angles are not valid
     */
    template <typename T, std::enable_if_t<((T::RowsAtCompileTime == 3) && (T::ColsAtCompileTime == 1))>* = nullptr>
    inline bool check_euler_bounds(const T& angles) {
        return (angles(0) >= -M_PI && angles(0) <= M_PI)
               && ((angles(1) > -M_PI / 2.0 && angles(1) < M_PI / 2.0)
                   || (angles(0) == 0 && angles(2) == 0 && (angles(1) == -M_PI / 2.0 || angles(1) == M_PI / 2.0)))
               && (angles(2) >= 0.0 && angles(2) <= M_PI);
    }

    /**
     * @brief Convert given Euler angles of given convention type to rotation matrix
     * @param angles Euler angles
     * @param euler_type Euler angles convention type
     * @return Rotation matrix
     */
    template <typename T,
              typename Scalar                                                                 = typename T::Scalar,
              std::enable_if_t<((T::RowsAtCompileTime == 3) && (T::ColsAtCompileTime == 1))>* = nullptr>
    inline Eigen::Matrix3d eul_to_mat(const T& angles, EulerType euler_type) {
        Eigen::Quaternion<Scalar> quat;
        switch (euler_type) {
            case EulerYawPitchRoll: {
                Eigen::AngleAxis<Scalar> yaw_rot(angles(0), Eigen::Matrix<Scalar, 3, 1>::UnitZ());
                Eigen::AngleAxis<Scalar> pitch_rot(angles(1), Eigen::Matrix<Scalar, 3, 1>::UnitY());
                Eigen::AngleAxis<Scalar> roll_rot(angles(2), Eigen::Matrix<Scalar, 3, 1>::UnitX());
                quat = roll_rot * pitch_rot * yaw_rot;
            } break;
            case EulerYawRollPitch: {
                Eigen::AngleAxis<Scalar> yaw_rot(angles(0), Eigen::Matrix<Scalar, 3, 1>::UnitZ());
                Eigen::AngleAxis<Scalar> pitch_rot(angles(2), Eigen::Matrix<Scalar, 3, 1>::UnitY());
                Eigen::AngleAxis<Scalar> roll_rot(angles(1), Eigen::Matrix<Scalar, 3, 1>::UnitX());
                quat = pitch_rot * roll_rot * yaw_rot;
            } break;
            case EulerRollPitchYaw: {
                Eigen::AngleAxis<Scalar> yaw_rot(angles(2), Eigen::Matrix<Scalar, 3, 1>::UnitZ());
                Eigen::AngleAxis<Scalar> pitch_rot(angles(1), Eigen::Matrix<Scalar, 3, 1>::UnitY());
                Eigen::AngleAxis<Scalar> roll_rot(angles(0), Eigen::Matrix<Scalar, 3, 1>::UnitX());
                quat = yaw_rot * pitch_rot * roll_rot;
            } break;
            case EulerRollYawPitch: {
                Eigen::AngleAxis<Scalar> yaw_rot(angles(1), Eigen::Matrix<Scalar, 3, 1>::UnitZ());
                Eigen::AngleAxis<Scalar> pitch_rot(angles(2), Eigen::Matrix<Scalar, 3, 1>::UnitY());
                Eigen::AngleAxis<Scalar> roll_rot(angles(0), Eigen::Matrix<Scalar, 3, 1>::UnitX());
                quat = pitch_rot * yaw_rot * roll_rot;
            } break;
            case EulerPitchRollYaw: {
                Eigen::AngleAxis<Scalar> yaw_rot(angles(2), Eigen::Matrix<Scalar, 3, 1>::UnitZ());
                Eigen::AngleAxis<Scalar> pitch_rot(angles(0), Eigen::Matrix<Scalar, 3, 1>::UnitY());
                Eigen::AngleAxis<Scalar> roll_rot(angles(1), Eigen::Matrix<Scalar, 3, 1>::UnitX());
                quat = yaw_rot * roll_rot * pitch_rot;
            } break;
            case EulerPitchYawRoll: {
                Eigen::AngleAxis<Scalar> yaw_rot(angles(1), Eigen::Matrix<Scalar, 3, 1>::UnitZ());
                Eigen::AngleAxis<Scalar> pitch_rot(angles(0), Eigen::Matrix<Scalar, 3, 1>::UnitY());
                Eigen::AngleAxis<Scalar> roll_rot(angles(2), Eigen::Matrix<Scalar, 3, 1>::UnitX());
                quat = roll_rot * yaw_rot * pitch_rot;
            } break;
            default: {
                throw std::logic_error("Euler invalid type");
            }
        }
        return quat.matrix();
    }

    /**
     * @brief Convert the given rotation matrix into Euler angles of given convention
     * @param mat Rotation matrix
     * @param euler_type Euler angles convention
     * @return Euler angles
     */
    template <typename T,
              typename Scalar                                                                 = typename T::Scalar,
              std::enable_if_t<((T::RowsAtCompileTime == 3) && (T::ColsAtCompileTime == 3))>* = nullptr>
    inline Eigen::Matrix<Scalar, 3, 1> mat_to_eul(const T& mat, EulerType euler_type) {
        Eigen::Matrix<Scalar, 3, 1> tmp(0.0, 0.0, 0.0);
        switch (euler_type) {
            case EulerYawPitchRoll: {
                tmp = mat.eulerAngles(0, 1, 2);
            } break;
            case EulerYawRollPitch: {
                tmp = mat.eulerAngles(1, 0, 2);
            } break;
            case EulerRollPitchYaw: {
                tmp = mat.eulerAngles(2, 1, 0);
            } break;
            case EulerRollYawPitch: {
                tmp = mat.eulerAngles(1, 2, 0);
            } break;
            case EulerPitchRollYaw: {
                tmp = mat.eulerAngles(2, 0, 1);
            } break;
            case EulerPitchYawRoll: {
                tmp = mat.eulerAngles(0, 2, 1);
            } break;
        }
        return Eigen::Matrix<Scalar, 3, 1>(tmp(2), tmp(1), tmp(0));
    }

    /**
     * @brief Manually convert the given rotation matrix to [Roll, Pitch, Yaw] ZYX intrinsic euler angle (Better range
     * than Eigen conversion).
     * @param mat Rotation matrix
     * @return [Roll, Pitch, Yaw] ZYX intrinsic euler angle
     */
    template <typename T,
              typename Scalar                                                                 = typename T::Scalar,
              std::enable_if_t<((T::RowsAtCompileTime == 3) && (T::ColsAtCompileTime == 3))>* = nullptr>
    inline Eigen::Matrix<Scalar, 3, 1> mat_to_rpy_intrinsic(const T& mat) {
        // Eigen euler angles and with better range
        return Eigen::Matrix<Scalar, 3, 1>(
            // Roll
            std::atan2(mat(2, 1), mat(2, 2)),
            // Pitch
            std::atan2(-mat(2, 0), std::sqrt(mat(2, 1) * mat(2, 1) + mat(2, 2) * mat(2, 2))),
            // Yaw
            std::atan2(mat(1, 0), mat(0, 0)));
    }

    /**
     * @brief Convert given Euler angles in [Roll, Pitch, Yaw] ZYX intrinsic format to rotation matrix
     * @param angles [Roll, Pitch, Yaw] ZYX intrinsic euler angles
     * @return Rotation matrix corresponding to given euler angles
     */
    template <typename T,
              typename Scalar                                                                 = typename T::Scalar,
              std::enable_if_t<((T::RowsAtCompileTime == 3) && (T::ColsAtCompileTime == 1))>* = nullptr>
    inline Eigen::Matrix<Scalar, 3, 3> rpy_intrinsic_to_mat(const T& angles) {
        Eigen::AngleAxis<Scalar> yaw_rot(angles.z(), Eigen::Matrix<Scalar, 3, 1>::UnitZ());
        Eigen::AngleAxis<Scalar> pitch_rot(angles.y(), Eigen::Matrix<Scalar, 3, 1>::UnitY());
        Eigen::AngleAxis<Scalar> roll_rot(angles.x(), Eigen::Matrix<Scalar, 3, 1>::UnitX());
        Eigen::Quaternion<Scalar> quat = yaw_rot * pitch_rot * roll_rot;
        return quat.matrix();
    }

    /**
     * @brief Create a homogeneous transformation matrix from position and Euler angles.
     * @param position The position vector [x, y, z].
     * @param angles Euler angles [roll, pitch, yaw].
     * @return A homogeneous transformation matrix as Eigen::Transform.
     */
    template <typename Scalar>
    inline Eigen::Transform<Scalar, 3, Eigen::Isometry> pos_rpy_to_transform(
        const Eigen::Matrix<Scalar, 3, 1>& position,
        const Eigen::Matrix<Scalar, 3, 1>& angles) {

        // Create the rotation matrix from Euler angles
        Eigen::Matrix<Scalar, 3, 3> rotation_matrix = rpy_intrinsic_to_mat(angles);

        // Create the transformation object
        Eigen::Transform<Scalar, 3, Eigen::Isometry> transform;

        // Set the translation (position)
        transform.translation() = position;

        // Set the rotation
        transform.linear() = rotation_matrix;

        return transform;
    }

    /**
     * @brief The planar pose of a transform: its translation in the xy plane and its rotation about z. Height, roll
     * and pitch are dropped.
     * @param transform The transform to flatten
     * @return The planar pose [x, y, yaw]
     */
    template <typename Scalar>
    inline Eigen::Matrix<Scalar, 3, 1> transform_to_planar_pose(
        const Eigen::Transform<Scalar, 3, Eigen::Isometry>& transform) {
        return {transform.translation().x(), transform.translation().y(), mat_to_rpy_intrinsic(transform.linear()).z()};
    }

    /**
     * @brief A transform in the xy plane from a planar pose, with no height, roll or pitch
     * @param pose The planar pose [x, y, yaw]
     * @return The transform, a translation of (x, y, 0) and a rotation of yaw about z
     */
    template <typename Scalar>
    inline Eigen::Transform<Scalar, 3, Eigen::Isometry> planar_pose_to_transform(
        const Eigen::Matrix<Scalar, 3, 1>& pose) {
        Eigen::Transform<Scalar, 3, Eigen::Isometry> transform =
            Eigen::Transform<Scalar, 3, Eigen::Isometry>::Identity();
        transform.translation() = Eigen::Matrix<Scalar, 3, 1>(pose.x(), pose.y(), Scalar(0));
        transform.linear() =
            Eigen::AngleAxis<Scalar>(pose.z(), Eigen::Matrix<Scalar, 3, 1>::UnitZ()).toRotationMatrix();
        return transform;
    }

    /**
     * @brief Flattens a transform onto the xy plane, keeping its xy translation and its rotation about z. Height, roll
     * and pitch are dropped.
     * @param transform The transform to flatten
     * @return The flattened transform
     */
    template <typename Scalar>
    inline Eigen::Transform<Scalar, 3, Eigen::Isometry> flatten_transform(
        const Eigen::Transform<Scalar, 3, Eigen::Isometry>& transform) {
        return planar_pose_to_transform(transform_to_planar_pose(transform));
    }

    /**
     * @brief The difference between the planar poses of two transforms expressed in the same frame
     * @param a The first transform, such as an estimate
     * @param b The second transform, such as the true value
     * @return a minus b as [x, y, yaw], with the yaw difference wrapped to [-pi, pi] so it takes the short way round
     */
    template <typename Scalar>
    inline Eigen::Matrix<Scalar, 3, 1> planar_pose_error(const Eigen::Transform<Scalar, 3, Eigen::Isometry>& a,
                                                         const Eigen::Transform<Scalar, 3, Eigen::Isometry>& b) {
        Eigen::Matrix<Scalar, 3, 1> error = transform_to_planar_pose(a) - transform_to_planar_pose(b);
        error.z()                         = utility::math::angle::normalise_angle(error.z());
        return error;
    }
}  // namespace utility::math::euler

#endif
