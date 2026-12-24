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

/**
 * @file SystemLocalisation.hpp
 * @brief Defines the SystemLocalisation class for humanoid robot field localisation.
 */
#ifndef MODULE_LOCALISATION_SRIF_SYSTEMLOCALISATION_HPP
#define MODULE_LOCALISATION_SRIF_SYSTEMLOCALISATION_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <autodiff/forward/dual.hpp>
#include <autodiff/forward/dual/eigen.hpp>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

#include "srif/FieldSamples.hpp"

#include "utility/gaussian_filtering/Event.hpp"
#include "utility/gaussian_filtering/gaussian/GaussianInfo.hpp"
#include "utility/gaussian_filtering/measurement/Measurement.hpp"
#include "utility/gaussian_filtering/system/SystemEstimator.hpp"
#include "utility/math/euler.hpp"
#include "utility/math/quaternion.hpp"


namespace module::localisation::srif {

    /// @brief Isometry in any scalar type, for autodiff
    template <typename Scalar>
    using Isometry3 = Eigen::Transform<Scalar, 3, Eigen::Isometry>;

    using utility::gaussian_filtering::Event;
    using utility::gaussian_filtering::gaussian::GaussianInfo;
    using utility::gaussian_filtering::measurement::Measurement;
    using utility::gaussian_filtering::system::SystemEstimator;
    using utility::math::euler::mat_to_rpy_intrinsic;
    using utility::math::euler::rpy_intrinsic_to_mat;
    using utility::math::quaternion::wxyz_kinematics;
    using utility::math::quaternion::wxyz_to_mat;

    /**
     * @brief System model for the field localisation SRIF.
     *
     * State contains the 6-DOF torso pose in the field frame {f}, its torso-fixed
     * velocity, the gyroscope bias, and a 2-DOF camera-mount attitude bias:
     *
     *     [ rTFf    ] Torso position in field frame (3)
     *     [ q       ] Torso orientation quaternion (4), Rft = wxyz_to_mat(q)
     * x = [ vTt     ] Torso-fixed translational velocity (3)
     *     [ omegaTt ] Torso-fixed angular velocity (3)
     *     [ bGyro   ] Gyroscope bias, torso frame (3)
     *     [ deltaC  ] Camera mount attitude bias (roll, pitch) about the camera axes (2)
     *
     * Field frame {f}: origin at centre of field on the ground plane, z up,
     * consistent with the NUbots Hfw convention.
     *
     * Pose is held in {f} and velocity in {t} (Fossen's eta, nu), so torso-fixed velocity
     * measurements have h(x) = identity. There is no known input: the gyroscope and odometry
     * are measurements of omegaTt and vTt.
     *
     * Process model:
     *
     *   d(rTFf)/dt = Rft*vTt,   dq/dt = 0.5*Xi(q)*omegaTt,
     *   d(vTt)/dt  = dw_v,      d(omegaTt)/dt = dw_omega,
     *   d(bGyro)/dt = dw_b,     d(deltaC)/dt  = dw_c
     *
     * The camera bias models a constant error in the torso-to-camera chain, applied as
     * Hfc = Hft(x) * Htc * R(deltaC).
     */
    class SystemLocalisation : public SystemEstimator {
    public:
        /**
         * @brief Process noise parameters.
         */
        struct Parameters {
            // Pose PSDs are a floor; growth comes from integrating the velocity states
            /// @brief Position process noise PSD, horizontal [m/sqrt(s)]
            double sigma_pos_xy = 0.02;
            /// @brief Position process noise PSD, vertical [m/sqrt(s)]
            double sigma_pos_z  = 0.01;
            /// @brief Roll/pitch process noise PSD [rad/sqrt(s)]
            double sigma_att    = 0.01;
            /// @brief Yaw process noise PSD [rad/sqrt(s)]
            double sigma_yaw    = 0.01;

            // How fast the torso-fixed rates may change; the dominant process noise
            /// @brief Torso linear velocity process noise PSD [m/s/sqrt(s)]
            double sigma_vel       = 0.35;
            /// @brief Torso angular velocity process noise PSD [rad/s/sqrt(s)]
            double sigma_omega     = 1.50;
            /// @brief Gyroscope bias random walk PSD [rad/s/sqrt(s)]: thermal drift only
            double sigma_gyro_bias = 2e-4;
            /// @brief Camera mount bias process noise PSD [rad/sqrt(s)]
            double sigma_cam_bias  = 3e-4;

            // PSDs while the robot is not upright
            /// @brief Torso linear velocity PSD while not upright [m/s/sqrt(s)]
            double sigma_vel_disturbed    = 1.00;
            /// @brief Torso angular velocity PSD while not upright [rad/s/sqrt(s)]
            double sigma_omega_disturbed  = 3.00;
            /// @brief Horizontal position PSD while not upright [m/sqrt(s)]
            double sigma_pos_xy_disturbed = 0.20;
            /// @brief Vertical position PSD while not upright [m/sqrt(s)]
            double sigma_pos_z_disturbed  = 0.20;
            /// @brief Roll/pitch PSD while not upright [rad/sqrt(s)]
            double sigma_att_disturbed    = 0.20;
            /// @brief Yaw PSD while not upright [rad/sqrt(s)]
            double sigma_yaw_disturbed    = 0.20;
            /// @brief How long into a non-upright episode the PSDs above apply [s]. Bounds the
            /// PSDs only; odometry stays suppressed for the whole episode, see set_posture().
            double disturbed_window = 2.0;
        };

        // State layout (nx = 18):
        //   0..2    rTFf         torso position in {f} [m]
        //   3..6    q            attitude quaternion (w, x, y, z), Rft = wxyz_to_mat(q)
        //   7..9    vTt          torso-fixed linear velocity [m/s]
        //   10..12  omegaTt      torso-fixed angular velocity [rad/s]
        //   13..15  bGyro        gyroscope bias in {t} [rad/s]
        //   16..17  camera mount bias (roll, pitch) [rad]
        //
        // A quaternion stays valid through a topple, where Euler angles are singular.
        // wxyz_to_mat normalises, so only MeasurementQuaternionNorm informs |q|. No index is the
        // heading; use heading() and attitude_tangent().
        /// @brief State dimension
        static constexpr Eigen::Index nx = 18;

        /// @brief First position index
        static constexpr Eigen::Index i_pos       = 0;
        /// @brief First quaternion index
        static constexpr Eigen::Index i_quat      = 3;
        /// @brief First torso linear velocity index
        static constexpr Eigen::Index i_vel       = 7;
        /// @brief First torso angular velocity index
        static constexpr Eigen::Index i_omega     = 10;
        /// @brief First gyroscope bias index
        static constexpr Eigen::Index i_gyro_bias = 13;
        /// @brief First camera-bias index
        static constexpr Eigen::Index i_bias      = 16;

        /// @brief Creates the system model with an initial state density
        /// @param density The initial state density
        explicit SystemLocalisation(const GaussianInfo<double>& density);
        /// @brief Copies this system model
        /// @return A new copy, owned by the caller
        [[nodiscard]] virtual SystemLocalisation* clone() const;

        /// @brief Predicts the state forward to a time, then projects the attitude quaternion back onto the unit sphere
        /// @param time The time to predict to [s]
        void predict(double time) override;
        /// @brief Time derivative of the state, from the process model
        /// @param t The time [s]
        /// @param x The state
        /// @param u The input, unused as the model has none
        /// @param J Set to the Jacobian of the dynamics with respect to the state
        /// @return The time derivative of the state
        Eigen::VectorXd dynamics(double t,
                                 const Eigen::VectorXd& x,
                                 const Eigen::VectorXd& u,
                                 Eigen::MatrixXd& J) const override;
        /// @brief Input to the process model. There is none, as odometry and gyroscope readings are measurements
        /// @param t The time [s]
        /// @param x The state
        /// @return An empty vector
        [[nodiscard]] Eigen::VectorXd input(double t, const Eigen::VectorXd& x) const override;
        /// @brief Process noise density over a time step, larger while the robot is not upright
        /// @param dt The time step [s]
        /// @return The process noise density
        [[nodiscard]] GaussianInfo<double> process_noise_density(double dt) const override;
        /// @brief Which states the process noise applies to
        /// @return The index of every state, as they all take process noise
        [[nodiscard]] std::vector<Eigen::Index> process_noise_index() const override;

        /**
         * @brief Torso pose in field frame from a state vector.
         * @param x State vector (nx)
         * @return Hft with rotation Rft and translation rTFf
         */
        template <typename Scalar>
        static Isometry3<Scalar> field_pose(const Eigen::VectorX<Scalar>& x) {
            Isometry3<Scalar> Hft = Isometry3<Scalar>::Identity();
            Hft.linear()          = wxyz_to_mat(Eigen::Vector4<Scalar>(x.template segment<4>(i_quat)));
            Hft.translation()     = x.template segment<3>(i_pos);
            return Hft;
        }

        /**
         * @brief Camera-mount attitude bias correction from a state vector.
         * @param x State vector (nx)
         * @return Rotation applied on the camera side of the extrinsic: R(deltaC)
         */
        template <typename Scalar>
        static Eigen::Matrix3<Scalar> camera_bias_rotation(const Eigen::VectorX<Scalar>& x) {
            Eigen::Vector3<Scalar> rpy;
            rpy << x(i_bias), x(i_bias + 1), static_cast<Scalar>(0);
            return rpy_intrinsic_to_mat(rpy);
        }

        /**
         * @brief Roll, pitch and yaw of the estimated attitude, for reporting.
         *
         * Always read heading through this: no state element is the yaw.
         *
         * @param x State vector (nx)
         * @return [roll, pitch, yaw] in radians
         */
        static Eigen::Vector3d attitude_rpy(const Eigen::VectorXd& x) {
            return mat_to_rpy_intrinsic(wxyz_to_mat(Eigen::Vector4d(x.segment<4>(i_quat))));
        }

        /// @brief Heading (yaw) of the estimated attitude [rad].
        static double heading(const Eigen::VectorXd& x) {
            return attitude_rpy(x)(2);
        }

        /**
         * @brief Jacobian of a torso-frame rotation vector w.r.t. the quaternion states.
         *
         * A small torso rotation dtheta perturbs the quaternion by dq = 0.5*Xi(q)*dtheta,
         * so this 4x3 matrix maps 3-DOF attitude quantities (process noise, yaw
         * variance, an inflation) into the four components; its pseudo-inverse maps back.
         *
         * @param x State vector (nx)
         * @return 4x3 matrix dq/dtheta at the state's attitude
         */
        static Eigen::Matrix<double, 4, 3> attitude_tangent(const Eigen::VectorXd& x) {
            Eigen::Vector4d q = x.segment<4>(i_quat);
            q.normalize();
            return 0.5 * wxyz_kinematics(q);
        }

        /**
         * @brief Jacobian mapping a field-frame rotation vector to the quaternion states.
         *
         * dq = 0.5*Xi(q)*Rft^T*dtheta_f, for uncertainties stated about a field axis,
         * chiefly yaw about field z.
         *
         * @param x State vector (nx)
         * @return 4x3 matrix dq/dtheta_f at the state's attitude
         */
        static Eigen::Matrix<double, 4, 3> attitude_tangent_field(const Eigen::VectorXd& x) {
            const Eigen::Matrix3d Rft = wxyz_to_mat(Eigen::Vector4d(x.segment<4>(i_quat)));
            return attitude_tangent(x) * Rft.transpose();
        }

        /**
         * @brief Attitude covariance as a 3x3 in the field-frame tangent [rad^2].
         *
         * Maps the quaternion block of P back to three degrees of freedom on the field
         * axes. Element (2, 2) is the yaw variance.
         *
         * @param x State mean (nx)
         * @param P State covariance (nx by nx)
         * @return Field-tangent attitude covariance (roll, pitch, yaw)
         */
        static Eigen::Matrix3d attitude_covariance(const Eigen::VectorXd& x, const Eigen::MatrixXd& P) {
            const Eigen::Matrix<double, 3, 4> G = attitude_jacobian(x);
            return G * P.block<4, 4>(i_quat, i_quat) * G.transpose();
        }

        /**
         * @brief Left inverse of attitude_tangent_field: field rotation vector per unit dq.
         *
         * Row 2 maps a quaternion perturbation to a heading change, so any position-yaw
         * cross-covariance goes through it.
         *
         * @param x State vector (nx)
         * @return 3x4 matrix dtheta_f/dq at the state's attitude
         */
        static Eigen::Matrix<double, 3, 4> attitude_jacobian(const Eigen::VectorXd& x) {
            // Left inverse is dtheta = 2*Xi^T*dq. That is 2*Xi^T, NOT
            // 2*attitude_tangent^T, which already carries the 0.5.
            Eigen::Vector4d q = x.segment<4>(i_quat);
            q.normalize();
            return wxyz_to_mat(q) * (2.0 * wxyz_kinematics(q).transpose());
        }

        /// @brief Variance of the field-frame yaw implied by the attitude covariance.
        static double yaw_variance(const Eigen::VectorXd& x, const Eigen::MatrixXd& P) {
            return attitude_covariance(x, P)(2, 2);
        }

        /// @brief Per-axis attitude std devs in the field tangent (roll, pitch, yaw) [rad].
        static Eigen::Vector3d attitude_std(const Eigen::VectorXd& x, const Eigen::MatrixXd& P) {
            return attitude_covariance(x, P).diagonal().cwiseMax(0.0).cwiseSqrt();
        }

        /// @brief Torso-fixed linear velocity of a state [m/s].
        static Eigen::Vector3d body_velocity(const Eigen::VectorXd& x) {
            return x.segment<3>(i_vel);
        }

        /// @brief Torso-fixed angular velocity of a state [rad/s].
        static Eigen::Vector3d body_rate(const Eigen::VectorXd& x) {
            return x.segment<3>(i_omega);
        }

        /// @brief Estimated gyroscope bias of a state [rad/s].
        static Eigen::Vector3d gyro_bias(const Eigen::VectorXd& x) {
            return x.segment<3>(i_gyro_bias);
        }

        /**
         * @brief Reset the state density and system clock (initialisation / relocalisation).
         *
         * @param density New state density
         * @param time New system time [s]
         */
        void reset_to(const GaussianInfo<double>& density, double time);

        /**
         * @brief Declare the robot's posture for this step.
         *
         * While not upright the process noise uses the `*_disturbed` PSDs for the first
         * params.disturbed_window seconds. Odometry suppression is the caller's job. Set
         * every frame.
         *
         * @param upright True when the robot is upright
         * @param disturbed_for Seconds since the current non-upright episode began (ignored
         *                     when upright; 0 means "just started", i.e. fully disturbed)
         */
        void set_posture(bool upright, double disturbed_for = 0.0) {
            diffusing_ = !upright && !(disturbed_for >= params.disturbed_window);
        }

        /**
         * @brief Project the attitude mean back onto the unit sphere (and w >= 0).
         *
         * Called after every predict and every measurement update; the soft prior from
         * MeasurementQuaternionNorm is not enough on its own to hold |q| = 1.
         */
        void normalise_quaternion();

        /**
         * @brief 180 deg field rotation as a linear map on the quaternion components.
         *
         * qz(pi) (x) q for qz(pi) = (0, 0, 0, 1) sends (w, x, y, z) to (-z, -y, x, w).
         */
        static Eigen::Matrix4d mirror_quat_map() {
            Eigen::Matrix4d M = Eigen::Matrix4d::Zero();
            M(0, 3)           = -1.0;
            M(1, 2)           = -1.0;
            M(2, 1)           = 1.0;
            M(3, 0)           = 1.0;
            return M;
        }

        /**
         * @brief Per-component process-noise std devs for the quaternion block.
         *
         * The PSDs are specified in the 3-DOF torso tangent, where a tangent std of s
         * becomes a component std of s/2. The fourth (radial) component takes the same
         * magnitude, leaving MeasurementQuaternionNorm room to work.
         *
         * @param sigma_att Roll/pitch process noise PSD [rad/sqrt(s)]
         * @param sigma_yaw Yaw process noise PSD [rad/sqrt(s)]
         */
        static Eigen::Vector4d quaternion_sigma(double sigma_att, double sigma_yaw) {
            const double s = 0.5 * std::max(sigma_att, sigma_yaw);
            return Eigen::Vector4d::Constant(s);
        }

        /// @brief Process noise parameters
        Parameters params;

        /**
         * @brief Process an event and project the attitude back onto the unit sphere.
         *
         * @param event The event to apply (typically a Measurement)
         */
        void process(Event& event);

        /**
         * @brief The 180 deg field-symmetry mirror of a state vector.
         *
         * Rotates the pose by pi about the field-centre z axis:
         *   (x, y) -> (-x, -y),  q -> mirror_quat_map()*q,  z/cam-bias unchanged.
         */
        static Eigen::VectorXd mirror_state(const Eigen::VectorXd& x);

    protected:
        /// @brief Elevated fall PSDs in force (bounded window, see set_posture)
        bool diffusing_ = false;
    };

}  // namespace module::localisation::srif

#endif  // MODULE_LOCALISATION_SRIF_SYSTEMLOCALISATION_HPP
