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
 * @file MeasurementBodyRates.hpp
 * @brief Direct measurements of the torso-fixed velocity states.
 *
 * As measurements rather than inputs they carry their own noise and can be gated, and the
 * gyroscope bias can be estimated. Gravity corrects roll and pitch but not yaw, so an
 * unestimated yaw-rate bias becomes steady heading drift.
 */
#ifndef MODULE_LOCALISATION_MEASUREMENT_MEASUREMENTBODYRATES_HPP
#define MODULE_LOCALISATION_MEASUREMENT_MEASUREMENTBODYRATES_HPP

#include <Eigen/Core>
#include <cmath>

#include "srif/SystemLocalisation.hpp"

#include "utility/gaussian_filtering/measurement/Measurement.hpp"
#include "utility/gaussian_filtering/system/SystemEstimator.hpp"

namespace module::localisation::measurement {

    using srif::SystemLocalisation;
    using utility::gaussian_filtering::measurement::Measurement;
    using utility::gaussian_filtering::system::SystemEstimator;

    /**
     * @class MeasurementGyroscope
     * @brief Torso gyroscope as a measurement of the torso angular velocity.
     *
     *   y = omegaTt + bGyro + v,   v ~ N(0, sigma^2 I3)
     *
     */
    class MeasurementGyroscope : public Measurement {
    public:
        /**
         * @brief Construct a gyroscope measurement.
         * @param time Event time [s]
         * @param gyroscope Measured angular velocity in the torso frame [rad/s]
         * @param sigma Noise standard deviation per axis [rad/s]
         */
        MeasurementGyroscope(double time, const Eigen::Vector3d& gyroscope, double sigma = 0.02);

        /// @brief Simulates the gyroscope reading expected for a state
        /// @param x The state
        /// @param system The system model
        /// @return The expected measurement
        [[nodiscard]] Eigen::VectorXd simulate(const Eigen::VectorXd& x, const SystemEstimator& system) const override;
        /// @brief Log-likelihood of this measurement for a state
        /// @param x The state
        /// @param system The system model
        /// @return The log-likelihood
        [[nodiscard]] double log_likelihood(const Eigen::VectorXd& x, const SystemEstimator& system) const override;
        /// @brief Log-likelihood of this measurement for a state, and its gradient
        /// @param x The state
        /// @param system The system model
        /// @param g Set to the gradient of the log-likelihood with respect to the state
        /// @return The log-likelihood
        double log_likelihood(const Eigen::VectorXd& x,
                              const SystemEstimator& system,
                              Eigen::VectorXd& g) const override;
        /// @brief Log-likelihood of this measurement for a state, and its gradient and Hessian
        /// @param x The state
        /// @param system The system model
        /// @param g Set to the gradient of the log-likelihood with respect to the state
        /// @param H Set to the Hessian of the log-likelihood with respect to the state
        /// @return The log-likelihood
        double log_likelihood(const Eigen::VectorXd& x,
                              const SystemEstimator& system,
                              Eigen::VectorXd& g,
                              Eigen::MatrixXd& H) const override;

        /// @brief Templated log-likelihood for autodiff.
        template <typename Scalar>
        [[nodiscard]] Scalar log_likelihood_impl(const Eigen::VectorX<Scalar>& x) const {
            const Eigen::Vector3<Scalar> yhat =
                Eigen::Vector3<Scalar>(x.segment(srif::SystemLocalisation::i_omega, 3))
                + Eigen::Vector3<Scalar>(x.segment(srif::SystemLocalisation::i_gyro_bias, 3));
            const Eigen::Vector3<Scalar> e = y_.cast<Scalar>() - yhat;
            const double sigma2            = sigma_ * sigma_;
            return static_cast<Scalar>(-1.5 * std::log(2.0 * M_PI * sigma2))
                   - static_cast<Scalar>(0.5) * e.squaredNorm() / static_cast<Scalar>(sigma2);
        }

    protected:
        /// @brief Measured angular velocity [rad/s]
        Eigen::Vector3d y_ = Eigen::Vector3d::Zero();
        /// @brief Noise standard deviation [rad/s]
        double sigma_ = 0.0;
    };

    /**
     * @class MeasurementBodyVelocity
     * @brief Torso-fixed linear velocity, from odometry or a zero-velocity update.
     *
     *   y = vTt + v,   v ~ N(0, sigma^2 I3)
     *
     */
    class MeasurementBodyVelocity : public Measurement {
    public:
        /**
         * @brief Construct a torso-velocity measurement.
         * @param time Event time [s]
         * @param velocity Measured torso-fixed linear velocity [m/s]
         * @param sigma Noise standard deviation per axis [m/s]
         */
        MeasurementBodyVelocity(double time, const Eigen::Vector3d& velocity, double sigma = 0.15);

        /// @brief A zero-velocity update: the robot is known not to be travelling.
        static MeasurementBodyVelocity stationary(double time, double sigma = 0.02) {
            return MeasurementBodyVelocity(time, Eigen::Vector3d::Zero(), sigma);
        }

        /// @brief Simulates the torso velocity expected for a state
        /// @param x The state
        /// @param system The system model
        /// @return The expected measurement
        [[nodiscard]] Eigen::VectorXd simulate(const Eigen::VectorXd& x, const SystemEstimator& system) const override;
        /// @brief Log-likelihood of this measurement for a state
        /// @param x The state
        /// @param system The system model
        /// @return The log-likelihood
        [[nodiscard]] double log_likelihood(const Eigen::VectorXd& x, const SystemEstimator& system) const override;
        /// @brief Log-likelihood of this measurement for a state, and its gradient
        /// @param x The state
        /// @param system The system model
        /// @param g Set to the gradient of the log-likelihood with respect to the state
        /// @return The log-likelihood
        double log_likelihood(const Eigen::VectorXd& x,
                              const SystemEstimator& system,
                              Eigen::VectorXd& g) const override;
        /// @brief Log-likelihood of this measurement for a state, and its gradient and Hessian
        /// @param x The state
        /// @param system The system model
        /// @param g Set to the gradient of the log-likelihood with respect to the state
        /// @param H Set to the Hessian of the log-likelihood with respect to the state
        /// @return The log-likelihood
        double log_likelihood(const Eigen::VectorXd& x,
                              const SystemEstimator& system,
                              Eigen::VectorXd& g,
                              Eigen::MatrixXd& H) const override;

        /// @brief Templated log-likelihood for autodiff.
        template <typename Scalar>
        [[nodiscard]] Scalar log_likelihood_impl(const Eigen::VectorX<Scalar>& x) const {
            const Eigen::Vector3<Scalar> e =
                y_.cast<Scalar>() - Eigen::Vector3<Scalar>(x.segment(srif::SystemLocalisation::i_vel, 3));
            const double sigma2 = sigma_ * sigma_;
            return static_cast<Scalar>(-1.5 * std::log(2.0 * M_PI * sigma2))
                   - static_cast<Scalar>(0.5) * e.squaredNorm() / static_cast<Scalar>(sigma2);
        }

    protected:
        /// @brief Measured torso velocity [m/s]
        Eigen::Vector3d y_ = Eigen::Vector3d::Zero();
        /// @brief Noise standard deviation [m/s]
        double sigma_ = 0.0;
    };

}  // namespace module::localisation::measurement

#endif  // MODULE_LOCALISATION_MEASUREMENT_MEASUREMENTBODYRATES_HPP
