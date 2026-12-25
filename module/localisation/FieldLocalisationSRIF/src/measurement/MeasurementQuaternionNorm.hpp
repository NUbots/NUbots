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
 * @file MeasurementQuaternionNorm.hpp
 * @brief Unit-norm pseudo-measurement on the attitude quaternion.
 */
#ifndef MODULE_LOCALISATION_MEASUREMENT_MEASUREMENTQUATERNIONNORM_HPP
#define MODULE_LOCALISATION_MEASUREMENT_MEASUREMENTQUATERNIONNORM_HPP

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
     * @class MeasurementQuaternionNorm
     * @brief Pseudo-measurement asserting |q| = 1.
     *
     * wxyz_to_mat normalises, so no other measurement informs |q| and the MAP Hessian would be
     * singular along it. Soft rather than a hard constraint; the radial direction is
     * orthogonal to the attitude, so sigma does not move the attitude estimate.
     */
    class MeasurementQuaternionNorm : public Measurement {
    public:
        /**
         * @brief Construct the unit-norm pseudo-measurement.
         * @param time Event time [s]
         * @param sigma Std dev on |q| (dimensionless)
         */
        explicit MeasurementQuaternionNorm(double time, double sigma = 1e-3) : Measurement(time), sigma_(sigma) {
            update_method_ = UpdateMethod::NEWTONTRUSTEIG;
        }

        /// @brief Simulates the attitude quaternion norm expected for a state
        /// @param x The state
        /// @param system The system model
        /// @return The expected measurement
        [[nodiscard]] Eigen::VectorXd simulate(const Eigen::VectorXd& x,
                                               const SystemEstimator& /*system*/) const override {
            return Eigen::VectorXd::Constant(1, x.segment<4>(srif::SystemLocalisation::i_quat).norm());
        }

        /// @brief Log-likelihood of this measurement for a state
        /// @param x The state
        /// @param system The system model
        /// @return The log-likelihood
        [[nodiscard]] double log_likelihood(const Eigen::VectorXd& x,
                                            const SystemEstimator& /*system*/) const override {
            return log_likelihood_impl<double>(x);
        }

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
            using std::sqrt;
            const Eigen::Vector4<Scalar> q = x.segment(srif::SystemLocalisation::i_quat, 4);
            const Scalar n                 = sqrt(q(0) * q(0) + q(1) * q(1) + q(2) * q(2) + q(3) * q(3));
            const Scalar e                 = n - static_cast<Scalar>(1);
            const double sigma2            = sigma_ * sigma_;
            return static_cast<Scalar>(-0.5 * std::log(2.0 * M_PI * sigma2))
                   - static_cast<Scalar>(0.5) * e * e / static_cast<Scalar>(sigma2);
        }

    protected:
        /// @brief Std dev on |q|
        double sigma_ = 0.0;
    };

}  // namespace module::localisation::measurement

#endif  // MODULE_LOCALISATION_MEASUREMENT_MEASUREMENTQUATERNIONNORM_HPP
