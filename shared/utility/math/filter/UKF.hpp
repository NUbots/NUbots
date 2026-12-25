/*
 * MIT License
 *
 * Copyright (c) 2019 NUbots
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

#ifndef UTILITY_MATH_FILTER_UKF_HPP
#define UTILITY_MATH_FILTER_UKF_HPP

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include "utility/support/LazyEvaluation.hpp"

namespace utility::math::filter {

    /// @brief Unscented Kalman filter, which estimates a nonlinear system's state by propagating sigma points through
    /// the model
    /// @tparam Scalar The scalar type to use for all calculations
    /// @tparam FilterModel The model of the system, which provides its time update, measurement predictions and noise
    template <typename Scalar, template <typename> class FilterModel>
    class UKF {

    public:
        /// @brief The filter model type
        using Model = FilterModel<Scalar>;
        /// @brief The model of the system being filtered
        Model model{};

        /// @brief State vector type
        using StateVec = Eigen::Matrix<Scalar, Model::size, 1>;
        /// @brief State covariance matrix type
        using StateMat = Eigen::Matrix<Scalar, Model::size, Model::size>;

        /// @brief Default spread of the sigma points around the mean
        static constexpr Scalar ALPHA_DEFAULT = static_cast<Scalar>(0.1);
        /// @brief Default secondary scaling parameter for the sigma points
        static constexpr Scalar KAPPA_DEFAULT = static_cast<Scalar>(0.0);
        /// @brief Default prior knowledge of the distribution; 2 is optimal for Gaussians
        static constexpr Scalar BETA_DEFAULT = static_cast<Scalar>(2.0);

    private:
        /// @brief The number of sigma points
        static constexpr unsigned int NUM_SIGMA_POINTS = (Model::size * 2) + 1;

        /// @brief Vector type with one element per sigma point
        using SigmaVec = Eigen::Matrix<Scalar, NUM_SIGMA_POINTS, 1>;
        /// @brief Matrix type holding one sigma point per column
        using SigmaMat = Eigen::Matrix<Scalar, Model::size, NUM_SIGMA_POINTS>;
        /// @brief Square matrix type with one row and column per sigma point
        using SigmaSquareMat = Eigen::Matrix<Scalar, NUM_SIGMA_POINTS, NUM_SIGMA_POINTS>;

        /// @brief Estimate of the state mean
        StateVec mean = StateVec::Zero();
        /// @brief Estimate of the state covariance
        StateMat covariance = StateMat::Zero();

        /// @brief The state mean the current sigma points were generated from
        StateVec sigma_mean = StateVec::Zero();
        /// @brief The sigma points, one per column
        SigmaMat sigma_points = SigmaMat::Zero();

        /// @brief Sigma points minus their mean, X in Steve's Kalman theory
        SigmaMat centred_sigma_points = SigmaMat::Zero();
        /// @brief Accumulated measurement innovation term, d in Steve's Kalman theory
        SigmaVec d = SigmaVec::Zero();
        /// @brief Accumulated covariance update, C in Steve's Kalman theory
        SigmaSquareMat covariance_update = SigmaSquareMat::Zero();

        /// @brief Weight of each sigma point when computing the mean
        SigmaVec mean_weights = SigmaVec::Zero();
        /// @brief Weight of each sigma point when computing the covariance
        SigmaVec covariance_weights = SigmaVec::Zero();


        /// @brief Scaling of the covariance when generating sigma points, the state size plus lambda
        Scalar covariance_sigma_weight{};

        /**
         * @brief Generate new sigma points given our mean and covariance.
         */
        template <typename T, int S>
        [[nodiscard]] static Eigen::ComputationInfo generate_sigma_points(const Eigen::Matrix<T, S, 1>& mean,
                                                                          const Eigen::Matrix<T, S, S>& covariance,
                                                                          const T& sigma_weight,
                                                                          SigmaMat& points) {

            // Our first row is always the mean
            points.col(0) = mean;

            // Get our Cholesky decomposition
            // Impose positive semi-definiteness on the covariance matrix
            Eigen::LLT<StateMat> cholesky(sigma_weight
                                          * covariance.unaryExpr([](const Scalar& c) { return std::abs(c); }));

            if (cholesky.info() == Eigen::Success) {
                // Put our values in either end of the matrix
                StateMat chol = cholesky.matrixU().toDenseMatrix();
                for (unsigned int i = 1; i < Model::size + 1; ++i) {
                    points.col(i)               = (mean + chol.col(i - 1));
                    points.col(i + Model::size) = (mean - chol.col(i - 1));
                }
            }

            return cholesky.info();
        }

        /**
         * @brief Calculate the the mean given a set of sigma points.
         *
         * @param mean          the mean to set
         * @param sigma_points  the sigma points to calculate the mean from
         */
        template <typename T1, typename T2, int S>
        // model size, num sigma points
        static Eigen::Matrix<T1, S, 1> mean_from_sigmas(const Eigen::Matrix<T1, S, NUM_SIGMA_POINTS>& sigma_points,
                                                        const Eigen::Matrix<T2, NUM_SIGMA_POINTS, 1>& weights) {
            return sigma_points * weights.template cast<T1>();
        }

        /// @brief Computes the covariance of a set of sigma points around a mean
        /// @param sigma_points The sigma points
        /// @param mean The mean
        /// @param weights The weight of each sigma point
        /// @return The covariance
        template <typename T1, typename T2, int S>
        static Eigen::Matrix<T1, S, S> covariance_from_sigmas(
            const Eigen::Matrix<T1, S, NUM_SIGMA_POINTS>& sigma_points,
            const Eigen::Matrix<T1, S, 1>& mean,
            const Eigen::Matrix<T2, NUM_SIGMA_POINTS, 1>& weights) {

            Eigen::Matrix<T1, S, NUM_SIGMA_POINTS> mean_centred = sigma_points.colwise() - mean;
            return mean_centred * weights.template cast<T1>().asDiagonal() * mean_centred.transpose();
        }

        /// @brief Computes the covariance of a set of scalar sigma points around a mean
        /// @param sigma_points The sigma points
        /// @param mean The mean
        /// @param weights The weight of each sigma point
        /// @return The covariance
        template <typename T1, typename T2, int S>
        static Eigen::Matrix<T1, S, S> covariance_from_sigmas(
            const Eigen::Matrix<T1, S, NUM_SIGMA_POINTS>& sigma_points,
            const T1& mean,
            const Eigen::Matrix<T2, NUM_SIGMA_POINTS, 1>& weights) {

            Eigen::Matrix<T1, S, NUM_SIGMA_POINTS> mean_centred = (sigma_points.array() - mean).matrix();
            return mean_centred * weights.template cast<T1>().asDiagonal() * mean_centred.transpose();
        }

    public:
        /// @brief Creates a UKF
        /// @param initial_mean The initial state mean
        /// @param initial_covariance The initial state covariance
        /// @param alpha Spread of the sigma points around the mean
        /// @param kappa Secondary scaling parameter for the sigma points
        /// @param beta Prior knowledge of the state distribution, 2 is optimal for a Gaussian
        UKF(StateVec initial_mean       = StateVec::Zero(),
            StateMat initial_covariance = StateMat::Identity() * 0.1,
            Scalar alpha                = ALPHA_DEFAULT,
            Scalar kappa                = KAPPA_DEFAULT,
            Scalar beta                 = BETA_DEFAULT)
            : model()
            , mean(initial_mean)
            , covariance(initial_covariance)
            , sigma_mean(StateVec::Zero())
            , sigma_points(SigmaMat::Zero())
            , centred_sigma_points(SigmaMat::Zero())
            , d(SigmaVec::Zero())
            , covariance_update(SigmaSquareMat::Identity())
            , mean_weights(SigmaVec::Zero())
            , covariance_weights(SigmaVec::Zero())
            , covariance_sigma_weight(0.0) {

            reset(initial_mean, initial_covariance, alpha, kappa, beta);
        }

        /// @brief Resets the filter with a new state and sigma point parameters
        /// @param initial_mean The new state mean
        /// @param initial_covariance The new state covariance
        /// @param alpha Spread of the sigma points around the mean
        /// @param kappa Secondary scaling parameter for the sigma points
        /// @param beta Prior knowledge of the state distribution, 2 is optimal for a Gaussian
        /// @return Whether the covariance could be decomposed to generate sigma points
        Eigen::ComputationInfo reset(StateVec initial_mean,
                                     StateMat initial_covariance,
                                     Scalar alpha = ALPHA_DEFAULT,
                                     Scalar kappa = KAPPA_DEFAULT,
                                     Scalar beta  = BETA_DEFAULT) {

            Scalar lambda = alpha * alpha * (Model::size + kappa) - Model::size;

            covariance_sigma_weight = Model::size + lambda;

            mean_weights.fill(1.0 / (2.0 * covariance_sigma_weight));
            mean_weights[0] = lambda / covariance_sigma_weight;

            covariance_weights.fill(1.0 / (2.0 * covariance_sigma_weight));
            covariance_weights[0] = lambda / covariance_sigma_weight + (1.0 - (alpha * alpha) + beta);

            return set_state(initial_mean, initial_covariance);
        }

        /// @brief Sets the state mean and covariance, and regenerates the sigma points
        /// @param initial_mean The new state mean
        /// @param initial_covariance The new state covariance
        /// @return Whether the covariance could be decomposed to generate sigma points
        Eigen::ComputationInfo set_state(StateVec initial_mean, StateMat initial_covariance) {
            mean       = initial_mean;
            covariance = initial_covariance;

            // Calculate our sigma points
            sigma_mean = mean;
            Eigen::ComputationInfo cholesky_info =
                generate_sigma_points(mean, covariance, covariance_sigma_weight, sigma_points);

            if (cholesky_info == Eigen::Success) {
                // Reset our state for more measurements
                covariance_update = covariance_weights.asDiagonal();
                d.setZero();
                centred_sigma_points = sigma_points.colwise() - sigma_mean;
            }

            return cholesky_info;
        }

        /// @brief Moves the state forward in time using the model
        /// @param dt Time step [s]
        /// @param params Extra arguments passed to the model's time function
        /// @return Whether the covariance could be decomposed to generate sigma points
        template <typename... Args>
        Eigen::ComputationInfo time(const Scalar& dt, const Args&... params) {
            // Generate our sigma points
            Eigen::ComputationInfo cholesky_info =
                generate_sigma_points(mean, covariance, covariance_sigma_weight, sigma_points);

            if (cholesky_info == Eigen::Success) {
                // Write the propagated version of the sigma point
                for (unsigned int i = 0; i < NUM_SIGMA_POINTS; ++i) {
                    sigma_points.col(i) = model.time(sigma_points.col(i), dt, params...);
                }

                // Calculate the new mean and covariance values.
                mean       = mean_from_sigmas(sigma_points, mean_weights);
                mean       = model.limit(mean);
                covariance = covariance_from_sigmas(sigma_points, mean, covariance_weights);
                covariance += model.noise(dt);

                // Re calculate our sigma points
                sigma_mean    = mean;
                cholesky_info = generate_sigma_points(mean, covariance, covariance_sigma_weight, sigma_points);

                if (cholesky_info == Eigen::Success) {
                    // Reset our state for more measurements
                    covariance_update = covariance_weights.asDiagonal();
                    d.setZero();
                    centred_sigma_points = sigma_points.colwise() - sigma_mean;
                }
            }
            return cholesky_info;
        }


        /**
         * @brief Perform a measurement update using the given measurement and covariance
         */
        template <typename MeasurementScalar, int S, int... VArgs, int... MArgs, typename... Args>
        utility::support::LazyEvaluation<MeasurementScalar> measure(
            const Eigen::Matrix<MeasurementScalar, S, 1, VArgs...>& measurement,
            const Eigen::Matrix<MeasurementScalar, S, S, MArgs...>& measurement_variance,
            const Args&... params) {

            // Allocate room for our predictions
            Eigen::Matrix<MeasurementScalar, S, NUM_SIGMA_POINTS> predictions;

            // First step is to calculate the predicted measurement for each sigma point.
            for (unsigned int i = 0; i < NUM_SIGMA_POINTS; ++i) {
                predictions.col(i) = model.predict(sigma_points.col(i), params...);
            }

            // Now calculate the mean of these measurement sigmas.
            Eigen::Matrix<MeasurementScalar, S, 1> predicted_mean         = mean_from_sigmas(predictions, mean_weights);
            Eigen::Matrix<MeasurementScalar, S, NUM_SIGMA_POINTS> centred = predictions.colwise() - predicted_mean;

            // Create a state update in our measurement units
            Eigen::Matrix<MeasurementScalar, NUM_SIGMA_POINTS, NUM_SIGMA_POINTS> update =
                covariance_update.template cast<MeasurementScalar>();
            update = update.transpose() * centred.transpose()
                     * (measurement_variance + centred * update * centred.transpose())
                           .llt()
                           .solve(Eigen::Matrix<MeasurementScalar, S, S>::Identity())
                     * centred * update;
            covariance_update -= update.template cast<Scalar>();

            Eigen::Matrix<MeasurementScalar, S, 1> innovation = model.difference(measurement, predicted_mean);
            d += (centred.transpose()
                  * measurement_variance.llt().solve(Eigen::Matrix<MeasurementScalar, S, S>::Identity()) * innovation)
                     .template cast<Scalar>();

            // Update our mean and covariance
            mean       = sigma_mean + centred_sigma_points * covariance_update * d;
            mean       = model.limit(mean);
            covariance = centred_sigma_points * covariance_update * centred_sigma_points.transpose();

            // Calculate and return the likelihood of the prior mean and covariance given the new measurement
            // (i.e. the prior probability density of the measurement):
            return utility::support::LazyEvaluation<MeasurementScalar>(
                [predictions, predicted_mean, measurement_variance, innovation, cw = this->covariance_weights] {
                    Eigen::Matrix<MeasurementScalar, S, S> predicted_covariance =
                        covariance_from_sigmas(predictions, predicted_mean, cw);

                    Eigen::Matrix<MeasurementScalar, S, S> innovation_variance =
                        predicted_covariance + measurement_variance;

                    MeasurementScalar likelihood_exponent =
                        (innovation.transpose()
                         * innovation_variance.llt().solve(Eigen::Matrix<MeasurementScalar, S, S>::Identity())
                         * innovation)
                            .x();

                    MeasurementScalar loglikelihood =
                        0.5
                        * (std::log(innovation_variance.determinant()) + std::abs(likelihood_exponent)
                           + innovation.size() * std::log(2 * M_PI));

                    return -loglikelihood;
                });
        }

        /// @brief Gets the estimated state mean
        /// @return The state mean
        [[nodiscard]] const StateVec& get_state() const {
            return mean;
        }

        /// @brief Gets the estimated state covariance
        /// @return The state covariance
        [[nodiscard]] const StateMat& get_covariance() const {
            return covariance;
        }
    };
}  // namespace utility::math::filter


#endif
