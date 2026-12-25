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

#ifndef SHARED_TESTS_VANDERPOLMODEL_HPP
#define SHARED_TESTS_VANDERPOLMODEL_HPP

#include <Eigen/Core>

namespace shared::tests {

    /// @brief Van der Pol oscillator process model, used to test the Kalman and particle filters
    /// @tparam Scalar The scalar type of the state
    template <typename Scalar>
    class VanDerPolModel {
    public:
        /// @brief Indices of the state components
        enum Components {
            X1 = 0,
            X2 = 1,
        };

        /// @brief The number of state components
        static constexpr size_t size = 2;

        /// @brief State vector type
        using StateVec = Eigen::Matrix<Scalar, size, 1>;
        /// @brief State covariance type
        using StateMat = Eigen::Matrix<Scalar, size, size>;

        /// @brief Diagonal of the process noise, per unit time
        StateVec process_noise = StateVec::Zero();

        /// @brief Number of rogue particles to reset each step
        int n_rogues = 0;
        /// @brief Range that rogue particles are reset within
        StateVec reset_range = StateVec::Zero();

        /// @brief Number of particles for the particle filter
        int n_particles = 100;

        /// @brief Advances the state using an Euler step of the Van der Pol equations
        /// @param state The current state
        /// @param delta_t The time step
        /// @return The new state
        StateVec time(const StateVec& state, const Scalar& delta_t) {
            StateVec new_state(state[X2], (static_cast<Scalar>(1) - state[X1] * state[X1]) * state[X2] - state[X1]);
            return state + new_state * delta_t;
        }

        /// @brief Gets the process noise for a time step
        /// @param delta_t The time step
        /// @return The process noise covariance
        StateMat noise(const Scalar& delta_t) {
            return process_noise.asDiagonal() * delta_t;
        }

        /// @brief Gets the difference between two measurements
        /// @param a The first measurement
        /// @param b The second measurement
        /// @return a - b
        template <typename T, typename U>
        auto difference(const T& a, const U& b) {
            return a - b;
        }

        /// @brief Predicts the measurement for a state, which is its first component
        /// @param state The state
        /// @return The predicted measurement
        Eigen::Matrix<Scalar, 1, 1> predict(const StateVec& state) {
            // Our prediction is the first state
            return Eigen::Matrix<Scalar, 1, 1>(state[X1]);
        }

        /// @brief Limits the state to valid values. The state is unbounded, so this returns it unchanged
        /// @param state The state
        /// @return The state
        StateVec limit(const StateVec& state) {
            return state;
        }

        /// @brief Gets the number of rogue particles
        /// @return The number of rogue particles
        [[nodiscard]] int get_rogue_count() const {
            return n_rogues;
        }
        /// @brief Gets the range that rogue particles are reset within
        /// @return The reset range
        [[nodiscard]] StateVec get_rogue() const {
            return reset_range;
        }

        /// @brief Gets the number of particles
        /// @return The number of particles
        [[nodiscard]] int get_particle_count() const {
            return n_particles;
        }
    };
}  // namespace shared::tests
#endif  // SHARED_TESTS_VANDERPOLMODEL_HPP
