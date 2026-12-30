/*
 * MIT License
 *
 * Copyright (c) 2024 NUbots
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
#ifndef MODULE_LOCALISATION_ROBOTMODEL_HPP
#define MODULE_LOCALISATION_ROBOTMODEL_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace module::localisation {

    namespace MeasurementType {
        /// @brief Measurement of a robot position in world space
        struct ROBOT_POSITION {};
    }  // namespace MeasurementType

    /// @brief Constant velocity model of a robot on the field, for the UKF
    template <typename Scalar>
    class RobotModel {
    public:
        /// @brief The UKF state: position and velocity in world {w} space
        struct StateVec {

            /// @brief Robot position in world {w} space (x, y)
            Eigen::Matrix<Scalar, 2, 1> rRWw = Eigen::Matrix<Scalar, 2, 1>::Zero();

            /// @brief Robot velocity in world {w} space (dx, dy)
            Eigen::Matrix<Scalar, 2, 1> vRw = Eigen::Matrix<Scalar, 2, 1>::Zero();

            /// @brief The number of elements in the state
            static constexpr size_t size = 4;

            /// @brief Gets the size of the state vector
            /// @return The number of elements in the state
            [[nodiscard]] constexpr static size_t get_size() {
                return size;
            }

            /// @brief Index of each element in the state vector
            enum Values {
                // rRWw
                PX = 0,
                PY = 1,

                // vRw
                VX = 2,
                VY = 3,
            };

            StateVec() = default;

            /// @brief Creates a state from a state vector
            /// @param state Vector holding the elements in the order of Values
            template <typename OtherDerived>
            StateVec(const Eigen::MatrixBase<OtherDerived>& state)
                : rRWw(state.template segment<2>(PX)), vRw(state.template segment<2>(VX)) {}

            /// @brief Gets the state as a vector
            /// @return The elements in the order of Values
            [[nodiscard]] Eigen::Matrix<Scalar, size, 1> get_state_vec() const {
                Eigen::Matrix<Scalar, size, 1> state = Eigen::Matrix<Scalar, size, 1>::Zero();
                state.template segment<2>(PX)        = rRWw;
                state.template segment<2>(VX)        = vRw;
                return state;
            }

            /// @brief Gets the state as a diagonal matrix
            /// @return A matrix with the elements of the state on its diagonal
            [[nodiscard]] Eigen::Matrix<Scalar, size, size> as_diagonal() const {
                return get_state_vec().asDiagonal();
            }

            /// @brief Converts the state to a vector, in the order of Values
            [[nodiscard]] operator Eigen::Matrix<Scalar, size, 1>() const {
                return get_state_vec();
            }
        };

        /// @brief The number of elements in the state, as the UKF expects
        static constexpr size_t size = StateVec::get_size();

        /// @brief Matrix type for the state covariance
        using StateMat = Eigen::Matrix<Scalar, size, size>;

        /// @brief Process noise for each element of the state, per second
        StateVec process_noise;

        /// @brief Moves the state forward in time, assuming constant velocity
        /// @param state The current state
        /// @param dt Time step [s]
        /// @return The predicted state
        [[nodiscard]] Eigen::Matrix<Scalar, size, 1> time(const StateVec& state, const Scalar dt) const {

            StateVec new_state(state);

            // Update position based on velocity
            new_state.rRWw += new_state.vRw * dt;

            return new_state;
        }

        /// @brief Predicts the robot position measurement for a state
        /// @param state The state to predict from
        /// @return The expected robot position in world space
        [[nodiscard]] static Eigen::Matrix<Scalar, 2, 1> predict(
            const StateVec& state,
            const MeasurementType::ROBOT_POSITION& /* position_indicator */) {
            return state.rRWw;
        }

        /// @brief Difference between two measurements
        /// @param a The first measurement
        /// @param b The second measurement
        /// @return a - b
        [[nodiscard]] static Eigen::Matrix<Scalar, 2, 1> difference(const Eigen::Matrix<Scalar, 2, 1>& a,
                                                                    const Eigen::Matrix<Scalar, 2, 1>& b) {
            return a - b;
        }

        /// @brief Limits the state to valid values. The state has no limits, so it is returned unchanged
        /// @param state The state to limit
        /// @return The state
        [[nodiscard]] static StateVec limit(const StateVec& state) {
            return state;
        }

        /// @brief Process noise for a time step
        /// @param delta_t Time step [s]
        /// @return Process noise covariance
        [[nodiscard]] Eigen::Matrix<Scalar, size, size> noise(const Scalar& delta_t) {
            return process_noise.as_diagonal() * delta_t;
        }
    };
}  // namespace module::localisation
#endif  // MODULE_LOCALISATION_ROBOTMODEL_HPP
