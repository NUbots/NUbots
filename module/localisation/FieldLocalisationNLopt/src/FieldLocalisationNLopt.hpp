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
#ifndef MODULE_LOCALISATION_FIELDLOCALSATIONNLOPT_HPP
#define MODULE_LOCALISATION_FIELDLOCALSATIONNLOPT_HPP

#include <Eigen/Core>
#include <nlopt.hpp>
#include <nuclear>
#include <optional>

#include "message/eye/DataPoint.hpp"
#include "message/localisation/Field.hpp"
#include "message/platform/RawSensors.hpp"
#include "message/support/FieldDescription.hpp"
#include "message/vision/FieldIntersections.hpp"
#include "message/vision/FieldLines.hpp"
#include "message/vision/Goal.hpp"

#include "utility/localisation/FieldLineOccupanyMap.hpp"
#include "utility/localisation/OccupancyMap.hpp"
#include "utility/nusight/NUhelpers.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::localisation {

    using message::platform::RawSensors;
    using message::support::FieldDescription;
    using message::vision::FieldIntersection;
    using message::vision::FieldIntersections;
    using message::vision::FieldLines;
    using message::vision::Goals;

    using utility::localisation::Landmark;
    using utility::localisation::OccupancyMap;

    /// @brief Maps the NLopt algorithm names used in configuration to the algorithms
    inline const std::map<std::string, nlopt::algorithm> nlopt_algorithm_map = {{"LN_COBYLA", nlopt::LN_COBYLA},
                                                                                {"LN_BOBYQA", nlopt::LN_BOBYQA},
                                                                                {"LN_NEWUOA", nlopt::LN_NEWUOA},
                                                                                {"LN_NELDERMEAD", nlopt::LN_NELDERMEAD},
                                                                                {"LN_SBPLX", nlopt::LN_SBPLX}};

    /// @brief Which side of the field the robot starts on, used to set its initial hypotheses
    struct StartingSide {
        /// @brief The possible starting sides
        enum Value { UNKNOWN = 0, LEFT = 1, RIGHT = 2, EITHER = 3, CUSTOM = 4 };
        /// @brief The starting side
        Value value = Value::UNKNOWN;

        // Constructors
        StartingSide() = default;
        /// @brief Creates a starting side from its integer value
        /// @param v The integer value of the side
        StartingSide(int const& v) : value(static_cast<Value>(v)) {}
        /// @brief Creates a starting side
        /// @param v The side
        StartingSide(Value const& v) : value(v) {}
        /// @brief Creates a starting side from its name, such as "LEFT" or "RIGHT"
        /// @param str The name of the side
        StartingSide(std::string const& str) {
            // clang-format off
            if      (str == "LEFT") { value = Value::LEFT; }
            else if (str == "RIGHT") { value = Value::RIGHT; }
            else if (str == "EITHER")  { value = Value::EITHER; }
            else if (str == "CUSTOM") { value = Value::CUSTOM; }
            else {
                value = Value::UNKNOWN;
                throw std::runtime_error("String " + str + " did not match any enum for StartingSide");
            }
            // clang-format on
        }

        /// @brief Gets the side as an enum value
        [[nodiscard]] operator Value() const {
            return value;
        }
        /// @brief Gets the name of the side, such as "LEFT"
        /// @throws std::runtime_error if the stored value is not a named side
        [[nodiscard]] operator std::string() const {
            switch (value) {
                case Value::LEFT: return "LEFT";
                case Value::RIGHT: return "RIGHT";
                case Value::EITHER: return "EITHER";
                case Value::CUSTOM: return "CUSTOM";
                default: throw std::runtime_error("enum Method's value is corrupt, unknown value stored");
            }
        }
    };

    /**
     * @brief Converts an Eigen vector to an std::vector.
     * @param eigen_vec The Eigen vector to convert.
     * @param nlopt_vec The resulting std::vector.
     * @tparam Scalar The scalar type of the Eigen vector.
     * @tparam n The size of the Eigen vector.
     */
    template <typename Scalar, int n>
    inline void eigen_to_nlopt(const Eigen::Matrix<Scalar, n, 1>& eigen_vec, std::vector<Scalar>& nlopt_vec) {
        // Use Eigen::Map to create a view of the std::vector data
        Eigen::Map<Eigen::Matrix<Scalar, n, 1>> nlopt_eigen_vec(nlopt_vec.data(), n);

        // Copy the data from the Eigen vector to the std::vector view
        nlopt_eigen_vec = eigen_vec;
    }

    /**
     * @brief Converts an std::vector to an Eigen vector.
     * @param nlopt_vec The std::vector to convert.
     * @param eigen_vec The resulting Eigen vector.
     * @tparam Scalar The scalar type of the Eigen vector.
     * @tparam n The size of the Eigen vector.
     */
    template <typename Scalar, int n>
    inline void nlopt_to_eigen(const std::vector<Scalar>& nlopt_vec, Eigen::Matrix<Scalar, n, 1>& eigen_vec) {
        // Use Eigen::Map to create a view of the std::vector data
        const Eigen::Map<const Eigen::Matrix<Scalar, n, 1>> nlopt_eigen_vec(nlopt_vec.data(), n);

        // Copy the data from the std::vector view to the Eigen vector
        eigen_vec = nlopt_eigen_vec;
    }

    /**
     * @brief Type definition for an objective function that takes an Eigen vector as input and returns a scalar value.
     * @tparam Scalar The scalar type of the Eigen vector and the scalar return value.
     * @tparam nv The size of the Eigen vector.
     */
    template <typename Scalar, int nv>
    using ObjectiveFunction =
        std::function<Scalar(const Eigen::Matrix<Scalar, nv, 1>&, Eigen::Matrix<Scalar, nv, 1>&, void*)>;

    /**
     * @brief Wrapper function that converts input and output between NLopt and Eigen formats for an objective function.
     * @param n The size of the input vector.
     * @param x The input vector in NLopt format.
     * @param grad The gradient vector in NLopt format.
     * @param data Pointer to additional data that is passed to the objective function.
     * @tparam Scalar The scalar type of the Eigen vector and the scalar return value.
     * @tparam nv The size of the Eigen vector.
     * @return The scalar value of the objective function.
     */
    template <typename Scalar, int nv>
    inline Scalar eigen_objective_wrapper(unsigned n, const Scalar* x, Scalar* grad, void* data) {
        ObjectiveFunction<Scalar, nv>& obj_fun = *static_cast<ObjectiveFunction<Scalar, nv>*>(data);

        // Convert input from NLopt format to Eigen format
        Eigen::Map<const Eigen::Matrix<Scalar, nv, 1>> eigen_x(x, n);
        Eigen::Matrix<Scalar, nv, 1> eigen_grad = Eigen::Matrix<Scalar, nv, 1>::Zero();

        if (grad) {
            eigen_grad.resize(n);
            Eigen::Map<Eigen::Matrix<Scalar, nv, 1>>(grad, n) = eigen_grad;
        }

        // Call the actual objective function implemented with Eigen
        Scalar result = obj_fun(eigen_x, eigen_grad, data);

        if (grad) {
            // Copy the gradient back to NLopt format
            Eigen::Map<Eigen::Matrix<Scalar, nv, 1>>(grad, n) = eigen_grad;
        }

        return result;
    }

    /// @brief Positions of a goal's two posts
    struct GoalPost {
        /// @brief Position of the left goal post
        Eigen::Vector3d left = Eigen::Vector3d::Zero();
        /// @brief Position of the right goal post
        Eigen::Vector3d right = Eigen::Vector3d::Zero();
    };

    class FieldLocalisationNLopt : public NUClear::Reactor {
    private:
        /// @brief Number of states in the model: x, y and heading
        static constexpr size_t n_states = 3;

        /// @brief Stores configuration values
        struct Config {
            /// @brief Size of the grid cells in the occupancy grid [m]
            double grid_size = 0.0;

            /// @brief Initial hypothesis of the robot's state (x,y,theta), saved for resetting
            std::vector<Eigen::Vector3d> initial_hypotheses;

            /// @brief Initial state (x,y,theta) of the robot, saved for resetting
            Eigen::Vector3d initial_state = Eigen::Vector3d::Zero();

            /// @brief Bool to enable/disable saving the generated map as a csv file
            bool save_map = false;

            /// @brief Minimum number of field line intersections for an update to run
            size_t min_field_line_intersections = 0;

            /// @brief Start time delay for the particle filter
            std::chrono::seconds start_time_delay{};

            /// @brief Emit Field from RobotPoseGroundTruth in place of the estimate while it is arriving
            bool use_ground_truth = false;

            /// @brief Ground truth older than this is ignored, and the estimate is emitted again
            NUClear::clock::duration ground_truth_timeout{};

            /// @brief Bool to enable the use of Hungarian algorithm for landmark association
            bool use_hungarian = false;

            /// @brief Starting side of the field (LEFT, RIGHT, EITHER, or CUSTOM)
            StartingSide starting_side;

            /// @brief Scalar weighting of cost associated with distance to field intersections
            double field_line_intersection_weight = 0.0;

            /// @brief Scalar weighting of cost associated with change in state
            double state_change_weight = 0.0;

            /// @brief Scalar weighting of cost associated with distance to goal posts
            double goal_post_distance_weight = 0.0;

            /// @brief Constraint on the maximum change in state
            Eigen::Vector3d change_limit = Eigen::Vector3d::Zero();

            /// @brief Normal optimisation - Relative tolerance on the optimisation parameters
            double normal_xtol_rel = 0.0;

            /// @brief Normal optimisation - Relative tolerance on the optimisation function value
            double normal_ftol_rel = 0.0;

            /// @brief Normal optimisation - Maximum number of evaluations for the optimisation
            size_t normal_maxeval = 0;

            /// @brief Normal optimisation - Algorithm to use
            nlopt::algorithm normal_algorithm{};

            /// @brief Uncertainty optimisation - Relative tolerance on the optimisation parameters
            double uncertainty_xtol_rel = 0.0;

            /// @brief Uncertainty optimisation - Relative tolerance on the optimisation function value
            double uncertainty_ftol_rel = 0.0;

            /// @brief Uncertainty optimisation - Maximum number of evaluations for the optimisation
            size_t uncertainty_maxeval = 0;

            /// @brief Algorithm to use when localisation is uncertain
            nlopt::algorithm uncertainty_algorithm{};

            /// @brief Goal error tolerance [m]
            double goal_post_error_tolerance = 0.0;

            /// @brief Maximum distance for landmark association
            double max_association_distance = 0.0;

            /// @brief Cost for a point being outside of the field
            double out_of_field_cost = 0.0;

            /// @brief When this is enabled, the field localisation will reset if the cost is too high
            bool reset_on_cost = false;
            /// @brief Cost threshold for resetting the filter
            double cost_threshold = 0.0;
            /// @brief Reset delay in seconds
            int reset_delay = 0;
            /// @brief Maximum number of times the cost can be over the threshold before resetting
            int max_over_cost = 0;
            /// @brief Step size for the grid search during uncertainty reset
            double step_size = 0.0;
            /// @brief The window size for the local search during uncertainty reset
            double window_size = 0.0;
            /// @brief Number of yaw angles to try during uncertainty reset
            int num_angles = 0;

            /// @brief Exponential filter smoothing factor for each state component (0 < alpha <= 1)
            /// @brief [x, y, theta] - Higher values = more responsive, Lower values = more smoothed
            Eigen::Vector3d alpha = Eigen::Vector3d::Zero();

            /// @brief Number of accepted measurements since the last reset before the pose is trusted
            int min_localised_measurements = 0;
        } cfg;

        /// @brief State vector (x,y,yaw) of the Hfw transform
        Eigen::Vector3d state = Eigen::Vector3d::Zero();

        /// @brief Filtered state vector using exponential filter
        Eigen::Vector3d filtered_state = Eigen::Vector3d::Zero();

        /// @brief Bool indicating if this is the first measurement
        bool first_measurement = true;

        /// @brief Field line distance map (encodes the minimum distance to a field line)
        OccupancyMap<double> fieldline_distance_map;

        /// @brief List of landmarks (field intersections rLFf) in field space
        std::vector<Landmark> landmarks;

        /// @brief Positions of our own goal's posts
        GoalPost own_goal_posts;
        /// @brief Positions of the opponent's goal posts
        GoalPost opp_goal_posts;

        /// @brief Expected goal post width
        double expected_goal_post_distance = 0.0;

        /// @brief Bool indicating where or not this is the first update
        bool startup = true;

        /// @brief Bool indicating the pose estimate is trusted (enough accepted measurements since the last reset)
        bool localised = false;

        /// @brief Number of accepted measurements since the last reset
        int num_accepted = 0;

        /// @brief The last Hfw this module estimated, compared against ground truth when it arrives
        std::optional<Eigen::Isometry3d> estimate_Hfw;

        /// @brief When RobotPoseGroundTruth was last received
        NUClear::clock::time_point last_ground_truth{};

        /// @brief Variance reported with ground truth, near zero because the source knows the true state, but above
        /// zero so the covariance stays invertible
        static constexpr double GROUND_TRUTH_VARIANCE = 1e-6;

        /// @brief Whether Field is currently coming from ground truth, so the switch is only logged once
        bool using_ground_truth = false;

        /// @brief Whether ground truth replaces the estimate: it is enabled in config and has arrived recently
        [[nodiscard]] bool ground_truth_in_use() const;

    public:
        /// @brief Called by the powerplant to build and setup the FieldLocalisationNLopt reactor.
        explicit FieldLocalisationNLopt(std::unique_ptr<NUClear::Environment> environment);

        /// @brief The last time the field localisation was reset
        NUClear::clock::time_point last_reset = NUClear::clock::now();

        /// @brief The last certain state of the robot (used for uncertainty reset)
        Eigen::Vector3d last_certain_state = Eigen::Vector3d::Zero();

        /// @brief Number of times the cost has been over the threshold
        int num_over_cost = 0;


        /**
         * @brief Compute Hfw, homogenous transformation from world {w} to field {f} space from state vector (x,y,theta)
         * @param state The state vector (x,y,theta)
         * @return Hfw, the homogenous transformation matrix from world {w} to field {f} space
         */
        Eigen::Isometry3d compute_Hfw(const Eigen::Vector3d& state);

        /**
         * @brief Graph the optimiser state and the estimated torso position
         * @param Hfw Computed Hfw
         * @param Htw Torso to world transform from Sensors
         */
        void debug_field_localisation(const Eigen::Isometry3d& Hfw, const Eigen::Isometry3d& Htw);

        /**
         * @brief Run the field line optimisation
         * @param initial_guess The initial guess for the optimisation
         * @param field_intersections The field intersections
         * @param goals The detected goals
         * @param uncertainty_optimisation Whether to use the uncertainty reset optimiser settings
         * @return Pair <optimisation solution (x,y,theta), final cost>
         */
        std::pair<Eigen::Vector3d, double> run_field_line_optimisation(const Eigen::Vector3d& initial_guess,
                                                                       const FieldIntersections& field_intersections,
                                                                       const std::shared_ptr<const Goals>& goals,
                                                                       bool uncertainty_optimisation = false);

        /**
         * @brief Compute goal post alignment cost for a proposed starting state.
         * This is used during startup when there are not enough field line intersections
         * but two goals are visible.
         */
        double goal_post_alignment_cost(const Eigen::Vector3d& state, const std::shared_ptr<const Goals>& goals);

        /**
         * @brief Perform data association between intersection observations and landmarks using nearest neighbour
         * @param field_intersections The field intersections
         * @param Hfw The homogenous transformation matrix from world {w} to field {f} space
         * @return Pairs of landmarks and corresponding field intersections (known landmark, intersection
         */
        std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> data_association(
            const FieldIntersections& field_intersections,
            const Eigen::Isometry3d& Hfw);

        /**
         * @brief Determines a new state by running a grid search and checking the cost of each hypothesis.
         * First, a local search is performed around the last certain state. If this does not find a low cost
         * hypothesis, a global search is performed on the half of the field that the robot is currently on, to reduce
         * computation and avoid the mirror field problem.
         *
         * @param fd The field description containing the field dimensions, in particular the field length and width.
         * @param field_intersections Field intersections, used to find the cost of hypotheses.
         * @param goals Goals, used to find the cost of hypotheses.
         * @param Hrw The homogenous transformation from world {w} to robot {r} space.
         */
        void uncertainty_reset(const FieldDescription& fd,
                               const FieldIntersections& field_intersections,
                               const std::shared_ptr<const Goals>& goals,
                               const Eigen::Isometry3d& Hrw);


        /**
         * @brief Perform data association between intersection observations and landmarks using the Hungarian algorithm
         *
         * @param field_intersections The field intersections
         * @param Hfw The homogenous transformation matrix from world {w} to field {f} space
         * @return std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> The associated pairs of field intersections
         * and landmarks
         */
        std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> hungarian_association(
            const FieldIntersections& field_intersections,
            const Eigen::Isometry3d& Hfw);

        /**
         * @brief Perform data association between intersection observations and landmarks using nearest neighbour
         *
         * @param field_intersections The field intersections
         * @param Hfw The homogenous transformation matrix from world {w} to field {f} space
         * @return std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> The associated pairs of field intersections
         * and landmarks
         */
        std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> greedy_association(
            const FieldIntersections& field_intersections,
            const Eigen::Isometry3d& Hfw);
    };
}  // namespace module::localisation

#endif  // MODULE_LOCALISATION_FIELDLOCALSATIONNLOPT_HPP
