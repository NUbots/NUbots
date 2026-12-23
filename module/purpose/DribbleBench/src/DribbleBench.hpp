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
#ifndef MODULE_PURPOSE_DRIBBLEBENCH_HPP
#define MODULE_PURPOSE_DRIBBLEBENCH_HPP

#include <Eigen/Geometry>
#include <map>
#include <nuclear>
#include <random>
#include <string>
#include <vector>

#include "extension/Behaviour.hpp"

namespace module::purpose {

    /// @brief Runs mjlab's dribble benchmarks (straight-line speed, figure of eight, walk -> dribble) on one robot in
    /// NUSim, through skill::RLSkills' ball skills, and prints the results. NUSim only: it steers and scores with
    /// the simulator's ground truth.
    class DribbleBench : public ::extension::behaviour::BehaviourReactor {
    public:
        explicit DribbleBench(std::unique_ptr<NUClear::Environment> environment);

    private:
        /// @brief The benchmarks
        enum class Kind { STRAIGHT, FIGURE8, WALK_TO_DRIBBLE };
        /// @brief The steps of a trial, from getting the robot up and facing the field to playing the ball
        enum class Phase { RECOVER, FACE, SETTLE, PLACE, HOLD, APPROACH, RUN, DONE };

        /// @brief One trial to run
        struct Trial {
            /// @brief The benchmark
            Kind kind;
            /// @brief Ball speed (m/s) for a straight line, or radius (m) for a figure of eight
            double value;
        };

        /// @brief Stores configuration values
        struct Config {
            /// @brief Ball speeds to dribble straight at (m/s)
            std::vector<double> speeds{};
            /// @brief Times to run each speed
            int straight_repeats = 2;
            /// @brief Radii of the figures of eight (m)
            std::vector<double> radii{};
            /// @brief Times to run each radius
            int figure8_repeats = 2;
            /// @brief Longest one circle may take (s)
            double figure8_circle_timeout = 40.0;
            /// @brief Times to walk up to a ball and dribble it
            int walk_repeats = 4;
            /// @brief Seed of the random placements and directions
            unsigned seed = 1;
        } cfg;

        /// @brief The trials to run
        std::vector<Trial> trials{};
        /// @brief Index of the trial in progress
        std::size_t trial = 0;
        /// @brief Step the trial is at
        Phase phase = Phase::RECOVER;
        /// @brief Time in the step (s)
        double phase_t = 0.0;
        /// @brief Source of the random placements and directions
        std::mt19937 rng{1};

        /// @brief The robot's x, y in the simulator's world {s} (m)
        Eigen::Vector2d robot{};
        /// @brief The torso's height (m)
        double robot_z = 0.5;
        /// @brief The robot's heading in {s} (rad)
        double robot_yaw = 0.0;
        /// @brief The ball's x, y in {s} (m)
        Eigen::Vector2d ball{};
        /// @brief Whether ground truth has arrived
        bool have_truth = false;
        /// @brief Whether the robot reports a fall
        bool fallen = false;
        /// @brief How long the robot has been upright (s)
        double upright_t = 0.0;

        // The trial in progress
        /// @brief Direction to dribble in, in {s}
        Eigen::Vector2d direction{};
        /// @brief Where the ball started the figure of eight, in {s} (m)
        Eigen::Vector2d origin{};
        /// @brief The robot's heading at the start of the figure of eight (rad)
        double frame_yaw = 0.0;
        /// @brief Whether the ball got away
        bool lost = false;
        /// @brief Whether the robot fell
        bool fell = false;
        /// @brief Why the trial ended early
        std::string why{};
        /// @brief How far along the direction the ball was when scoring began (m)
        double along_start = 0.0;
        /// @brief Distance to the ball at which the dribble takes over from the walk (m)
        double switch_at = 0.6;
        /// @brief Time spent walking up to the ball (s)
        double walk_t = 0.0;
        /// @brief Circle of the figure of eight: 0 is anticlockwise and 1 clockwise
        int side = 0;
        /// @brief Angle swept round the circle (rad)
        double swept = 0.0;
        /// @brief Angle of the ball round the circle at the last step (rad)
        double prev_angle = 0.0;
        /// @brief Whether the circle has only just begun
        bool fresh_circle = true;
        /// @brief Time on the circle (s)
        double circle_t = 0.0;
        /// @brief Furthest the ball got from the line (m)
        double err_max = 0.0;
        /// @brief Circles completed
        int circles_done = 0;

        /// @brief Rows of results for each benchmark, by its name
        std::map<std::string, std::vector<std::vector<double>>> results{};

        /// @brief Runs one step of the trial in progress
        void tick();
        /// @brief Sets up the scoring of the next trial
        void start_trial();
        /// @brief Records and logs the result of the trial
        void end_trial();
        /// @brief Moves the trial to a step
        void set_phase(Phase p);
        /// @brief Walks forward (m/s) while turning (rad/s)
        void walk(double vx, double wz);
        /// @brief Dribbles the ball at a velocity in {s} (m/s)
        void dribble(const Eigen::Vector2d& command_world);
        /// @brief Puts the ball at rest at a distance (m) and bearing (rad) from the robot
        void place_ball(double distance, double bearing);
        /// @brief Logs the results of every trial
        void summary();
    };

}  // namespace module::purpose

#endif  // MODULE_PURPOSE_DRIBBLEBENCH_HPP
