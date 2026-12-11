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
#ifndef MODULE_TOOLS_KEEPERSHOTBENCHMARK_HPP
#define MODULE_TOOLS_KEEPERSHOTBENCHMARK_HPP

#include <Eigen/Core>
#include <fstream>
#include <nuclear>
#include <random>
#include <string>

#include "extension/Behaviour.hpp"

namespace module::tools {

    /// Rolls shots at a goalkeeper in NUSim (over rt/nusim/ball_command) and scores each against NUSim's
    /// ground truth. It also drives the keeper like purpose::Goalie would while defending: skill::Keep, the
    /// head on the ball, and fall recovery. Launch NUSim with `--keyframe goalie` (keeper in front of the -x goal).
    class KeeperShotBenchmark : public ::extension::behaviour::BehaviourReactor {
    private:
        struct Config {
            /// Goal line x and mouth inner half-width, in NUSim's world (m)
            double goal_x          = -7.0;
            double goal_half_width = 1.25;
            double ball_radius     = 0.11;
            /// Shot generation (matches the mjlab goalkeeper task's ranges)
            Eigen::Vector2d distance{2.0, 5.0};
            Eigen::Vector2d angle{-0.8, 0.8};
            Eigen::Vector2d speed{1.5, 4.0};
            double target_spread = 1.1;
            /// Seconds the ball rests at the shot spot before it is rolled
            double hold_time = 1.5;
            /// Seconds after a shot resolves (or the keeper gets up) before the next one is placed
            double rest_time       = 2.0;
            double max_flight_time = 5.0;
            /// A shot counts as touched once the ball's direction turns by this much (rad) or it speeds up
            double deflection_angle = 0.35;
            /// Trunk below this height (m) counts as a fall
            double fallen_height = 0.35;
            int num_shots        = 50;
            unsigned int seed    = 1;
            std::string csv_path = "keeper_shots.csv";
            /// Per-tick perception log (what the keeper believes vs NUSim's truth); empty for none
            std::string perception_csv_path = "";
            /// Yaw from NUSim's world to the field frame {f} (our goal on +x)
            double world_to_field_yaw = M_PI;
        } cfg;
        std::ofstream perception_csv;
        NUClear::clock::time_point last_perception_row{};
        /// Latest raw detection (what skill::Keep holds), world frame
        Eigen::Vector3d raw_rBWw = Eigen::Vector3d::Constant(NAN);
        NUClear::clock::time_point raw_time{};
        int raw_count = 0;

        enum class Phase { WAIT_START, PLACED, IN_FLIGHT, RESTING, DONE };
        Phase phase = Phase::WAIT_START;
        NUClear::clock::time_point phase_since{};

        int shot                         = 0;
        Eigen::Vector2d start            = Eigen::Vector2d::Zero();
        Eigen::Vector2d target           = Eigen::Vector2d::Zero();
        double launch_speed              = 0.0;
        bool on_target                   = false;
        bool touched                     = false;
        bool fell                        = false;
        Eigen::Vector2d launch_direction = Eigen::Vector2d::UnitX();
        double peak_speed                = 0.0;
        double keeper_y_at_launch        = 0.0;

        int n_on_target = 0, n_saved = 0, n_conceded = 0, n_stopped = 0, n_wide = 0, n_falls = 0;
        /// Falls at any time (also between shots), counted on the way down
        int n_falls_total = 0;
        bool was_down     = false;

        std::mt19937 rng;
        std::ofstream csv;

        void place_next_shot();
        void finish_shot(const std::string& outcome, const Eigen::Vector2d& ball, double t_flight);

    public:
        explicit KeeperShotBenchmark(std::unique_ptr<NUClear::Environment> environment);
    };

}  // namespace module::tools

#endif  // MODULE_TOOLS_KEEPERSHOTBENCHMARK_HPP
