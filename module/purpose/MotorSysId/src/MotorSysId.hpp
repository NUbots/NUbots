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
#ifndef MODULE_PURPOSE_MOTORSYSID_HPP
#define MODULE_PURPOSE_MOTORSYSID_HPP

#include <array>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <nuclear>
#include <optional>
#include <string>
#include <termios.h>
#include <vector>

namespace module::purpose {

    /// Motor system identification for the K1: with the robot hanging, sends joint targets straight to the motors
    /// (BoosterLowCmd, in CUSTOM mode) following a fixed plan of steps, chirps and ramps, one joint at a time, and
    /// records the commands and the motors' response. See README.md.
    class MotorSysId : public NUClear::Reactor {
    public:
        explicit MotorSysId(std::unique_ptr<NUClear::Environment> environment);

        static constexpr std::size_t N = 22;
        using Joints                   = std::array<double, N>;

    private:
        /// One stretch of the plan
        struct Segment {
            std::string name{};      // test: start, rest, move, settle, steps, chirp, ramp, return, multisine
            int joint         = -1;  // JointIndexK1 index of the joint under test, -1 for none or several
            int block         = -1;  // which joint block of the plan it belongs to (for skipping)
            double duration   = 0;   // s
            double gain_scale = 1;   // kp and kd of the joints in `scaled` are multiplied by this
            std::vector<std::size_t> scaled{};
            std::string params{};                             // for the segment table
            std::function<void(double t, Joints& q)> target;  // the targets t s into the segment
        };

        struct Config {
            double command_rate_hz = 50.0;
            std::string output_directory{};
            double autostart_after   = -1.0;
            bool exit_when_done      = false;
            bool require_custom_mode = true;
            double mode_timeout      = 5.0;
            Joints kp{};
            Joints kd{};
            Joints home{};
            std::array<std::array<double, 2>, N> test_range{};
            std::vector<std::size_t> joints{};
            double start_ramp = 4.0, rest = 3.0, move = 1.5, settle = 1.0;
            std::vector<double> step_amplitudes{};
            double step_hold = 0.6;
            std::vector<double> step_gain_scales{};
            std::vector<int> step_repeats{};
            double chirp_f0 = 0.2, chirp_f1 = 8.0, chirp_duration = 20.0, chirp_amplitude = 0.5,
                   chirp_max_velocity = 4.0;
            double ramp_amplitude = 0.9, ramp_speed = 0.2;
            bool multisine_enabled    = true;
            double multisine_duration = 30.0, multisine_f0 = 0.2, multisine_f1 = 3.0, multisine_amplitude = 0.4;
            int multisine_components = 10;
            unsigned multisine_seed  = 1;
            Joints joint_lower{};
            Joints joint_upper{};
            double limit_margin        = 0.03;
            double max_temperature     = 70.0;
            double max_tracking_error  = 0.6;
            double tracking_error_time = 0.5;
            double sensor_timeout      = 0.25;
            double swing_settle_below  = 0.25;  // rad/s of torso rotation
            double swing_max_wait      = 10.0;  // s
        } cfg;

        enum class State { IDLE, ENTERING, RUNNING, PAUSED, DONE, DAMPED };

        // Plan
        void build_plan(const Joints& start);
        Joints sample(double& t_out);
        void begin();
        void start_segment();
        void pause(const std::string& why);
        void resume();
        void skip_joint();
        void finish_early();
        void damp();
        void key(int k);
        void print_keys();
        void status();

        // Output
        void open_output();
        void write_meta(bool final);
        void write_summary();
        void send(const Joints& q, const Joints& kp, const Joints& kd);

        // Terminal
        void enable_raw_terminal();
        void restore_terminal();

        State state = State::IDLE;
        std::vector<Segment> plan{};
        std::size_t seg = 0;    // the segment running
        double seg_t    = 0.0;  // s into it
        /// A smooth move inserted before carrying on from plan[resume_index] (after a skip or an early finish)
        std::optional<Segment> interlude{};
        std::size_t resume_index = 0;

        NUClear::clock::time_point started{};    // when the reactor started (autostart)
        NUClear::clock::time_point t0{};         // when the run started: every time written is relative to it
        NUClear::clock::time_point last_tick{};  // last control tick
        NUClear::clock::time_point next_send{};  // when the next command goes out
        NUClear::clock::time_point entering_since{};
        NUClear::clock::time_point last_status{};
        NUClear::clock::time_point done_since{};
        double run_time = 0.0;  // s of the plan played (pauses excluded)

        Joints last_q{};  // last target sent
        Joints last_kp{};
        Joints last_kd{};
        bool have_sent = false;
        Joints start_pose{};  // measured when the run starts
        Joints measured_q{};  // latest joint state
        bool have_measured = false;
        NUClear::clock::time_point last_sensors{};
        int last_mode = -1;                   // BoosterModeState, -1 until one arrives
        std::array<double, N> error_since{};  // when each joint's tracking error went over the limit (0: it is not)
        bool temperature_warned = false;
        bool finished_early     = false;  // q before the plan ran out
        /// How much the torso is swinging on the rope: the peak |gyro| over about the last second and a half (rad/s)
        double swing = 0.0;
        NUClear::clock::time_point last_swing{};
        double max_swing = 0.0;
        double waited    = 0.0;  // s a settle segment has been held past its length, waiting for the swing

        // Per-joint statistics for the summary, over the segments that test that joint
        struct Stats {
            double sq_error     = 0.0;
            double max_error    = 0.0;
            double max_torque   = 0.0;
            double max_speed    = 0.0;
            double max_temp     = 0.0;
            std::size_t samples = 0;
        };
        std::array<Stats, N> stats{};
        std::size_t state_rows   = 0;
        std::size_t command_rows = 0;

        // Output files
        std::filesystem::path out_dir{};
        std::ofstream state_file{};
        std::ofstream command_file{};
        std::ofstream segment_file{};
        std::mutex file_mutex{};
        NUClear::clock::time_point last_flush{};

        // Terminal
        bool raw_terminal = false;
        termios saved_termios{};
        ReactionHandle terminal_reader{};
        ReactionHandle control_loop{};
    };

}  // namespace module::purpose

#endif  // MODULE_PURPOSE_MOTORSYSID_HPP
