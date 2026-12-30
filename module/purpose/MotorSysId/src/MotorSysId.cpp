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
#include "MotorSysId.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fmt/format.h>
#include <fmt/ranges.h>
#include <json.hpp>
#include <poll.h>
#include <random>
#include <unistd.h>

#include "extension/Configuration.hpp"

#include "message/booster/BoosterLowCmd.hpp"
#include "message/booster/BoosterMode.hpp"
#include "message/booster/BoosterModeState.hpp"
#include "message/platform/RawSensors.hpp"

namespace module::purpose {

    using extension::Configuration;
    using message::booster::BoosterLowCmd;
    using message::booster::BoosterMode;
    using message::booster::BoosterModeState;
    using message::booster::K1Mode;
    using message::platform::RawSensors;

    namespace {

        /// A key press from the terminal, handled in one synced reaction
        struct KeyPress {
            int key;
        };

        /// Joint names in the Booster SDK JointIndexK1 order, the order of every array here and in the output
        constexpr std::array<const char*, MotorSysId::N> JOINT_NAMES = {
            "head_yaw",         "head_pitch",      "l_shoulder_pitch", "l_shoulder_roll", "l_elbow",     "l_elbow_yaw",
            "r_shoulder_pitch", "r_shoulder_roll", "r_elbow",          "r_elbow_yaw",     "l_hip_pitch", "l_hip_roll",
            "l_hip_yaw",        "l_knee",          "l_ankle_pitch",    "l_ankle_roll",    "r_hip_pitch", "r_hip_roll",
            "r_hip_yaw",        "r_knee",          "r_ankle_pitch",    "r_ankle_roll"};

        /// RawSensors servo of each joint, in JointIndexK1 order (platform::Booster::HardwareIO fills these)
        using ServoMember                                   = RawSensors::Servo RawSensors::Servos::*;
        const std::array<ServoMember, MotorSysId::N> SERVOS = {
            &RawSensors::Servos::head_pan,         &RawSensors::Servos::head_tilt,
            &RawSensors::Servos::l_shoulder_pitch, &RawSensors::Servos::l_shoulder_roll,
            &RawSensors::Servos::l_elbow,          &RawSensors::Servos::l_elbow_yaw,
            &RawSensors::Servos::r_shoulder_pitch, &RawSensors::Servos::r_shoulder_roll,
            &RawSensors::Servos::r_elbow,          &RawSensors::Servos::r_elbow_yaw,
            &RawSensors::Servos::l_hip_pitch,      &RawSensors::Servos::l_hip_roll,
            &RawSensors::Servos::l_hip_yaw,        &RawSensors::Servos::l_knee,
            &RawSensors::Servos::l_ankle_pitch,    &RawSensors::Servos::l_ankle_roll,
            &RawSensors::Servos::r_hip_pitch,      &RawSensors::Servos::r_hip_roll,
            &RawSensors::Servos::r_hip_yaw,        &RawSensors::Servos::r_knee,
            &RawSensors::Servos::r_ankle_pitch,    &RawSensors::Servos::r_ankle_roll};

        /// The leg joints, JointIndexK1 10 to 21
        constexpr std::array<std::size_t, 12> LEG_JOINTS = {10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21};

        /// Tests that exercise the joint under test (the summary's statistics cover these)
        bool is_test(const std::string& name) {
            return name == "steps" || name == "chirp" || name == "ramp" || name == "multisine";
        }

        double seconds(NUClear::clock::duration d) {
            return std::chrono::duration<double>(d).count();
        }

        /// 0 to 1 with zero slope at both ends
        double smooth(double s) {
            s = std::clamp(s, 0.0, 1.0);
            return 0.5 - 0.5 * std::cos(M_PI * s);
        }

        /// Fades a signal in over the first `fade` s and out over the last
        double window(double t, double duration, double fade) {
            return smooth(std::min(t, duration - t) / fade);
        }

        std::size_t joint_index(const std::string& name) {
            for (std::size_t j = 0; j < MotorSysId::N; ++j) {
                if (name == JOINT_NAMES[j]) {
                    return j;
                }
            }
            throw std::runtime_error("MotorSysId.yaml: unknown joint " + name);
        }

        MotorSysId::Joints joint_array(const Configuration& node, const std::string& key) {
            const auto values = node.as<std::vector<double>>();
            if (values.size() != MotorSysId::N) {
                throw std::runtime_error(
                    fmt::format("MotorSysId.yaml: {} must have {} entries (JointIndexK1 order)", key, MotorSysId::N));
            }
            MotorSysId::Joints out{};
            std::copy(values.begin(), values.end(), out.begin());
            return out;
        }

        template <typename T>
        void write_floats(std::ofstream& file, const std::vector<T>& row) {
            std::vector<float> f(row.begin(), row.end());
            file.write(reinterpret_cast<const char*>(f.data()), static_cast<std::streamsize>(f.size() * sizeof(float)));
        }

    }  // namespace

    MotorSysId::MotorSysId(std::unique_ptr<NUClear::Environment> environment) : Reactor(std::move(environment)) {

        on<Configuration, Sync<MotorSysId>>("MotorSysId.yaml").then([this](const Configuration& config) {
            log_level               = config["log_level"].as<NUClear::LogLevel>();
            cfg.command_rate_hz     = config["command_rate_hz"].as<double>();
            cfg.output_directory    = config["output_directory"].as<std::string>();
            cfg.autostart_after     = config["autostart_after"].as<double>();
            cfg.exit_when_done      = config["exit_when_done"].as<bool>();
            cfg.require_custom_mode = config["require_custom_mode"].as<bool>();
            cfg.mode_timeout        = config["mode_timeout"].as<double>();
            cfg.kp                  = joint_array(config["kp"], "kp");
            cfg.kd                  = joint_array(config["kd"], "kd");
            cfg.home                = joint_array(config["home"], "home");
            for (std::size_t j = 0; j < N; ++j) {
                const auto r = config["test_range"][JOINT_NAMES[j]].as<std::vector<double>>();
                if (r.size() != 2 || r[0] >= r[1]) {
                    throw std::runtime_error(
                        fmt::format("MotorSysId.yaml: test_range {} must be [low, high]", JOINT_NAMES[j]));
                }
                cfg.test_range[j] = {r[0], r[1]};
            }
            cfg.joints.clear();
            for (const auto& name : config["joints"].as<std::vector<std::string>>()) {
                cfg.joints.push_back(joint_index(name));
            }
            cfg.start_ramp           = config["timing"]["start_ramp"].as<double>();
            cfg.rest                 = config["timing"]["rest"].as<double>();
            cfg.move                 = config["timing"]["move"].as<double>();
            cfg.settle               = config["timing"]["settle"].as<double>();
            cfg.step_amplitudes      = config["steps"]["amplitudes"].as<std::vector<double>>();
            cfg.step_hold            = config["steps"]["hold"].as<double>();
            cfg.step_gain_scales     = config["steps"]["gain_scales"].as<std::vector<double>>();
            cfg.step_repeats         = config["steps"]["repeats"].as<std::vector<int>>();
            cfg.chirp_f0             = config["chirp"]["f0"].as<double>();
            cfg.chirp_f1             = config["chirp"]["f1"].as<double>();
            cfg.chirp_duration       = config["chirp"]["duration"].as<double>();
            cfg.chirp_amplitude      = config["chirp"]["amplitude"].as<double>();
            cfg.chirp_max_velocity   = config["chirp"]["max_velocity"].as<double>();
            cfg.ramp_amplitude       = config["ramp"]["amplitude"].as<double>();
            cfg.ramp_speed           = config["ramp"]["speed"].as<double>();
            cfg.multisine_enabled    = config["multisine"]["enabled"].as<bool>();
            cfg.multisine_duration   = config["multisine"]["duration"].as<double>();
            cfg.multisine_f0         = config["multisine"]["f0"].as<double>();
            cfg.multisine_f1         = config["multisine"]["f1"].as<double>();
            cfg.multisine_components = config["multisine"]["components"].as<int>();
            cfg.multisine_amplitude  = config["multisine"]["amplitude"].as<double>();
            cfg.multisine_seed       = config["multisine"]["seed"].as<unsigned>();
            cfg.joint_lower          = joint_array(config["safety"]["joint_lower"], "safety.joint_lower");
            cfg.joint_upper          = joint_array(config["safety"]["joint_upper"], "safety.joint_upper");
            cfg.limit_margin         = config["safety"]["limit_margin"].as<double>();
            cfg.max_temperature      = config["safety"]["max_temperature"].as<double>();
            cfg.max_tracking_error   = config["safety"]["max_tracking_error"].as<double>();
            cfg.tracking_error_time  = config["safety"]["tracking_error_time"].as<double>();
            cfg.sensor_timeout       = config["safety"]["sensor_timeout"].as<double>();
            cfg.swing_settle_below   = config["swing"]["settle_below"].as<double>();
            cfg.swing_max_wait       = config["swing"]["max_wait"].as<double>();

            if (cfg.step_repeats.size() != cfg.step_gain_scales.size()) {
                throw std::runtime_error("MotorSysId.yaml: steps.repeats needs one entry per steps.gain_scales");
            }
            if (cfg.command_rate_hz <= 0 || cfg.command_rate_hz > 500) {
                throw std::runtime_error("MotorSysId.yaml: command_rate_hz must be in (0, 500]");
            }
            for (std::size_t j = 0; j < N; ++j) {
                const double lo = cfg.joint_lower[j] + cfg.limit_margin;
                const double hi = cfg.joint_upper[j] - cfg.limit_margin;
                if (cfg.test_range[j][0] < lo || cfg.test_range[j][1] > hi) {
                    throw std::runtime_error(
                        fmt::format("MotorSysId.yaml: test_range {} [{}, {}] is not inside the joint limits less "
                                    "the margin [{:.3f}, {:.3f}]",
                                    JOINT_NAMES[j],
                                    cfg.test_range[j][0],
                                    cfg.test_range[j][1],
                                    lo,
                                    hi));
                }
            }
            // The plan is built when the run starts, from the joint state then; until then, show how long it is
            if (state == State::IDLE) {
                build_plan(cfg.home);
                double total = 0.0;
                for (const auto& s : plan) {
                    total += s.duration;
                }
                log<INFO>(fmt::format("Plan: {} joints, {} segments, {:.0f} min {:02.0f} s",
                                      cfg.joints.size(),
                                      plan.size(),
                                      std::floor(total / 60.0),
                                      std::fmod(total, 60.0)));
            }
        });

        on<Startup, Sync<MotorSysId>>().then([this] {
            started = NUClear::clock::now();
            enable_raw_terminal();
            print_keys();
            if (cfg.autostart_after >= 0) {
                log<INFO>(fmt::format("Starting by itself in {:.0f} s", cfg.autostart_after));
            }
        });

        // Read the terminal one key at a time. Polls, so that it returns and the reactor can shut down.
        terminal_reader = on<Always>().then([this] {
            pollfd pfd{STDIN_FILENO, POLLIN, 0};
            if (::poll(&pfd, 1, 100) > 0 && (pfd.revents & POLLIN) != 0) {
                char c = 0;
                if (::read(STDIN_FILENO, &c, 1) == 1) {
                    emit(std::make_unique<KeyPress>(KeyPress{c}));
                }
            }
        });
        terminal_reader.disable();

        on<Trigger<KeyPress>, Sync<MotorSysId>>().then([this](const KeyPress& press) { key(press.key); });

        on<Trigger<BoosterModeState>, Sync<MotorSysId>>().then([this](const BoosterModeState& mode) {
            const int previous = last_mode;
            last_mode          = static_cast<int>(mode.mode);
            if (state == State::RUNNING && previous == static_cast<int>(K1Mode::CUSTOM)
                && last_mode != static_cast<int>(K1Mode::CUSTOM)) {
                pause(fmt::format("the robot left CUSTOM mode (now {}): commands are not reaching the motors",
                                  last_mode));
            }
        });

        on<Trigger<RawSensors>, Sync<MotorSysId>>().then([this](const RawSensors& sensors) {
            const auto now = NUClear::clock::now();
            last_sensors   = now;
            for (std::size_t j = 0; j < N; ++j) {
                measured_q[j] = (sensors.servo.*SERVOS[j]).present_position;
            }
            have_measured = true;

            // Swing on the rope: a peak of |gyro| decaying with a 1.5 s time constant, so a pendulum swing (about a
            // second per period) reads at least half its amplitude between peaks
            const double gyro = sensors.gyroscope.norm();
            const double dts =
                last_swing == NUClear::clock::time_point{} ? 0.0 : std::max(0.0, seconds(now - last_swing));
            last_swing = now;
            swing      = std::max(gyro, swing * std::exp(-dts / 1.5));

            if (state == State::IDLE) {
                return;
            }
            max_swing = std::max(max_swing, gyro);

            // Record every sample from the start of the run
            {
                std::vector<double> row;
                row.reserve(98);
                row.push_back(seconds(sensors.timestamp - t0));
                for (const auto member : SERVOS) {
                    row.push_back((sensors.servo.*member).present_position);
                }
                for (const auto member : SERVOS) {
                    row.push_back((sensors.servo.*member).present_velocity);
                }
                for (const auto member : SERVOS) {
                    row.push_back((sensors.servo.*member).present_current);  // Booster's tau_est (N m)
                }
                for (const auto member : SERVOS) {
                    row.push_back((sensors.servo.*member).temperature);
                }
                for (int k = 0; k < 3; ++k) {
                    row.push_back(sensors.accelerometer[k]);
                }
                for (int k = 0; k < 3; ++k) {
                    row.push_back(sensors.gyroscope[k]);
                }
                for (int k = 0; k < 3; ++k) {
                    row.push_back(sensors.imu_rpy[k]);
                }
                std::lock_guard<std::mutex> lock(file_mutex);
                if (state_file.is_open()) {
                    write_floats(state_file, row);
                    ++state_rows;
                }
            }

            if (state != State::RUNNING || !have_sent) {
                return;
            }

            // Statistics of the joint under test
            const Segment* s = interlude ? &*interlude : (seg < plan.size() ? &plan[seg] : nullptr);
            if (s != nullptr && is_test(s->name)) {
                std::vector<std::size_t> tested;
                if (s->joint >= 0) {
                    tested.push_back(static_cast<std::size_t>(s->joint));
                }
                else if (s->name == "multisine") {
                    tested.assign(LEG_JOINTS.begin(), LEG_JOINTS.end());
                }
                for (const std::size_t j : tested) {
                    const auto& servo = sensors.servo.*SERVOS[j];
                    const double e    = std::abs(servo.present_position - last_q[j]);
                    auto& st          = stats[j];
                    st.sq_error += e * e;
                    st.max_error  = std::max(st.max_error, e);
                    st.max_torque = std::max(st.max_torque, static_cast<double>(std::abs(servo.present_current)));
                    st.max_speed  = std::max(st.max_speed, static_cast<double>(std::abs(servo.present_velocity)));
                    ++st.samples;
                }
            }

            // Temperature
            double hottest      = 0.0;
            std::size_t hot_one = 0;
            for (std::size_t j = 0; j < N; ++j) {
                const double temp = (sensors.servo.*SERVOS[j]).temperature;
                stats[j].max_temp = std::max(stats[j].max_temp, temp);
                if (temp > hottest) {
                    hottest = temp;
                    hot_one = j;
                }
            }
            if (hottest >= cfg.max_temperature && !temperature_warned) {
                temperature_warned = true;
                pause(fmt::format("{} is at {:.0f} C (limit {:.0f} C): let it cool, then space to carry on",
                                  JOINT_NAMES[hot_one],
                                  hottest,
                                  cfg.max_temperature));
                return;
            }
            if (hottest < cfg.max_temperature - 5.0) {
                temperature_warned = false;
            }

            // A joint held far from its target: caught on something, or a motor not following
            for (std::size_t j = 0; j < N; ++j) {
                const double e = std::abs(measured_q[j] - last_q[j]);
                if (e < cfg.max_tracking_error) {
                    error_since[j] = 0.0;
                    continue;
                }
                const double t = seconds(now - t0);
                if (error_since[j] == 0.0) {
                    error_since[j] = t;
                }
                else if (t - error_since[j] > cfg.tracking_error_time) {
                    error_since.fill(0.0);
                    pause(
                        fmt::format("{} has been {:.2f} rad from its target for {:.1f} s: is it caught on "
                                    "something? space to carry on, n to skip this joint",
                                    JOINT_NAMES[j],
                                    e,
                                    cfg.tracking_error_time));
                    return;
                }
            }
        });

        // The control loop. Runs fast; sends a new target at command_rate_hz.
        control_loop =
            on<Every<500, Per<std::chrono::seconds>>, Single, Sync<MotorSysId>, Priority::HIGH>().then([this] {
                const auto now = NUClear::clock::now();
                double dt      = last_tick == NUClear::clock::time_point{} ? 0.0 : seconds(now - last_tick);
                last_tick      = now;
                dt             = std::min(dt, 0.05);

                switch (state) {
                    case State::IDLE:
                        if (cfg.autostart_after >= 0 && seconds(now - started) > cfg.autostart_after && have_measured) {
                            begin();
                        }
                        return;

                    case State::ENTERING:
                        if (last_mode == static_cast<int>(K1Mode::CUSTOM)) {
                            log<INFO>("The robot is in CUSTOM mode: starting");
                            state = State::RUNNING;
                            start_segment();
                        }
                        else if (seconds(now - entering_since) > cfg.mode_timeout) {
                            if (cfg.require_custom_mode) {
                                log<ERROR>(
                                    fmt::format("The robot has not reported CUSTOM mode after {:.0f} s (mode {}): "
                                                "not moving. Is the robot on and connected? q to quit.",
                                                cfg.mode_timeout,
                                                last_mode));
                                auto mode  = std::make_unique<BoosterMode>();
                                mode->mode = K1Mode::PREP;
                                emit(std::move(mode));
                                write_meta(true);
                                state = State::IDLE;
                                return;
                            }
                            log<WARN>("No CUSTOM mode report (simulator?): starting anyway");
                            state = State::RUNNING;
                            start_segment();
                        }
                        break;

                    case State::RUNNING: {
                        if (seconds(now - last_sensors) > cfg.sensor_timeout) {
                            pause(
                                fmt::format("no joint state from the robot for {:.2f} s", seconds(now - last_sensors)));
                            break;
                        }
                        seg_t += dt;
                        run_time += dt;
                        while (state == State::RUNNING) {
                            const Segment& s = interlude ? *interlude : plan[seg];
                            if (seg_t < s.duration) {
                                break;
                            }
                            // Before a joint's tests, hold still until the robot stops swinging on the rope
                            if (s.name == "settle" && !interlude && swing > cfg.swing_settle_below
                                && waited < cfg.swing_max_wait) {
                                if (waited == 0.0) {
                                    log<INFO>(
                                        fmt::format("Waiting for the swing to settle ({:.2f} rad/s, below "
                                                    "{:.2f} wanted, at most {:.0f} s)",
                                                    swing,
                                                    cfg.swing_settle_below,
                                                    cfg.swing_max_wait));
                                }
                                waited += seg_t - s.duration;
                                seg_t = s.duration;
                                if (waited >= cfg.swing_max_wait) {
                                    log<INFO>(fmt::format("Still swinging ({:.2f} rad/s) after {:.0f} s: carrying on",
                                                          swing,
                                                          cfg.swing_max_wait));
                                }
                                break;
                            }
                            // Record the segment just finished
                            {
                                std::lock_guard<std::mutex> lock(file_mutex);
                                if (segment_file.is_open()) {
                                    segment_file << fmt::format("{},{},{},{},{},{:.4f},{:.4f},{},\"{}\"\n",
                                                                interlude ? -1 : static_cast<int>(seg),
                                                                s.name,
                                                                s.joint,
                                                                s.joint >= 0 ? JOINT_NAMES[s.joint] : "",
                                                                s.block,
                                                                seconds(now - t0) - s.duration - waited,
                                                                seconds(now - t0),
                                                                s.gain_scale,
                                                                waited > 0.0 ? fmt::format("{}waited {:.1f} s for the "
                                                                                           "swing to settle",
                                                                                           s.params.empty() ? "" : "; ",
                                                                                           waited)
                                                                             : s.params);
                                }
                            }
                            seg_t -= s.duration;
                            waited = 0.0;
                            if (interlude) {
                                interlude.reset();
                                seg = resume_index;
                            }
                            else {
                                ++seg;
                            }
                            if (seg >= plan.size()) {
                                state      = State::DONE;
                                done_since = now;
                                log<INFO>("Finished: holding the home pose. q to quit.");
                                write_summary();
                                write_meta(true);
                                break;
                            }
                            start_segment();
                        }
                        if (now - last_status > std::chrono::seconds(10)) {
                            status();
                        }
                        break;
                    }

                    case State::PAUSED: break;

                    case State::DONE:
                        if (cfg.exit_when_done && seconds(now - done_since) > 3.0) {
                            powerplant.shutdown();
                        }
                        break;

                    case State::DAMPED: return;
                }

                if (state == State::IDLE || state == State::DAMPED || now < next_send) {
                    return;
                }
                const auto period = std::chrono::duration_cast<NUClear::clock::duration>(
                    std::chrono::duration<double>(1.0 / cfg.command_rate_hz));
                next_send += period;
                if (next_send <= now) {
                    next_send = now + period;
                }

                Joints q  = last_q;
                Joints kp = cfg.kp;
                Joints kd = cfg.kd;
                if (state == State::ENTERING) {
                    q = start_pose;
                }
                else if (state == State::PAUSED) {
                    kp = last_kp;
                    kd = last_kd;
                }
                else if (state == State::DONE) {
                    q = cfg.home;
                }
                else {
                    const Segment& s = interlude ? *interlude : plan[seg];
                    s.target(std::clamp(seg_t, 0.0, s.duration), q);
                    for (const std::size_t j : s.scaled) {
                        kp[j] *= s.gain_scale;
                        kd[j] *= s.gain_scale;
                    }
                }
                send(q, kp, kd);
            });

        on<Shutdown, Sync<MotorSysId>>().then([this] {
            if (state != State::IDLE && state != State::DONE && state != State::DAMPED) {
                log<WARN>("Shutting down mid-run");
                write_summary();
                write_meta(true);
            }
            {
                std::lock_guard<std::mutex> lock(file_mutex);
                state_file.close();
                command_file.close();
                segment_file.close();
            }
            restore_terminal();
        });
    }

    void MotorSysId::build_plan(const Joints& start) {
        plan.clear();
        const Joints home = cfg.home;

        const auto hold = [](const Joints& pose) { return [pose](double /*t*/, Joints& q) { q = pose; }; };
        const auto move = [](const Joints& a, const Joints& b, double duration) {
            return [a, b, duration](double t, Joints& q) {
                const double s = smooth(duration > 0 ? t / duration : 1.0);
                for (std::size_t i = 0; i < N; ++i) {
                    q[i] = a[i] + s * (b[i] - a[i]);
                }
            };
        };
        const auto add = [this](const std::string& name,
                                int joint,
                                int block,
                                double duration,
                                std::function<void(double, Joints&)> target,
                                double gain_scale               = 1.0,
                                std::vector<std::size_t> scaled = {},
                                const std::string& params       = "") {
            Segment s;
            s.name       = name;
            s.joint      = joint;
            s.block      = block;
            s.duration   = duration;
            s.gain_scale = gain_scale;
            s.scaled     = std::move(scaled);
            s.params     = params;
            s.target     = std::move(target);
            plan.push_back(std::move(s));
        };

        add("start", -1, -1, cfg.start_ramp, move(start, home, cfg.start_ramp));
        add("rest", -1, -1, cfg.rest, hold(home));

        int block = 0;
        for (const std::size_t j : cfg.joints) {
            const double c = 0.5 * (cfg.test_range[j][0] + cfg.test_range[j][1]);
            const double h = 0.5 * (cfg.test_range[j][1] - cfg.test_range[j][0]);
            Joints at_c    = home;
            at_c[j]        = c;
            const int ji   = static_cast<int>(j);

            add("move", ji, block, cfg.move, move(home, at_c, cfg.move));
            add("settle", ji, block, cfg.settle, hold(at_c));

            // Steps: up by a, down to -a, back to the middle, for each amplitude
            for (std::size_t k = 0; k < cfg.step_gain_scales.size(); ++k) {
                std::vector<double> levels;
                for (int r = 0; r < cfg.step_repeats[k]; ++r) {
                    for (const double a : cfg.step_amplitudes) {
                        levels.push_back(c + a * h);
                        levels.push_back(c - a * h);
                        levels.push_back(c);
                    }
                }
                if (levels.empty()) {
                    continue;
                }
                const double hold_t = cfg.step_hold;
                add(
                    "steps",
                    ji,
                    block,
                    hold_t * static_cast<double>(levels.size()),
                    [at_c, j, levels, hold_t](double t, Joints& q) {
                        q            = at_c;
                        const auto i = std::min(static_cast<std::size_t>(std::max(t, 0.0) / hold_t), levels.size() - 1);
                        q[j]         = levels[i];
                    },
                    cfg.step_gain_scales[k],
                    {j},
                    fmt::format("centre={:.4f} half_width={:.4f} hold={} repeats={} amplitudes={}",
                                c,
                                h,
                                hold_t,
                                cfg.step_repeats[k],
                                fmt::join(cfg.step_amplitudes, " ")));
            }

            // Chirp: f0 -> f1 exponentially, amplitude capped by the speed limit, faded in and out
            {
                const double f0 = cfg.chirp_f0, f1 = cfg.chirp_f1, T = cfg.chirp_duration;
                const double a0 = cfg.chirp_amplitude * h, vmax = cfg.chirp_max_velocity;
                const double rate = std::log(f1 / f0) / T;
                add(
                    "chirp",
                    ji,
                    block,
                    T,
                    [=](double t, Joints& q) {
                        q                  = at_c;
                        const double f     = f0 * std::exp(rate * t);
                        const double phase = 2.0 * M_PI * f0 * (std::exp(rate * t) - 1.0) / rate;
                        const double a     = std::min(a0, vmax / (2.0 * M_PI * f));
                        q[j]               = c + window(t, T, 0.5) * a * std::sin(phase);
                    },
                    1.0,
                    {},
                    fmt::format("centre={:.4f} f0={} f1={} amplitude={:.4f} max_velocity={}", c, f0, f1, a0, vmax));
            }

            // Ramp: middle -> +A -> -A -> middle at constant speed
            {
                const double a = cfg.ramp_amplitude * h, v = cfg.ramp_speed, t1 = a / v;
                add(
                    "ramp",
                    ji,
                    block,
                    4.0 * t1,
                    [=](double t, Joints& q) {
                        q = at_c;
                        double x;
                        if (t < t1) {
                            x = v * t;
                        }
                        else if (t < 3.0 * t1) {
                            x = a - v * (t - t1);
                        }
                        else {
                            x = -a + v * (t - 3.0 * t1);
                        }
                        q[j] = c + x;
                    },
                    1.0,
                    {},
                    fmt::format("centre={:.4f} amplitude={:.4f} speed={}", c, a, v));
            }

            add("return", ji, block, cfg.move, move(at_c, home, cfg.move));
            ++block;
        }

        // Every leg joint at once: a sum of sines per joint, random phases from a fixed seed
        if (cfg.multisine_enabled && cfg.multisine_components > 0) {
            Joints centres = home;
            Joints half{};
            for (const std::size_t j : LEG_JOINTS) {
                centres[j] = 0.5 * (cfg.test_range[j][0] + cfg.test_range[j][1]);
                half[j]    = 0.5 * (cfg.test_range[j][1] - cfg.test_range[j][0]);
            }
            const int K = cfg.multisine_components;
            std::vector<double> freqs(K);
            for (int k = 0; k < K; ++k) {
                const double s = K == 1 ? 0.0 : static_cast<double>(k) / static_cast<double>(K - 1);
                freqs[k]       = cfg.multisine_f0 * std::pow(cfg.multisine_f1 / cfg.multisine_f0, s);
            }
            std::mt19937 rng(cfg.multisine_seed);
            std::uniform_real_distribution<double> uniform(0.0, 2.0 * M_PI);
            std::array<std::vector<double>, N> phases{};
            Joints scale{};
            const double T = cfg.multisine_duration;
            for (const std::size_t j : LEG_JOINTS) {
                phases[j].resize(K);
                for (auto& p : phases[j]) {
                    p = uniform(rng);
                }
                // Scale so the peak over the segment is the requested amplitude
                double peak = 1e-9;
                for (double t = 0.0; t < T; t += 0.005) {
                    double x = 0.0;
                    for (int k = 0; k < K; ++k) {
                        x += std::sin(2.0 * M_PI * freqs[k] * t + phases[j][k]);
                    }
                    peak = std::max(peak, std::abs(x));
                }
                scale[j] = cfg.multisine_amplitude * half[j] / peak;
            }
            const int msb = block;
            add("move", -1, msb, cfg.move, move(home, centres, cfg.move));
            add("settle", -1, msb, cfg.settle, hold(centres));
            add(
                "multisine",
                -1,
                msb,
                T,
                [centres, freqs, phases, scale, T, K](double t, Joints& q) {
                    q              = centres;
                    const double w = window(t, T, 1.0);
                    for (const std::size_t j : LEG_JOINTS) {
                        double x = 0.0;
                        for (int k = 0; k < K; ++k) {
                            x += std::sin(2.0 * M_PI * freqs[k] * t + phases[j][k]);
                        }
                        q[j] = centres[j] + w * scale[j] * x;
                    }
                },
                1.0,
                {},
                fmt::format("legs f0={} f1={} components={} amplitude={} seed={}",
                            cfg.multisine_f0,
                            cfg.multisine_f1,
                            K,
                            cfg.multisine_amplitude,
                            cfg.multisine_seed));
            add("return", -1, msb, cfg.move, move(centres, home, cfg.move));
        }

        add("rest", -1, -1, cfg.rest, hold(home));
    }

    void MotorSysId::begin() {
        if (!have_measured) {
            log<WARN>("No joint state from the robot yet: is HardwareIO running and the robot on?");
            return;
        }
        const auto now = NUClear::clock::now();
        t0             = now;
        start_pose     = measured_q;
        last_q         = start_pose;
        last_kp        = cfg.kp;
        last_kd        = cfg.kd;
        build_plan(start_pose);
        seg      = 0;
        seg_t    = 0.0;
        run_time = 0.0;
        interlude.reset();
        finished_early = false;
        waited         = 0.0;
        max_swing      = 0.0;
        stats          = {};
        error_since.fill(0.0);
        open_output();
        write_meta(false);

        // Hold where the robot is before asking for CUSTOM, so the switch does not jump
        state          = State::ENTERING;
        entering_since = now;
        next_send      = now;
        send(start_pose, cfg.kp, cfg.kd);
        auto mode  = std::make_unique<BoosterMode>();
        mode->mode = K1Mode::CUSTOM;
        emit(std::move(mode));
        log<INFO>("Asked the robot for CUSTOM mode (low-level joint control)");
    }

    void MotorSysId::start_segment() {
        const Segment& s = interlude ? *interlude : plan[seg];
        const std::string who =
            s.joint >= 0 ? JOINT_NAMES[s.joint] : (s.name == "multisine" || s.block >= 0 ? "all legs" : "");
        std::string extra;
        if (s.gain_scale != 1.0) {
            extra = fmt::format(" at {} x gains", s.gain_scale);
        }
        log<INFO>(fmt::format("SYSID {}/{} {} {}{} ({:.1f} s)",
                              interlude ? std::string("-") : std::to_string(seg + 1),
                              plan.size(),
                              who,
                              s.name,
                              extra,
                              s.duration));
    }

    void MotorSysId::pause(const std::string& why) {
        if (state != State::RUNNING) {
            return;
        }
        state = State::PAUSED;
        log<WARN>("PAUSED: " + why);
        std::lock_guard<std::mutex> lock(file_mutex);
        if (segment_file.is_open()) {
            segment_file << fmt::format("-2,pause,-1,,-1,{:.4f},,1,\"{}\"\n", seconds(NUClear::clock::now() - t0), why);
        }
    }

    void MotorSysId::resume() {
        if (state != State::PAUSED) {
            return;
        }
        if (seconds(NUClear::clock::now() - last_sensors) > cfg.sensor_timeout) {
            log<WARN>("Still no joint state from the robot: not carrying on");
            return;
        }
        state = State::RUNNING;
        error_since.fill(0.0);
        log<INFO>("Carrying on");
        std::lock_guard<std::mutex> lock(file_mutex);
        if (segment_file.is_open()) {
            segment_file << fmt::format("-3,resume,-1,,-1,{:.4f},,1,\"\"\n", seconds(NUClear::clock::now() - t0));
        }
    }

    void MotorSysId::skip_joint() {
        if (state != State::RUNNING && state != State::PAUSED) {
            return;
        }
        const Segment& s = interlude ? *interlude : plan[seg];
        const int block  = interlude ? -1 : s.block;
        if (block < 0) {
            log<INFO>("Nothing to skip here");
            return;
        }
        std::size_t next = seg;
        while (next < plan.size() && plan[next].block == block) {
            ++next;
        }
        // Back to the home pose smoothly from wherever the targets are now, then the next block
        const Joints from = last_q;
        const Joints to   = cfg.home;
        const double T    = cfg.move;
        Segment back;
        back.name     = "skip_return";
        back.joint    = s.joint;
        back.block    = block;
        back.duration = T;
        back.target   = [from, to, T](double t, Joints& q) {
            const double a = smooth(t / T);
            for (std::size_t i = 0; i < N; ++i) {
                q[i] = from[i] + a * (to[i] - from[i]);
            }
        };
        interlude    = back;
        resume_index = next;
        seg_t        = 0.0;
        log<WARN>(fmt::format("Skipping {}", s.joint >= 0 ? JOINT_NAMES[s.joint] : "the leg multisine"));
        state = State::RUNNING;
        start_segment();
    }

    void MotorSysId::finish_early() {
        const Joints from = last_q;
        const Joints to   = cfg.home;
        const double T    = std::max(cfg.move, 2.0);
        Segment back;
        back.name     = "finish_return";
        back.duration = T;
        back.target   = [from, to, T](double t, Joints& q) {
            const double a = smooth(t / T);
            for (std::size_t i = 0; i < N; ++i) {
                q[i] = from[i] + a * (to[i] - from[i]);
            }
        };
        interlude      = back;
        resume_index   = plan.size();
        finished_early = true;
        seg_t          = 0.0;
        state          = State::RUNNING;
        log<WARN>("Finishing early: back to the home pose");
        start_segment();
    }

    void MotorSysId::damp() {
        auto mode  = std::make_unique<BoosterMode>();
        mode->mode = K1Mode::DAMP;
        emit(std::move(mode));
        if (state != State::IDLE && state != State::DONE && state != State::DAMPED) {
            write_summary();
            write_meta(true);
        }
        state = State::DAMPED;
        log<WARN>("DAMPING: the motors go limp. q to quit.");
    }

    void MotorSysId::key(int k) {
        switch (k) {
            case ' ':
                if (state == State::IDLE) {
                    begin();
                }
                else if (state == State::RUNNING) {
                    pause("space (space again to carry on)");
                }
                else if (state == State::PAUSED) {
                    resume();
                }
                break;
            case 'n': skip_joint(); break;
            case 'd': damp(); break;
            case 'q':
                if (state == State::RUNNING || state == State::PAUSED) {
                    finish_early();
                }
                else if (state != State::ENTERING) {
                    log<INFO>("Quitting");
                    powerplant.shutdown();
                }
                break;
            case 's': status(); break;
            case 'h':
            case '?': print_keys(); break;
            default: break;
        }
    }

    void MotorSysId::print_keys() {
        log<INFO>(
            "Keys: space start / pause / carry on   n skip this joint   s status   q finish (back to the home "
            "pose; q again quits)   d DAMP NOW (motors limp)   h keys");
        if (state == State::IDLE) {
            log<INFO>("The robot must be HANGING with its feet clear of everything. Press space to start.");
        }
    }

    void MotorSysId::status() {
        last_status  = NUClear::clock::now();
        double total = 0.0;
        for (const auto& s : plan) {
            total += s.duration;
        }
        double hottest = 0.0;
        for (const auto& st : stats) {
            hottest = std::max(hottest, st.max_temp);
        }
        const Segment* s = interlude ? &*interlude : (seg < plan.size() ? &plan[seg] : nullptr);
        log<INFO>(fmt::format(
            "Status: {:.0f}/{:.0f} s of the plan{}{}, hottest motor so far {:.0f} C, swing {:.2f} rad/s (max "
            "{:.2f}), {} state and {} command samples written",
            run_time,
            total,
            s != nullptr ? fmt::format(", now {} {}", s->joint >= 0 ? JOINT_NAMES[s->joint] : "", s->name) : "",
            state == State::PAUSED ? " (PAUSED)" : "",
            hottest,
            swing,
            max_swing,
            state_rows,
            command_rows));
    }

    void MotorSysId::send(const Joints& q_in, const Joints& kp, const Joints& kd) {
        Joints q = q_in;
        for (std::size_t j = 0; j < N; ++j) {
            q[j] = std::clamp(q[j], cfg.joint_lower[j] + cfg.limit_margin, cfg.joint_upper[j] - cfg.limit_margin);
        }
        auto low      = std::make_unique<BoosterLowCmd>();
        low->cmd_type = BoosterLowCmd::CmdType::SERIAL;
        low->motor_cmd.resize(N);
        for (std::size_t j = 0; j < N; ++j) {
            auto& motor  = low->motor_cmd[j];
            motor.mode   = 1;
            motor.q      = static_cast<float>(q[j]);
            motor.dq     = 0.0f;
            motor.tau    = 0.0f;
            motor.kp     = static_cast<float>(kp[j]);
            motor.kd     = static_cast<float>(kd[j]);
            motor.weight = 0.0f;
        }
        const auto now = NUClear::clock::now();
        emit(std::move(low));
        last_q    = q;
        last_kp   = kp;
        last_kd   = kd;
        have_sent = true;

        std::vector<double> row;
        row.reserve(2 + 3 * N);
        row.push_back(seconds(now - t0));
        row.push_back(interlude ? -1.0 : static_cast<double>(seg));
        row.insert(row.end(), q.begin(), q.end());
        row.insert(row.end(), kp.begin(), kp.end());
        row.insert(row.end(), kd.begin(), kd.end());
        std::lock_guard<std::mutex> lock(file_mutex);
        if (command_file.is_open()) {
            write_floats(command_file, row);
            ++command_rows;
        }
        if (now - last_flush > std::chrono::seconds(1)) {
            last_flush = now;
            state_file.flush();
            command_file.flush();
            segment_file.flush();
        }
    }

    void MotorSysId::open_output() {
        std::lock_guard<std::mutex> lock(file_mutex);
        const std::time_t wall = std::time(nullptr);
        std::tm local{};
        localtime_r(&wall, &local);
        char stamp[32];
        std::strftime(stamp, sizeof(stamp), "%Y%m%dT%H%M%S", &local);
        state_file.close();
        command_file.close();
        segment_file.close();
        out_dir = std::filesystem::path(cfg.output_directory) / stamp;
        std::filesystem::create_directories(out_dir);
        state_file.open(out_dir / "state.f32", std::ios::binary);
        command_file.open(out_dir / "command.f32", std::ios::binary);
        segment_file.open(out_dir / "segments.csv");
        segment_file << "index,name,joint,joint_name,block,t_start,t_end,gain_scale,params\n";
        state_rows   = 0;
        command_rows = 0;
        log<INFO>("Writing to " + std::filesystem::absolute(out_dir).string());
    }

    void MotorSysId::write_meta(bool final) {
        if (out_dir.empty()) {
            return;
        }
        using nlohmann::json;
        json meta;
        meta["format"] = "nubots-motorsysid-1";
        meta["description"] =
            "K1 motor system identification run (module::purpose::MotorSysId). state.f32 and "
            "command.f32 are little-endian float32 rows; t is seconds since t0.";
        std::vector<std::string> names(JOINT_NAMES.begin(), JOINT_NAMES.end());
        meta["joint_names"] = names;
        std::vector<std::string> state_cols{"t"};
        for (const auto* prefix : {"q", "dq", "tau_est", "temperature"}) {
            for (const auto* n : JOINT_NAMES) {
                state_cols.push_back(std::string(prefix) + ":" + n);
            }
        }
        for (const auto* n : {"acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z", "roll", "pitch", "yaw"}) {
            state_cols.emplace_back(n);
        }
        std::vector<std::string> cmd_cols{"t", "segment"};
        for (const auto* prefix : {"q_cmd", "kp", "kd"}) {
            for (const auto* n : JOINT_NAMES) {
                cmd_cols.push_back(std::string(prefix) + ":" + n);
            }
        }
        meta["state_columns"]   = state_cols;
        meta["command_columns"] = cmd_cols;
        meta["t0_clock_ns"]     = std::chrono::duration_cast<std::chrono::nanoseconds>(t0.time_since_epoch()).count();
        meta["t0_system_clock_ns"] =
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
                .count()
            - std::chrono::duration_cast<std::chrono::nanoseconds>(NUClear::clock::now() - t0).count();
        char host[256] = {0};
        gethostname(host, sizeof(host) - 1);
        meta["hostname"]        = host;
        meta["command_rate_hz"] = cfg.command_rate_hz;
        meta["kp"]              = cfg.kp;
        meta["kd"]              = cfg.kd;
        meta["home"]            = cfg.home;
        meta["start_pose"]      = start_pose;
        meta["joint_lower"]     = cfg.joint_lower;
        meta["joint_upper"]     = cfg.joint_upper;
        meta["limit_margin"]    = cfg.limit_margin;
        json ranges;
        for (std::size_t j = 0; j < N; ++j) {
            ranges[JOINT_NAMES[j]] = cfg.test_range[j];
        }
        meta["test_range"] = ranges;
        std::vector<std::string> tested;
        for (const std::size_t j : cfg.joints) {
            tested.emplace_back(JOINT_NAMES[j]);
        }
        meta["joints"]    = tested;
        meta["timing"]    = {{"start_ramp", cfg.start_ramp},
                             {"rest", cfg.rest},
                             {"move", cfg.move},
                             {"settle", cfg.settle}};
        meta["swing"]     = {{"settle_below", cfg.swing_settle_below}, {"max_wait", cfg.swing_max_wait}};
        meta["steps"]     = {{"amplitudes", cfg.step_amplitudes},
                             {"hold", cfg.step_hold},
                             {"gain_scales", cfg.step_gain_scales},
                             {"repeats", cfg.step_repeats}};
        meta["chirp"]     = {{"f0", cfg.chirp_f0},
                             {"f1", cfg.chirp_f1},
                             {"duration", cfg.chirp_duration},
                             {"amplitude", cfg.chirp_amplitude},
                             {"max_velocity", cfg.chirp_max_velocity}};
        meta["ramp"]      = {{"amplitude", cfg.ramp_amplitude}, {"speed", cfg.ramp_speed}};
        meta["multisine"] = {{"enabled", cfg.multisine_enabled},
                             {"duration", cfg.multisine_duration},
                             {"f0", cfg.multisine_f0},
                             {"f1", cfg.multisine_f1},
                             {"components", cfg.multisine_components},
                             {"amplitude", cfg.multisine_amplitude},
                             {"seed", cfg.multisine_seed}};
        json segs         = json::array();
        for (std::size_t i = 0; i < plan.size(); ++i) {
            segs.push_back({{"index", i},
                            {"name", plan[i].name},
                            {"joint", plan[i].joint >= 0 ? JOINT_NAMES[plan[i].joint] : ""},
                            {"block", plan[i].block},
                            {"duration", plan[i].duration},
                            {"gain_scale", plan[i].gain_scale},
                            {"params", plan[i].params}});
        }
        meta["plan"]      = segs;
        meta["finished"]  = final;
        std::string ended = "running";
        if (final) {
            ended = state == State::DAMPED ? "damped"
                    : seg < plan.size()    ? "stopped"
                    : finished_early       ? "finished_early"
                                           : "completed";
        }
        meta["ended"]        = ended;
        meta["state_rows"]   = state_rows;
        meta["command_rows"] = command_rows;
        meta["run_time"]     = run_time;
        meta["max_swing"]    = max_swing;  // peak torso rotation speed (rad/s)
        if (final) {
            json summary;
            for (std::size_t j = 0; j < N; ++j) {
                const auto& st = stats[j];
                if (st.samples == 0 && st.max_temp == 0.0) {
                    continue;
                }
                summary[JOINT_NAMES[j]] = {
                    {"samples", st.samples},
                    {"rms_error", st.samples > 0 ? std::sqrt(st.sq_error / static_cast<double>(st.samples)) : 0.0},
                    {"max_error", st.max_error},
                    {"max_tau_est", st.max_torque},
                    {"max_speed", st.max_speed},
                    {"max_temperature", st.max_temp}};
            }
            meta["summary"] = summary;
        }
        std::lock_guard<std::mutex> lock(file_mutex);
        std::ofstream file(out_dir / "meta.json");
        file << meta.dump(2) << "\n";
        if (final) {
            state_file.flush();
            command_file.flush();
            segment_file.flush();
        }
    }

    void MotorSysId::write_summary() {
        std::string text = fmt::format("{:<18} {:>8} {:>10} {:>10} {:>10} {:>10} {:>8}\n",
                                       "joint",
                                       "samples",
                                       "rms err",
                                       "max err",
                                       "max |tau|",
                                       "max |dq|",
                                       "max C");
        for (std::size_t j = 0; j < N; ++j) {
            const auto& st = stats[j];
            if (st.samples == 0) {
                continue;
            }
            text += fmt::format("{:<18} {:>8} {:>10.4f} {:>10.3f} {:>10.1f} {:>10.2f} {:>8.0f}\n",
                                JOINT_NAMES[j],
                                st.samples,
                                std::sqrt(st.sq_error / static_cast<double>(st.samples)),
                                st.max_error,
                                st.max_torque,
                                st.max_speed,
                                st.max_temp);
        }
        text += fmt::format("{} state samples ({:.0f} Hz), {} commands, {:.0f} s of the plan\n",
                            state_rows,
                            run_time > 0 ? static_cast<double>(state_rows) / seconds(NUClear::clock::now() - t0) : 0.0,
                            command_rows,
                            run_time);
        log<INFO>("Summary (rad, N m, rad/s, C), over each joint's own tests:\n" + text);
        if (!out_dir.empty()) {
            std::lock_guard<std::mutex> lock(file_mutex);
            std::ofstream file(out_dir / "summary.txt");
            file << text;
        }
    }

    void MotorSysId::enable_raw_terminal() {
        if (::isatty(STDIN_FILENO) == 0) {
            log<INFO>("No terminal: keys are off");
            return;
        }
        if (tcgetattr(STDIN_FILENO, &saved_termios) != 0) {
            return;
        }
        termios raw = saved_termios;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN]  = 0;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
            raw_terminal = true;
            terminal_reader.enable();
        }
    }

    void MotorSysId::restore_terminal() {
        if (raw_terminal) {
            tcsetattr(STDIN_FILENO, TCSANOW, &saved_termios);
            raw_terminal = false;
        }
    }

}  // namespace module::purpose
