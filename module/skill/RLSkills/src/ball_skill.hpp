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
#ifndef MODULE_SKILL_RLSKILLS_BALL_SKILL_HPP
#define MODULE_SKILL_RLSKILLS_BALL_SKILL_HPP

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

/// The observation, command and hand-over rules of the mjlab K1 ball-skill policies (mjlab
/// policies/CONTROLLER_INTERFACE.md), kept free of NUClear so they can be unit tested.
namespace module::skill::ball_skill {

    /// All K1 joints, JointIndexK1 order, which is also the policies' order
    inline constexpr std::size_t JOINT_COUNT = 22;
    /// Every term is observed over the last three control steps, oldest first
    inline constexpr std::size_t HISTORY = 3;
    /// Ball velocity command (vx, vy)
    inline constexpr std::size_t COMMAND_DIM = 2;
    /// Ball in the head camera (x, y, z, visible)
    inline constexpr std::size_t BALL_DIM = 4;
    /// One step of the observation
    inline constexpr std::size_t FRAME_DIM = 3 + 3 + 3 * JOINT_COUNT + COMMAND_DIM + BALL_DIM;
    /// The ONNX input, 234 numbers
    inline constexpr std::size_t INPUT_SIZE = HISTORY * FRAME_DIM;
    /// BallTrack's numbers, which some policies take after the history (246 in all)
    inline constexpr std::size_t TRACK_DIM = 12;
    /// Raw outputs are kept within this, as in training: the policies see their own last output, and in rare episodes
    /// it grew without limit
    inline constexpr float ACTION_LIMIT = 30.0f;

    /// The ball observation before the first sighting
    inline constexpr std::array<float, BALL_DIM> NO_BALL = {0.5f, 0.0f, -0.8f, 0.0f};

    /// One control step of the seven observation terms
    struct Frame {
        std::array<float, 3> gyro{};
        std::array<float, 3> gravity{};
        std::array<float, JOINT_COUNT> q{};  // joint angle minus the ball skills' default pose
        std::array<float, JOINT_COUNT> dq{};
        std::array<float, JOINT_COUNT> action{};  // previous raw policy output
        std::array<float, COMMAND_DIM> command{};
        std::array<float, BALL_DIM> ball{};
    };

    /// The observation history, oldest step first
    struct History {
        std::array<Frame, HISTORY> frames{};
        bool primed = false;

        /// Adds the newest step. The first step after a reset fills the whole history, as in training.
        void push(const Frame& frame) {
            if (!primed) {
                frames.fill(frame);
                primed = true;
                return;
            }
            std::rotate(frames.begin(), frames.begin() + 1, frames.end());
            frames.back() = frame;
        }

        void reset() {
            primed = false;
        }

        /// The ONNX input: term by term, each term as its three steps oldest first
        [[nodiscard]] std::vector<float> input() const {
            std::vector<float> obs;
            obs.reserve(INPUT_SIZE);
            const auto put = [&](auto member) {
                for (const Frame& step : frames) {
                    obs.insert(obs.end(), (step.*member).begin(), (step.*member).end());
                }
            };
            put(&Frame::gyro);
            put(&Frame::gravity);
            put(&Frame::q);
            put(&Frame::dq);
            put(&Frame::action);
            put(&Frame::command);
            put(&Frame::ball);
            return obs;
        }
    };

    /// The head camera the policies' ball observation models: the head pitch link frame (Head_2, x forward,
    /// y left, z up) with its origin moved by `offset`, cut to a symmetric field of view and a range
    struct Camera {
        /// NUbots camera {c} to head pitch link {p}, as Sensors' Hpc
        Eigen::Isometry3d Hpc = Eigen::Isometry3d::Identity();
        /// Camera position in {p}, as trained
        Eigen::Vector3d offset = Eigen::Vector3d(0.06, 0.0, 0.07);
        double hfov            = 106.2 * M_PI / 180.0;
        double vfov            = 95.0 * M_PI / 180.0;
        double range           = 9.0;
    };

    /// A point in the world {w} as the policies' camera sees it
    [[nodiscard]] inline Eigen::Vector3d to_policy_camera(const Eigen::Vector3d& rBWw,
                                                          const Eigen::Isometry3d& Hcw,
                                                          const Camera& camera) {
        const Eigen::Vector3d rBCc = Hcw * rBWw;
        const Eigen::Vector3d rBPp = camera.Hpc * rBCc;
        return rBPp - camera.offset;
    }

    /// Whether a point in the policies' camera frame is in its field of view and range
    [[nodiscard]] inline bool in_view(const Eigen::Vector3d& r, const Camera& camera) {
        if (r.x() <= 0.0) {
            return false;
        }
        const double azimuth   = std::atan2(r.y(), r.x());
        const double elevation = std::atan2(r.z(), r.x());
        return std::abs(azimuth) < camera.hfov / 2.0 && std::abs(elevation) < camera.vfov / 2.0
               && r.norm() < camera.range;
    }

    /// The ball centre in the world {w} from a detection's unit ray uBCc in the camera {c}: where the ray
    /// crosses the plane at the ball's radius above the ground. Empty if the ray does not reach that plane.
    [[nodiscard]] inline std::optional<Eigen::Vector3d> ray_to_ball_centre(const Eigen::Vector3d& uBCc,
                                                                           const Eigen::Isometry3d& Hcw,
                                                                           double ball_radius) {
        const Eigen::Isometry3d Hwc = Hcw.inverse();
        const Eigen::Vector3d uBCw  = Hwc.linear() * uBCc.normalized();
        const Eigen::Vector3d rCWw  = Hwc.translation();
        if (uBCw.z() > -1e-6) {
            return std::nullopt;
        }
        const double t = (ball_radius - rCWw.z()) / uBCw.z();
        if (t <= 0.0) {
            return std::nullopt;
        }
        return rCWw + t * uBCw;
    }

    /// Where odometry had the torso over the last second, to put a late ball sighting where it was from the robot when
    /// its image was taken. The policies expect that: the K1's odometry reports x = y = 0 whenever one of our policies
    /// walks it, so they were trained without the robot's own steps since the image taken out, and only its turning is.
    /// Where odometry does work, as in NUSim, taking the steps out makes the dribble fail (mjlab k1_dribble_v30_real).
    class TorsoTrack {
    public:
        void add(double time, const Eigen::Vector2d& rTWw) {
            // A time that does not go forward would break the search
            if (!poses.empty() && time <= poses.back().time) {
                return;
            }
            poses.push_back({time, rTWw});
            while (time - poses.front().time > SPAN) {
                poses.pop_front();
            }
        }

        /// The torso's x, y in the world at the known time nearest to `time`. Empty if none is known.
        [[nodiscard]] std::optional<Eigen::Vector2d> at(double time) const {
            const auto nearest = std::min_element(poses.begin(), poses.end(), [&](const Pose& a, const Pose& b) {
                return std::abs(a.time - time) < std::abs(b.time - time);
            });
            return nearest == poses.end() ? std::nullopt : std::make_optional(nearest->rTWw);
        }

    private:
        struct Pose {
            double time;
            Eigen::Vector2d rTWw;
        };
        static constexpr double SPAN = 1.0;
        std::deque<Pose> poses{};
    };

    /// Where the ball is and how it moves, from its detections over the last while: mjlab's mdp.ball_track, number for
    /// number (tests/BallSkill.cpp checks against it). A straight line is fitted through the detections (from the torso
    /// at their image, world axes: see TorsoTrack) of the last 0.4 s and of the last 1.2 s, carried on to now and put
    /// in the robot's yaw frame.
    class BallTrack {
    public:
        /// Adds a detection. Times are in seconds on any steady clock; `image_time` is when its image was taken.
        void add(double image_time, const Eigen::Vector2d& rBTw) {
            // Training had a camera at 30 Hz or less: the same image again, or a faster source, adds nothing
            if (!detections.empty() && std::abs(image_time - detections.back().time) < MIN_INTERVAL) {
                return;
            }
            detections.push_back({image_time, rBTw});
            if (detections.size() > CAPACITY) {
                detections.pop_front();
            }
        }

        void clear() {
            detections.clear();
            last_heading.reset();
        }

        /// Forgets the detections if the robot's heading in the world jumped since the last step: odometry starts again
        /// from zero at a mode change, and the points no longer have the same axes
        void check_jump(double now, double yaw) {
            if (last_heading && now - last_heading->time < 0.1
                && std::abs(std::remainder(yaw - last_heading->yaw, 2.0 * M_PI)) > 0.6) {
                detections.clear();
            }
            last_heading = Heading{now, yaw};
        }

        /// Per window: x, y (m), vx, vy (m/s), all / 3 and within +-4; detections / 10; age of the newest one (s)
        [[nodiscard]] std::array<float, TRACK_DIM> input(double now, double yaw) const {
            double newest_age = 1e9;
            Eigen::Vector2d newest(0.0, 0.0);
            for (const auto& d : detections) {
                if (now - d.time < newest_age) {
                    newest_age = now - d.time;
                    newest     = d.rBTw;
                }
            }
            const Eigen::Rotation2Dd Rbw(-yaw);
            std::array<float, TRACK_DIM> out{};
            for (std::size_t i = 0; i < WINDOWS.size(); ++i) {
                // Detections the ball could not have come from are another ball, or this one picked up and played again
                std::vector<const Detection*> used{};
                for (const auto& d : detections) {
                    const double age = now - d.time;
                    const double gap = (d.rBTw - newest).norm();
                    if (age <= WINDOWS[i] + 1e-6 && gap <= 0.4 + MAX_BALL_SPEED * (age - newest_age)) {
                        used.push_back(&d);
                    }
                }
                float* o = out.data() + i * 6;
                o[4]     = static_cast<float>(used.size()) / 10.0f;
                o[5]     = static_cast<float>(std::min(newest_age, WINDOWS[i]));
                if (used.empty()) {
                    continue;
                }
                double t_mean = 0.0;
                Eigen::Vector2d p_mean(0.0, 0.0);
                for (const auto* d : used) {
                    t_mean += (d->time - now) / static_cast<double>(used.size());
                    p_mean += d->rBTw / static_cast<double>(used.size());
                }
                double spread = RIDGE;
                Eigen::Vector2d cov(0.0, 0.0);
                for (const auto* d : used) {
                    const double dt = d->time - now - t_mean;
                    spread += dt * dt;
                    cov += dt * (d->rBTw - p_mean);
                }
                const Eigen::Vector2d vBw  = cov / spread;
                const Eigen::Vector2d rBTb = Rbw * (p_mean - t_mean * vBw);
                const Eigen::Vector2d vBb  = Rbw * vBw;
                o[0]                       = scaled(rBTb.x());
                o[1]                       = scaled(rBTb.y());
                o[2]                       = scaled(vBb.x());
                o[3]                       = scaled(vBb.y());
            }
            return out;
        }

    private:
        struct Detection {
            double time;
            Eigen::Vector2d rBTw;
        };
        struct Heading {
            double time;
            double yaw;
        };
        // As trained
        static constexpr std::size_t CAPACITY          = 24;
        static constexpr std::array<double, 2> WINDOWS = {0.4, 1.2};
        static constexpr double MAX_BALL_SPEED         = 6.0;
        static constexpr double RIDGE                  = 0.005;
        static constexpr double MIN_INTERVAL           = 0.025;

        [[nodiscard]] static float scaled(double v) {
            return static_cast<float>(std::clamp(v / 3.0, -4.0, 4.0));
        }

        std::deque<Detection> detections{};
        std::optional<Heading> last_heading{};
    };

    /// The trained command ranges, with the hard limits the controller interface asks for
    struct CommandLimits {
        double dribble_min = 0.4;
        double dribble_max = 1.8;
        double kick_min    = 2.0;
        double kick_max    = 7.0;
        /// Kicks within this angle of the heading, narrowing to shot_angle above shot_speed
        double kick_angle      = 135.0 * M_PI / 180.0;
        double shot_speed      = 4.5;
        double shot_angle      = 45.0 * M_PI / 180.0;
        double first_touch_min = 0.5;
        double first_touch_max = 1.2;
        double first_pass_min  = 2.0;
        double first_pass_max  = 4.0;
    };

    /// The skills, in BallSkill::Type's order
    enum class Kind { RECEIVE = 0, DRIBBLE = 1, KICK = 2, KICK_AIR = 3, FIRST_TOUCH = 4, FIRST_PASS = 5 };
    inline constexpr std::size_t KIND_COUNT = 6;

    /// Clamps a ball velocity command (robot yaw frame) to what the skill was trained on. A dribble command
    /// under half the minimum speed is a hold, (0, 0). Receive is always (0, 0).
    [[nodiscard]] inline Eigen::Vector2d clamp_command(Kind kind,
                                                       const Eigen::Vector2d& command,
                                                       const CommandLimits& limits) {
        const double speed = command.norm();
        double angle       = std::atan2(command.y(), command.x());
        const auto polar   = [](double s, double a) { return Eigen::Vector2d(s * std::cos(a), s * std::sin(a)); };
        switch (kind) {
            case Kind::RECEIVE: return Eigen::Vector2d::Zero();
            case Kind::DRIBBLE:
                if (speed < limits.dribble_min / 2.0) {
                    return Eigen::Vector2d::Zero();
                }
                return polar(std::clamp(speed, limits.dribble_min, limits.dribble_max), angle);
            case Kind::KICK:
            case Kind::KICK_AIR: {
                if (speed < 1e-6) {
                    angle = 0.0;  // no direction given: straight ahead
                }
                const double s     = std::clamp(speed, limits.kick_min, limits.kick_max);
                const double limit = s > limits.shot_speed ? limits.shot_angle : limits.kick_angle;
                return polar(s, std::clamp(angle, -limit, limit));
            }
            case Kind::FIRST_TOUCH:
                if (speed < 1e-6) {
                    return Eigen::Vector2d::Zero();
                }
                return polar(std::clamp(speed, limits.first_touch_min, limits.first_touch_max), angle);
            case Kind::FIRST_PASS:
                if (speed < 1e-6) {
                    return Eigen::Vector2d::Zero();
                }
                return polar(std::clamp(speed, limits.first_pass_min, limits.first_pass_max), angle);
        }
        return Eigen::Vector2d::Zero();
    }

    /// Moves `target` towards `goal` by at most `max_step`
    [[nodiscard]] inline double rate_limit(double target, double goal, double max_step) {
        return target + std::clamp(goal - target, -max_step, max_step);
    }

}  // namespace module::skill::ball_skill

#endif  // MODULE_SKILL_RLSKILLS_BALL_SKILL_HPP
