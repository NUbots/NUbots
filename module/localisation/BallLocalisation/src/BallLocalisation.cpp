/*
 * MIT License
 *
 * Copyright (c) 2022 NUbots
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
#include "BallLocalisation.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <numeric>

#include "extension/Configuration.hpp"

#include "message/eye/DataPoint.hpp"
#include "message/input/RoboCup.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"
#include "message/support/FieldDescription.hpp"

#include "utility/math/euler.hpp"
#include "utility/nusight/NUhelpers.hpp"
#include "utility/support/time.hpp"
#include "utility/support/yaml_expression.hpp"

namespace module::localisation {

    using extension::Configuration;

    using Ball        = message::localisation::Ball;
    using VisionBalls = message::vision::Balls;
    using VisionBall  = message::vision::Ball;

    using message::eye::DataPoint;
    using message::input::RoboCup;
    using message::input::Sensors;
    using message::localisation::BallGroundTruth;
    using message::localisation::Field;
    using message::localisation::RobotPoseGroundTruth;
    using message::support::FieldDescription;

    using utility::math::euler::planar_pose_to_transform;
    using utility::math::euler::transform_to_planar_pose;
    using utility::nusight::graph;
    using utility::support::Expression;
    using utility::support::from_seconds;
    using utility::support::to_seconds;

    BallLocalisation::BallLocalisation(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        using message::localisation::Ball;

        on<Configuration>("BallLocalisation.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();
            // Set our measurement noise
            cfg.ukf.noise.measurement.position =
                Eigen::Vector2d(config["ukf"]["noise"]["measurement"]["ball_position"].as<Expression>()).asDiagonal();

            // Set our process noises
            cfg.ukf.noise.process.position = config["ukf"]["noise"]["process"]["position"].as<Expression>();
            cfg.ukf.noise.process.velocity = config["ukf"]["noise"]["process"]["velocity"].as<Expression>();

            // Set our motion model's process noise
            BallModel<double>::StateVec process_noise;
            process_noise.rBWw      = cfg.ukf.noise.process.position;
            process_noise.vBw       = cfg.ukf.noise.process.velocity;
            ukf.model.process_noise = process_noise;

            // Set our initial mean
            cfg.ukf.initial.mean.position = config["ukf"]["initial"]["mean"]["position"].as<Expression>();
            cfg.ukf.initial.mean.velocity = config["ukf"]["initial"]["mean"]["velocity"].as<Expression>();

            // Set out initial covariance
            cfg.ukf.initial.covariance.position = config["ukf"]["initial"]["covariance"]["position"].as<Expression>();
            cfg.ukf.initial.covariance.velocity = config["ukf"]["initial"]["covariance"]["velocity"].as<Expression>();

            // Set our initial state with the config means and covariances, flagging the filter to reset it
            cfg.initial_mean.rBWw = cfg.ukf.initial.mean.position;
            cfg.initial_mean.vBw  = cfg.ukf.initial.mean.velocity;

            cfg.initial_covariance.rBWw = cfg.ukf.initial.covariance.position;
            cfg.initial_covariance.vBw  = cfg.ukf.initial.covariance.velocity;
            ukf.set_state(cfg.initial_mean.get_state_vec(), cfg.initial_covariance.as_diagonal());

            // Set our acceptance radius
            cfg.acceptance_radius = config["acceptance_radius"].as<double>();

            // Set our rejection count
            cfg.max_rejections = config["max_rejections"].as<int>();

            // Set configuration for robot to robot communication balls
            cfg.use_r2r_balls            = config["use_r2r_balls"].as<bool>();
            cfg.team_ball_recency        = config["team_ball_recency"].as<double>();
            cfg.team_guess_error         = config["team_guess_error"].as<double>();
            cfg.team_guess_default_timer = config["team_guess_default_timer"].as<double>();

            cfg.max_distance_from_field = config["max_distance_from_field"].as<double>();

            cfg.use_ground_truth     = config["use_ground_truth"].as<bool>();
            cfg.ground_truth_timeout = from_seconds(config["ground_truth_timeout"].as<double>());

            last_time_update = NUClear::clock::now();
        });

        // Ground truth is always compared against the estimate, and replaces it as Ball while use_ground_truth is on.
        // The true robot pose places the true ball in world space {w}, so the comparison measures the ball estimate
        // alone, not field localisation's error as well.
        on<Trigger<BallGroundTruth>, With<RobotPoseGroundTruth>, With<Sensors>, Sync<BallLocalisation>>().then(
            "Ball ground truth",
            [this](const BallGroundTruth& truth, const RobotPoseGroundTruth& robot, const Sensors& sensors) {
                last_ground_truth = NUClear::clock::now();
                const Eigen::Isometry3d Hft(robot.Hft);
                const Eigen::Isometry3d Htw(sensors.Htw);
                // {w} and {f} share the ground plane, so only the planar part of Hft * Htw is kept
                const Eigen::Isometry3d Hwf = planar_pose_to_transform(transform_to_planar_pose(Hft * Htw)).inverse();
                const Eigen::Vector3d rBWw  = Hwf * truth.rBFf;
                const Eigen::Vector3d vBw   = Hwf.linear() * truth.vBf;

                if (estimate_rBWw.has_value()) {
                    const Eigen::Vector2d error = estimate_rBWw->head<2>() - rBWw.head<2>();
                    emit(graph("Ball ground truth error (x, y)", error.x(), error.y()));
                }

                if (!cfg.use_ground_truth) {
                    return;
                }
                if (!using_ground_truth) {
                    log<INFO>("Using ground truth for Ball in place of the estimate");
                    using_ground_truth = true;
                }
                auto ball                 = std::make_unique<Ball>();
                ball->rBWw                = rBWw;
                ball->vBw                 = vBw;
                ball->covariance          = Eigen::Matrix4d::Identity() * GROUND_TRUTH_VARIANCE;
                ball->confidence          = 1.0;
                ball->time_of_measurement = last_ground_truth;
                ball->Hcw                 = sensors.Hcw;
                ball->average_rBWw        = rBWw;
                emit(ball);
            });

        /* To run whenever a ball has been detected */
        on<Trigger<VisionBalls>, With<FieldDescription>, With<Field>, Sync<BallLocalisation>, Single>().then(
            [this](const VisionBalls& balls, const FieldDescription& fd, const Field& field) {
                // If there are no balls or there are no valid balls, return
                if (std::ranges::none_of(balls.balls, [](const auto& ball) { return !ball.is_invalid; })) {
                    return;
                }

                Eigen::Isometry3d Hwc = Eigen::Isometry3d(balls.Hcw.cast<double>()).inverse();
                last_Hcw              = balls.Hcw;
                auto state            = BallModel<double>::StateVec(ukf.get_state());

                // Data association: find the ball closest to our current estimate
                Eigen::Vector3d rBWw   = Eigen::Vector3d::Zero();
                double lowest_distance = std::numeric_limits<double>::max();
                for (const auto& ball : balls.balls) {
                    if (ball.is_invalid) {
                        continue;  // Skip ball if it is marked invalid
                    }

                    Eigen::Vector3d current_rBWw = Hwc * ball.measurements[0].rBCc.cast<double>();
                    Eigen::Vector3d rBFf         = field.Hfw * Eigen::Vector3d(current_rBWw.x(), current_rBWw.y(), 0);

                    if (rBFf.x() < (-fd.dimensions.field_length / 2) - cfg.max_distance_from_field
                        || rBFf.x() > (fd.dimensions.field_length / 2) + cfg.max_distance_from_field
                        || rBFf.y() < (-fd.dimensions.field_width / 2) - cfg.max_distance_from_field
                        || rBFf.y() > (fd.dimensions.field_width / 2) + cfg.max_distance_from_field) {
                        continue;
                    }
                    double current_distance = (current_rBWw.head<2>() - state.rBWw).squaredNorm();
                    if (current_distance < lowest_distance) {
                        lowest_distance = current_distance;
                        rBWw            = current_rBWw;
                    }
                }

                // Data association: ensure the ball is within the acceptance radius
                bool low_confidence = false;
                bool accept_ball    = true;
                if (lowest_distance > cfg.acceptance_radius && !first_ball_seen) {
                    low_confidence = true;
                    rejection_count++;
                }
                else {
                    first_ball_seen = true;
                    rejection_count = 0;
                }
                log<DEBUG>("Rejection count: ", rejection_count);
                log<DEBUG>("Accept ball: ", accept_ball);

                // Data association: if we have rejected too many balls, accept the closest one
                if (rejection_count > cfg.max_rejections) {
                    accept_ball     = true;
                    rejection_count = 0;
                }

                bool accept_team_guess       = false;
                Eigen::Vector3d average_rBFf = Eigen::Vector3d::Zero();
                if (cfg.use_r2r_balls) {
                    auto [valid, avg] = get_average_team_rBFf();
                    accept_team_guess = valid;
                    average_rBFf      = avg;
                }

                // Don't continue if we don't accept the ball or team guess
                if (!(accept_ball || accept_team_guess)) {
                    return;
                }

                // Generate and emit message
                auto ball = std::make_unique<Ball>();

                // If not accepting the ball or low confidence, then use the average team guess
                if (!accept_ball || (low_confidence && accept_team_guess)) {
                    ball->rBWw       = field.Hfw.inverse() * average_rBFf;
                    ball->vBw        = Eigen::Vector3d::Zero();
                    ball->confidence = 0.0;  // No confidence in other teammates' guesses
                }
                else {
                    // Compute the time since the last update (in seconds)
                    const auto dt    = to_seconds(NUClear::clock::now() - last_time_update);
                    last_time_update = NUClear::clock::now();

                    // Time update
                    ukf.time(dt);

                    // Measurement update
                    ukf.measure(Eigen::Vector2d(rBWw.head<2>()),
                                cfg.ukf.noise.measurement.position,
                                MeasurementType::BALL_POSITION());

                    // Get the new state, here we are assuming ball is on the ground
                    state            = BallModel<double>::StateVec(ukf.get_state());
                    ball->rBWw       = Eigen::Vector3d(state.rBWw.x(), state.rBWw.y(), fd.ball_radius);
                    ball->vBw        = Eigen::Vector3d(state.vBw.x(), state.vBw.y(), 0);
                    ball->confidence = 1.0;  // Full confidence in our own measurements
                }

                ball->time_of_measurement = last_time_update;
                ball->Hcw                 = balls.Hcw;
                ball->average_rBWw        = field.Hfw.inverse() * average_rBFf;
                if (log_level <= DEBUG) {
                    log<DEBUG>("rBWw: ", ball->rBWw.x(), ball->rBWw.y(), ball->rBWw.z());
                    log<DEBUG>("vBw: ", ball->vBw.x(), ball->vBw.y(), ball->vBw.z());
                    log<DEBUG>("average rBWw: ",
                               ball->average_rBWw.x(),
                               ball->average_rBWw.y(),
                               ball->average_rBWw.z());
                    emit(graph("rBWw: ", ball->rBWw.x(), ball->rBWw.y(), ball->rBWw.z()));
                    emit(graph("vBw: ", ball->vBw.x(), ball->vBw.y(), ball->vBw.z()));
                }

                emit_estimate(std::move(ball));
            });

        // Stores ball positions received from teammates
        on<Trigger<RoboCup>, With<Field>, Sync<BallLocalisation>>().then(
            [this](const RoboCup& robocup, const Field& field) {
                if (!cfg.use_r2r_balls) {
                    return;
                }

                // This occurs when the ball has not been seen
                if (robocup.ball.age < 0.0f) {
                    // If the ball has not been seen, then we don't care about it
                    return;
                }

                // The teammate's ball is in the mixed-team protocol's field frame, which is our field frame rotated
                // 180 degrees about the centre, so negate x and y to undo that
                Eigen::Vector3d rBFf = robocup.ball.position.cast<double>();
                rBFf.x()             = -rBFf.x();
                rBFf.y()             = -rBFf.y();

                // Player id 0 means unknown, and has no slot in the vector of guesses
                if (robocup.current_pose.player_id == 0) {
                    return;
                }

                // Resize the vector of guesses if it is not large enough. Compare against size, not capacity, as
                // capacity can exceed size and the element would then be written past the end.
                if (team_guesses.size() < robocup.current_pose.player_id) {
                    team_guesses.resize(robocup.current_pose.player_id);
                }

                // Update this teammates information
                team_guesses[robocup.current_pose.player_id - 1].last_heard = NUClear::clock::now();
                team_guesses[robocup.current_pose.player_id - 1].rBFf       = rBFf;

                // Don't use teammates ball info if we have a recent ball measurement
                const auto dt = to_seconds(NUClear::clock::now() - last_time_update);
                if (dt < cfg.team_guess_default_timer) {
                    return;
                }

                // If we have a valid guess, emit a new ball message
                last_time_update          = NUClear::clock::now();
                auto ball                 = std::make_unique<Ball>();
                ball->rBWw                = field.Hfw.inverse() * get_average_team_rBFf().second;
                ball->vBw                 = Eigen::Vector3d::Zero();
                ball->confidence          = 0.0;  // No confidence in other teammates' guesses
                ball->time_of_measurement = last_time_update;
                ball->Hcw                 = last_Hcw;
                emit_estimate(std::move(ball));
            });
    }

    bool BallLocalisation::ground_truth_in_use() const {
        return cfg.use_ground_truth && NUClear::clock::now() - last_ground_truth < cfg.ground_truth_timeout;
    }

    void BallLocalisation::emit_estimate(std::unique_ptr<message::localisation::Ball> ball) {
        estimate_rBWw = ball->rBWw;
        if (ground_truth_in_use()) {
            return;
        }
        if (using_ground_truth) {
            log<INFO>("Ground truth is no longer in use; emitting the estimate for Ball again");
            using_ground_truth = false;
        }
        emit(ball);
    }

    std::pair<bool, Eigen::Vector3d> BallLocalisation::get_average_team_rBFf() {
        // Determine which balls to consider
        std::vector<Eigen::Vector3d> to_check{};
        for (auto guess : team_guesses) {
            // Check if the teammates ball message meets the recency threshold
            if (to_seconds(NUClear::clock::now() - guess.last_heard) < cfg.team_ball_recency) {
                to_check.emplace_back(guess.rBFf);
            }
        }

        // Require at least one guess
        if (to_check.empty()) {
            return {false, Eigen::Vector3d::Zero()};
        }

        // Compute average
        Eigen::Vector3d average = std::accumulate(to_check.begin(), to_check.end(), Eigen::Vector3d::Zero().eval());
        average /= static_cast<double>(to_check.size());

        // Compute mean absolute error from average
        double error = 0.0;
        for (const auto& guess : to_check) {
            error += (guess - average).norm();
        }
        error /= static_cast<double>(to_check.size());

        return {error < cfg.team_guess_error, average};
    }

}  // namespace module::localisation
