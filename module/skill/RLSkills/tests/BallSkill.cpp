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
#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <vector>

#include "ball_skill.hpp"
#include "ball_skill_policy.hpp"

#include "utility/skill/K1Joints.hpp"

using Catch::Approx;
using namespace module::skill::ball_skill;
using utility::skill::k1::to_action;

namespace {

    Frame frame_of(float v) {
        Frame f{};
        f.gyro.fill(v);
        f.gravity.fill(v);
        f.q.fill(v);
        f.dq.fill(v);
        f.action.fill(v);
        f.command.fill(v);
        f.ball.fill(v);
        return f;
    }

}  // namespace

TEST_CASE("The ball-skill input is 234 numbers", "[BallSkill]") {
    REQUIRE(INPUT_SIZE == 234);
}

TEST_CASE("The first step fills the history, later steps shift it, oldest first", "[BallSkill]") {
    History history;
    history.push(frame_of(1.0f));
    auto obs = history.input();
    REQUIRE(obs.size() == INPUT_SIZE);
    for (const float v : obs) {
        REQUIRE(v == 1.0f);
    }

    history.push(frame_of(2.0f));
    history.push(frame_of(3.0f));
    obs = history.input();
    // gyro term: steps 1, 2, 3 (three numbers each), then gravity's
    REQUIRE(obs[0] == 1.0f);
    REQUIRE(obs[3] == 2.0f);
    REQUIRE(obs[6] == 3.0f);
    REQUIRE(obs[9] == 1.0f);
    // the ball term is last: 4 numbers per step
    REQUIRE(obs[INPUT_SIZE - 12] == 1.0f);
    REQUIRE(obs[INPUT_SIZE - 8] == 2.0f);
    REQUIRE(obs[INPUT_SIZE - 4] == 3.0f);
    // the command term sits before the ball: 2 numbers per step
    REQUIRE(obs[INPUT_SIZE - 12 - 6] == 1.0f);
    REQUIRE(obs[INPUT_SIZE - 12 - 2] == 3.0f);

    history.push(frame_of(4.0f));
    obs = history.input();
    REQUIRE(obs[0] == 2.0f);
    REQUIRE(obs[6] == 4.0f);

    history.reset();
    history.push(frame_of(5.0f));
    REQUIRE(history.input()[0] == 5.0f);
}

TEST_CASE("A world point lands in the policies' camera frame", "[BallSkill]") {
    Camera camera;
    camera.Hpc    = Eigen::Isometry3d::Identity();
    camera.offset = Eigen::Vector3d(0.06, 0.0, 0.07);

    // The camera {c} sits 0.5 m above the world origin, axes aligned with the world
    Eigen::Isometry3d Hwc   = Eigen::Isometry3d::Identity();
    Hwc.translation()       = Eigen::Vector3d(0.0, 0.0, 0.5);
    const Eigen::Vector3d r = to_policy_camera(Eigen::Vector3d(1.0, 0.2, 0.0), Hwc.inverse(), camera);
    REQUIRE(r.x() == Approx(0.94));
    REQUIRE(r.y() == Approx(0.2));
    REQUIRE(r.z() == Approx(-0.57));

    // With the camera mounted pitched down on the head pitch link, Hpc rotates it back into {p}
    camera.Hpc.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Vector3d rBCc(1.0, 0.0, 0.0);
    const Eigen::Vector3d expected = camera.Hpc.linear() * rBCc - camera.offset;
    REQUIRE((to_policy_camera(rBCc, Eigen::Isometry3d::Identity(), camera) - expected).norm() < 1e-12);
}

TEST_CASE("The field of view and range cut the ball observation", "[BallSkill]") {
    const Camera camera;
    REQUIRE(in_view(Eigen::Vector3d(1.0, 0.0, -0.5), camera));
    REQUIRE_FALSE(in_view(Eigen::Vector3d(-1.0, 0.0, 0.0), camera));
    // 106.2 degrees wide: 60 degrees off axis is out
    REQUIRE_FALSE(in_view(Eigen::Vector3d(std::cos(1.05), std::sin(1.05), 0.0), camera));
    REQUIRE(in_view(Eigen::Vector3d(std::cos(0.9), std::sin(0.9), 0.0), camera));
    // 95 degrees tall: 50 degrees down is out
    REQUIRE_FALSE(in_view(Eigen::Vector3d(1.0, 0.0, -std::tan(0.873)), camera));
    REQUIRE_FALSE(in_view(Eigen::Vector3d(9.5, 0.0, 0.0), camera));
}

TEST_CASE("A detection ray is put on the ball centre", "[BallSkill]") {
    Eigen::Isometry3d Hwc       = Eigen::Isometry3d::Identity();
    Hwc.translation()           = Eigen::Vector3d(0.0, 0.0, 1.0);
    const Eigen::Isometry3d Hcw = Hwc.inverse();

    const auto rBWw = ray_to_ball_centre(Eigen::Vector3d(1.0, 0.0, -1.0), Hcw, 0.1);
    REQUIRE(rBWw.has_value());
    REQUIRE(rBWw->x() == Approx(0.9));
    REQUIRE(rBWw->y() == Approx(0.0).margin(1e-12));
    REQUIRE(rBWw->z() == Approx(0.1));

    // Above the horizon the ray never reaches the ball's plane
    REQUIRE_FALSE(ray_to_ball_centre(Eigen::Vector3d(1.0, 0.0, 0.1), Hcw, 0.1).has_value());
}

TEST_CASE("Commands are clamped to the trained ranges", "[BallSkill]") {
    const CommandLimits limits;
    REQUIRE(clamp_command(Kind::RECEIVE, Eigen::Vector2d(1.0, 1.0), limits).isZero());

    // A dribble under half the minimum is a hold, otherwise the speed is kept within 0.4 to 1.8
    REQUIRE(clamp_command(Kind::DRIBBLE, Eigen::Vector2d(0.1, 0.0), limits).isZero());
    REQUIRE(clamp_command(Kind::DRIBBLE, Eigen::Vector2d(0.3, 0.0), limits).x() == Approx(0.4));
    const Eigen::Vector2d fast = clamp_command(Kind::DRIBBLE, Eigen::Vector2d(0.0, -2.5), limits);
    REQUIRE(fast.norm() == Approx(1.8));
    REQUIRE(fast.y() == Approx(-1.8));

    // A shot over 4.5 m/s is kept within 45 degrees of the heading
    const Eigen::Vector2d shot = clamp_command(Kind::KICK, Eigen::Vector2d(0.0, 8.0), limits);
    REQUIRE(shot.norm() == Approx(7.0));
    REQUIRE(std::atan2(shot.y(), shot.x()) == Approx(M_PI / 4.0));
    // A pass within 135 degrees, and at least 2 m/s
    const Eigen::Vector2d pass = clamp_command(Kind::KICK_AIR, Eigen::Vector2d(std::cos(3.0), std::sin(3.0)), limits);
    REQUIRE(pass.norm() == Approx(2.0));
    REQUIRE(std::atan2(pass.y(), pass.x()) == Approx(3.0 * M_PI / 4.0));
    // No direction at all: straight ahead
    REQUIRE(clamp_command(Kind::KICK, Eigen::Vector2d::Zero(), limits).x() == Approx(2.0));

    REQUIRE(clamp_command(Kind::FIRST_TOUCH, Eigen::Vector2d(0.0, 3.0), limits).y() == Approx(1.2));
    REQUIRE(clamp_command(Kind::FIRST_PASS, Eigen::Vector2d(-1.0, 0.0), limits).x() == Approx(-2.0));
}

TEST_CASE("Joint targets convert to and from a policy's raw action", "[BallSkill]") {
    const double default_pose = 0.4;
    const double scale        = 0.464;
    const float action        = to_action(0.6, default_pose, scale);
    REQUIRE(default_pose + scale * action == Approx(0.6));
    REQUIRE(to_action(1.0, 0.0, 0.0) == 0.0f);
}

TEST_CASE("The head target is rate limited", "[BallSkill]") {
    REQUIRE(rate_limit(0.0, 1.0, 0.157) == Approx(0.157));
    REQUIRE(rate_limit(0.0, -1.0, 0.157) == Approx(-0.157));
    REQUIRE(rate_limit(0.5, 0.55, 0.157) == Approx(0.55));
}

TEST_CASE("mjlab joint names match JointIndexK1", "[BallSkill]") {
    REQUIRE(canonical("AAHead_yaw") == "head_yaw");
    REQUIRE(canonical("ALeft_Shoulder_Pitch") == "left_shoulder_pitch");
    REQUIRE(canonical("Right_Ankle_Roll") == "right_ankle_roll");
    REQUIRE(canonical("Head_Yaw") == JOINT_NAMES[0]);
}

TEST_CASE("The ball track matches mjlab's", "[BallSkill]") {
    // mjlab scripts/dribbling/ball_track_reference.py: the training code's output
    struct Case {
        const char* name;
        std::vector<std::array<double, 3>> detections;  // image age, x, y in the world
        double x, y, yaw;                               // the robot
        std::array<double, TRACK_DIM> expected;
    };
    const std::vector<Case> cases = {
        {"a pass rolling in",
         {{1.150000, 4.776066, 0.073497}, {1.116700, 4.681860, 0.064386}, {1.083400, 4.601084, 0.055955},
          {1.050100, 4.526990, 0.110202}, {1.016800, 4.411616, 0.116189}, {0.983500, 4.370841, 0.128058},
          {0.950200, 4.263187, 0.115939}, {0.916900, 4.208944, 0.115023}, {0.883600, 4.139168, 0.139594},
          {0.850300, 4.050624, 0.126654}, {0.817000, 3.947241, 0.115418}, {0.783700, 3.895834, 0.148038},
          {0.750400, 3.793117, 0.152958}, {0.717100, 3.697365, 0.167267}, {0.683800, 3.612100, 0.150653},
          {0.650500, 3.564288, 0.164940}, {0.617200, 3.490350, 0.176802}, {0.583900, 3.428201, 0.212460},
          {0.550600, 3.330163, 0.210220}, {0.517300, 3.197669, 0.200787}, {0.484000, 3.142810, 0.196728},
          {0.450700, 3.060586, 0.226335}, {0.417400, 2.991219, 0.232735}, {0.384100, 2.905748, 0.202179},
          {0.350800, 2.839727, 0.236899}, {0.317500, 2.753106, 0.217482}, {0.284200, 2.680956, 0.214369},
          {0.250900, 2.577894, 0.271713}, {0.217600, 2.512326, 0.271633}, {0.184300, 2.428738, 0.279919}},
         0.1,
         -0.2,
         0.3,
         {0.68254,
          -0.02421,
          -0.63264,
          0.31074,
          0.70000,
          0.18430,
          0.65042,
          -0.02506,
          -0.74811,
          0.30238,
          2.40000,
          0.18430}},
        {"a still ball",
         {{1.100000, 3.012226, -0.486471}, {1.060000, 3.008248, -0.499478}, {1.020000, 2.999436, -0.470745},
          {0.980000, 3.075778, -0.494636}, {0.940000, 3.008038, -0.512297}, {0.900000, 3.007584, -0.490103},
          {0.860000, 2.960654, -0.540527}, {0.820000, 3.011300, -0.502346}, {0.780000, 2.981523, -0.514757},
          {0.740000, 3.003313, -0.499764}, {0.700000, 3.002661, -0.509416}, {0.660000, 2.973449, -0.534123},
          {0.620000, 3.002405, -0.500936}, {0.580000, 2.992594, -0.479779}, {0.540000, 3.027175, -0.511922},
          {0.500000, 2.975377, -0.500361}, {0.460000, 2.989363, -0.510952}, {0.420000, 2.978666, -0.469624},
          {0.380000, 2.999601, -0.521743}, {0.340000, 3.001961, -0.487265}, {0.300000, 2.991944, -0.490753},
          {0.260000, 2.962483, -0.512284}, {0.220000, 3.003990, -0.515755}, {0.180000, 3.010743, -0.508696}},
         0.0,
         0.0,
         -0.4,
         {0.98786,
          0.23194,
          0.00930,
          -0.00523,
          0.60000,
          0.18000,
          0.98169,
          0.23125,
          -0.00684,
          -0.00582,
          2.40000,
          0.18000}},
        {"picked up and played again",
         {{0.900000, -2.500000, 4.000000},
          {0.800000, -2.500000, 4.000000},
          {0.350000, 3.544978, -0.031972},
          {0.316700, 3.429781, -0.028186},
          {0.283400, 3.307538, -0.009832},
          {0.250100, 3.255740, -0.052344},
          {0.216800, 3.172249, -0.009358},
          {0.183500, 3.068179, 0.000941}},
         0.5,
         0.5,
         2.8,
         {-0.74954,
          -0.09338,
          0.70106,
          0.20616,
          0.60000,
          0.18350,
          -0.74954,
          -0.09338,
          0.70106,
          0.20616,
          0.60000,
          0.18350}},
        {"one detection",
         {{0.200000, 1.000000, 0.400000}},
         0.0,
         0.1,
         0.0,
         {0.33333, 0.10000, 0.00000, 0.00000, 0.10000, 0.20000, 0.33333, 0.10000, 0.00000, 0.00000, 0.10000, 0.20000}},
        {"only old ones",
         {{0.900000, 1.000000, 0.400000}, {0.800000, 0.900000, 0.400000}, {0.700000, 0.800000, 0.380000}},
         0.0,
         0.0,
         0.0,
         {0.00000,
          0.00000,
          0.00000,
          0.00000,
          0.00000,
          0.40000,
          0.08667,
          0.10978,
          -0.26667,
          -0.02667,
          0.30000,
          0.70000}},
        {"too old",
         {{2.000000, 1.000000, 0.400000}},
         0.0,
         0.0,
         0.0,
         {0.00000, 0.00000, 0.00000, 0.00000, 0.00000, 0.40000, 0.00000, 0.00000, 0.00000, 0.00000, 0.00000, 1.20000}},
        {"none",
         {},
         0.0,
         0.0,
         0.0,
         {0.00000, 0.00000, 0.00000, 0.00000, 0.00000, 0.40000, 0.00000, 0.00000, 0.00000, 0.00000, 0.00000, 1.20000}},
    };
    const double now = 1000.0;
    for (const auto& c : cases) {
        BallTrack track;
        for (const auto& [age, x, y] : c.detections) {
            track.add(now - age, Eigen::Vector2d(x - c.x, y - c.y));
        }
        const auto out = track.input(now, c.yaw);
        for (std::size_t i = 0; i < TRACK_DIM; ++i) {
            INFO(c.name << ", number " << i);
            REQUIRE(static_cast<double>(out[i]) == Approx(c.expected[i]).margin(2e-4));
        }
    }
}

TEST_CASE("The ball track skips repeated images and forgets a world that jumped", "[BallSkill]") {
    BallTrack track;
    track.add(9.7, Eigen::Vector2d(2.0, 0.0));
    track.add(9.7, Eigen::Vector2d(2.0, 0.0));
    track.add(9.8, Eigen::Vector2d(1.8, 0.0));
    track.check_jump(10.0, 3.1);
    track.check_jump(10.02, -3.1);  // a small turn across +-pi
    REQUIRE(track.input(10.02, 0.0)[4] == Approx(0.2));
    track.check_jump(10.04, 0.0);
    REQUIRE(track.input(10.04, 0.0)[4] == 0.0f);
}

TEST_CASE("The torso is found where it was when an image was taken", "[BallSkill]") {
    TorsoTrack torso;
    REQUIRE_FALSE(torso.at(5.0).has_value());
    // Walking along x at 1 m/s for 2 s
    for (int i = 0; i <= 200; ++i) {
        torso.add(4.0 + 0.01 * i, Eigen::Vector2d(0.01 * i, 0.0));
    }
    REQUIRE(torso.at(5.84)->x() == Approx(1.84).margin(0.006));
    // Newer than the last pose, and older than the second kept: the nearest there is
    REQUIRE(torso.at(7.0)->x() == Approx(2.0));
    REQUIRE(torso.at(4.0)->x() == Approx(1.0).margin(0.02));
    // A time that goes backwards is left out
    torso.add(5.0, Eigen::Vector2d(9.0, 9.0));
    REQUIRE(torso.at(6.0)->x() == Approx(2.0));
}
