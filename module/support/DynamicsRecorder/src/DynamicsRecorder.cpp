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
#include "DynamicsRecorder.hpp"

#include <cmath>
#include <sstream>

#include "extension/Configuration.hpp"

#include "message/actuation/ServoTarget.hpp"
#include "message/input/Sensors.hpp"

#include "utility/actuation/K1Joints.hpp"
#include "utility/input/ServoID.hpp"
#include "utility/nusim/ground_truth.hpp"

namespace module::support {

    using extension::Configuration;
    using message::actuation::ServoTargets;
    using message::input::Sensors;
    using utility::actuation::k1::SDK_ORDER;
    using utility::input::ServoID;
    using utility::nusim::GroundTruthState;

    namespace {
        double seconds(NUClear::clock::time_point t) {
            return std::chrono::duration<double>(t.time_since_epoch()).count();
        }
    }  // namespace

    DynamicsRecorder::DynamicsRecorder(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {

        on<Configuration>("DynamicsRecorder.yaml").then([this](const Configuration& config) {
            log_level = config["log_level"].as<NUClear::LogLevel>();
        });

        on<Trigger<GroundTruthState>, Sync<DynamicsRecorder>>().then([this](const GroundTruthState& gt) {
            truth.push_back({gt.time, gt.Hst, gt.rBSs, gt.vBs});
            while (truth.size() > 100) {
                truth.pop_front();
            }
        });

        // At the rate the policies run
        on<Every<50, Per<std::chrono::seconds>>, With<ServoTargets>, With<Sensors>, Sync<DynamicsRecorder>>().then(
            [this](const ServoTargets& sent, const Sensors& s) {
                if (sent.targets.size() < ServoID::NUMBER_OF_SERVOS || truth.size() < 2
                    || s.servo.size() < ServoID::NUMBER_OF_SERVOS) {
                    return;
                }
                const auto now = NUClear::clock::now();
                const auto ts  = s.timestamp;
                // Ground truth at the sensor sample's time, interpolated (else the nearest)
                Truth g = truth.back();
                for (std::size_t i = 1; i < truth.size(); ++i) {
                    if (truth[i - 1].time <= ts && ts <= truth[i].time) {
                        const double span   = seconds(truth[i].time) - seconds(truth[i - 1].time);
                        const double a      = span > 0 ? (seconds(ts) - seconds(truth[i - 1].time)) / span : 0.0;
                        g.Hst               = Eigen::Isometry3d::Identity();
                        g.Hst.translation() = (1 - a) * truth[i - 1].Hst.translation() + a * truth[i].Hst.translation();
                        g.Hst.linear()      = Eigen::Quaterniond(truth[i - 1].Hst.linear())
                                             .slerp(a, Eigen::Quaterniond(truth[i].Hst.linear()))
                                             .toRotationMatrix();
                        g.rBSs = (1 - a) * truth[i - 1].rBSs + a * truth[i].rBSs;
                        g.vBs  = (1 - a) * truth[i - 1].vBs + a * truth[i].vBs;
                        g.time = ts;
                        break;
                    }
                }
                const Eigen::Quaterniond q(g.Hst.linear());
                std::ostringstream line;
                line.precision(5);
                line << std::fixed << "DYNREC " << seconds(now) << ' ' << seconds(ts) << ' ' << seconds(g.time);
                for (const auto id : SDK_ORDER) {
                    line << ' ' << s.servo[id].present_position;
                }
                for (const auto id : SDK_ORDER) {
                    line << ' ' << s.servo[id].present_velocity;
                }
                for (int k = 0; k < 3; ++k) {
                    line << ' ' << s.gyroscope[k];
                }
                for (const auto id : SDK_ORDER) {
                    line << ' ' << sent.targets[id].position;
                }
                for (const auto id : SDK_ORDER) {
                    line << ' ' << sent.targets[id].gain;
                }
                for (const auto id : SDK_ORDER) {
                    line << ' ' << sent.targets[id].kd;
                }
                const auto& p = g.Hst.translation();
                line << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << q.w() << ' ' << q.x() << ' ' << q.y()
                     << ' ' << q.z();
                line << ' ' << g.rBSs.x() << ' ' << g.rBSs.y() << ' ' << g.rBSs.z() << ' ' << g.vBs.x() << ' '
                     << g.vBs.y() << ' ' << g.vBs.z();
                log<INFO>(line.str());
            });
    }

}  // namespace module::support
