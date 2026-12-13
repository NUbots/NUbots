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

#include "SRIFReplayDump.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <cstdio>

#include "message/localisation/Field.hpp"

namespace module::tools {

    using message::localisation::Field;

    SRIFReplayDump::SRIFReplayDump(std::unique_ptr<NUClear::Environment> environment)
        : Reactor(std::move(environment)) {
        on<Trigger<Field>>().then([](const Field& field) {
            const Eigen::Isometry3d Hfw(field.Hfw);
            const Eigen::Matrix3d& C = field.covariance;
            const long long t_us     = std::chrono::duration_cast<std::chrono::microseconds>(
                                       NUClear::clock::now().time_since_epoch())
                                       .count();
            std::printf("FIELD %lld %.6f %.6f %.8f %.4e %.4e %.4e %.4e %.4e %.4e %d\n",
                        t_us,
                        Hfw.translation().x(),
                        Hfw.translation().y(),
                        std::atan2(Hfw.linear()(1, 0), Hfw.linear()(0, 0)),
                        C(0, 0),
                        C(0, 1),
                        C(0, 2),
                        C(1, 1),
                        C(1, 2),
                        C(2, 2),
                        int(field.localised));
            std::fflush(stdout);
        });
    }

}  // namespace module::tools
