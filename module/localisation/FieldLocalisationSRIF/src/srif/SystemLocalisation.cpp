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
#include "SystemLocalisation.hpp"


namespace module::localisation::srif {
    using utility::gaussian_filtering::gaussian::GaussianInfo;
    using utility::gaussian_filtering::measurement::Measurement;

    SystemLocalisation::SystemLocalisation(const GaussianInfo<double>& density) : SystemEstimator(density) {
        assert(density.dim() == nx);
    }

    SystemLocalisation* SystemLocalisation::clone() const {
        return new SystemLocalisation(*this);
    }

    // Rigid-body kinematics driven by the velocity states (templated for autodiff):
    //   d(rBFf)/dt = Rfb*vBb
    //   dq/dt      = 0.5*Xi(q)*omegaBb
    // Everything else is a random walk. vBb is modelled as nearly constant in the body frame,
    // so there is no Coriolis term.
    template <typename Scalar>
    static Eigen::VectorX<Scalar> dynamics_localisation_templated(const Eigen::VectorX<Scalar>& x) {
        assert(x.size() == SystemLocalisation::nx);

        const Eigen::Vector4<Scalar> q   = x.segment(SystemLocalisation::i_quat, 4);
        const Eigen::Matrix3<Scalar> Rfb = wxyz_to_mat(q);

        const Eigen::Vector3<Scalar> vBb     = x.segment(SystemLocalisation::i_vel, 3);
        const Eigen::Vector3<Scalar> omegaBb = x.segment(SystemLocalisation::i_omega, 3);

        Eigen::VectorX<Scalar> f(SystemLocalisation::nx);
        f.setZero();
        f.segment(SystemLocalisation::i_pos, 3) = Rfb * vBb;
        // Xi is linear in q, so there is no singularity at pitch = +-90 deg
        f.segment(SystemLocalisation::i_quat, 4) = Scalar(0.5) * wxyz_kinematics(q) * omegaBb;
        return f;
    }

    // The model is autonomous; u is unused but required by SystemBase.
    Eigen::VectorXd SystemLocalisation::dynamics(double /*t*/,
                                                 const Eigen::VectorXd& x,
                                                 const Eigen::VectorXd& /*u*/,
                                                 Eigen::MatrixXd& J) const {
        using autodiff::at;
        using autodiff::dual;
        using autodiff::jacobian;
        using autodiff::wrt;

        Eigen::VectorX<dual> xdual = x.cast<dual>();
        auto func                  = [&](const Eigen::VectorX<dual>& xd) -> Eigen::VectorX<dual> {
            return dynamics_localisation_templated<dual>(xd);
        };

        Eigen::VectorX<dual> fdual;
        J = jacobian(func, wrt(xdual), at(xdual), fdual);

        Eigen::VectorXd f(x.size());
        for (Eigen::Index i = 0; i < f.size(); ++i) {
            f(i) = val(fdual(i));
        }
        return f;
    }

    Eigen::VectorXd SystemLocalisation::input(double, const Eigen::VectorXd&) const {
        // Autonomous: odometry and gyroscope enter as measurements of the velocity states
        return Eigen::VectorXd();
    }

    GaussianInfo<double> SystemLocalisation::process_noise_density(double dt) const {
        // dw ~ N^{-1}(0, LambdaQ/dt), i.e., cov(dw) = Q*dt
        Eigen::VectorXd sigma(nx);
        if (diffusing_) {
            // Hardware biases keep their ordinary PSDs; a fall does not change them
            sigma << params.sigma_pos_xy_disturbed, params.sigma_pos_xy_disturbed, params.sigma_pos_z_disturbed,
                quaternion_sigma(params.sigma_att_disturbed, params.sigma_yaw_disturbed),
                Eigen::Vector3d::Constant(params.sigma_vel_disturbed),
                Eigen::Vector3d::Constant(params.sigma_omega_disturbed),
                Eigen::Vector3d::Constant(params.sigma_gyro_bias), params.sigma_cam_bias, params.sigma_cam_bias;
        }
        else {
            sigma << params.sigma_pos_xy, params.sigma_pos_xy, params.sigma_pos_z,
                quaternion_sigma(params.sigma_att, params.sigma_yaw), Eigen::Vector3d::Constant(params.sigma_vel),
                Eigen::Vector3d::Constant(params.sigma_omega), Eigen::Vector3d::Constant(params.sigma_gyro_bias),
                params.sigma_cam_bias, params.sigma_cam_bias;
        }

        Eigen::MatrixXd XiQ = Eigen::MatrixXd::Zero(nx, nx);
        XiQ.diagonal()      = (sigma * std::sqrt(dt)).cwiseInverse();
        return GaussianInfo<double>::from_sqrt_info(XiQ);
    }

    std::vector<Eigen::Index> SystemLocalisation::process_noise_index() const {
        // Every state takes process noise; built from nx so it cannot disagree with
        // process_noise_density's dimension
        std::vector<Eigen::Index> idx(nx);
        std::iota(idx.begin(), idx.end(), Eigen::Index{0});
        return idx;
    }

    Eigen::Vector3d SystemLocalisation::body_velocity_from_odometry(const SensorsSample& a,
                                                                    const SensorsSample& b,
                                                                    double max_gap) {
        const Eigen::Vector3d invalid = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

        const double dt = b.t - a.t;
        if (dt <= 0 || dt > max_gap) {
            return invalid;
        }

        // Torso pose in world: Twt = Htw^{-1}
        const Eigen::Isometry3d Twta = a.Htw.inverse();
        const Eigen::Isometry3d Twtb = b.Htw.inverse();
        if (!Twta.translation().allFinite() || !Twtb.translation().allFinite() || !Twta.linear().allFinite()
            || !Twtb.linear().allFinite()) {
            return invalid;
        }

        // The relative pose is already a body-frame increment
        const Eigen::Vector3d vBb = (Twta.inverse() * Twtb).translation() / dt;
        return vBb.allFinite() ? vBb : invalid;
    }

    void SystemLocalisation::reset_to(const GaussianInfo<double>& new_density, double time) {
        assert(new_density.dim() == nx);
        density = new_density;
        time_   = time;
    }

    void SystemLocalisation::inflate_covariance(const Eigen::VectorXd& extra_var) {
        assert(extra_var.size() == nx);
        assert((extra_var.array() >= 0.0).all());
        inflate_covariance(Eigen::MatrixXd(extra_var.asDiagonal()));
    }

    void SystemLocalisation::inflate_covariance(const Eigen::MatrixXd& extra_cov) {
        assert(extra_cov.rows() == nx && extra_cov.cols() == nx);

        Eigen::MatrixXd P = density.cov();
        P += extra_cov;
        // Symmetrise before the Cholesky in from_moment
        P       = 0.5 * (P + P.transpose()).eval();
        density = GaussianInfo<double>::from_moment(density.mean(), P);
    }

    // Project one density's attitude mean back onto the unit sphere.
    static GaussianInfo<double> project_quaternion(const GaussianInfo<double>& g) {
        Eigen::VectorXd mu = g.mean();
        const double n     = mu.segment<4>(SystemLocalisation::i_quat).norm();
        if (!(n > 1e-9)) {
            return g;  // Degenerate: leave it for the norm prior to pull back
        }
        mu.segment<4>(SystemLocalisation::i_quat) /= n;
        // q and -q are the same rotation; keep the mean in the w >= 0 hemisphere
        if (mu(SystemLocalisation::i_quat) < 0.0) {
            mu.segment<4>(SystemLocalisation::i_quat) = -mu.segment<4>(SystemLocalisation::i_quat);
        }
        return GaussianInfo<double>::from_moment(mu, g.cov());
    }

    void SystemLocalisation::predict(double time) {
        SystemEstimator::predict(time);
        // Integrating qdot drifts off the unit sphere at second order
        density = project_quaternion(density);
    }

    void SystemLocalisation::normalise_quaternion() {
        // Projects the mean onto the unit sphere; MeasurementQuaternionNorm is only a soft prior.
        // The covariance is unchanged: to first order the projection is the identity on the
        // attitude directions.
        density = project_quaternion(density);
    }

    void SystemLocalisation::process(Event& event) {
        event.process(*this);
        normalise_quaternion();
    }

    Eigen::VectorXd SystemLocalisation::mirror_state(const Eigen::VectorXd& x) {
        assert(x.size() == nx);
        // Premultiply the pose by Rz(pi) about the field centre: negate x and y, and apply
        // qz(pi) (x) q, i.e. (w,x,y,z) -> (-z,-y,x,w). Body-fixed velocities, rates and biases
        // are invariant.
        Eigen::VectorXd y    = x;
        y(0)                 = -x(0);
        y(1)                 = -x(1);
        y.segment<4>(i_quat) = mirror_quat_map() * Eigen::Vector4d(x.segment<4>(i_quat));
        return y;
    }
}  // namespace module::localisation::srif
