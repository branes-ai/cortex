// SPDX-License-Identifier: MIT
//
// branes/sdk/sfm/joint_init.hpp — the dynamic initialization as one
// maximum-likelihood fit of the tracks and the IMU over the init window (#628).
//
// The two-step initialization (init_window.hpp, then ImuInitializer::try_dynamic)
// recovers the camera poses from the images alone and then aligns them with the
// IMU by linear least squares, which takes those poses as exact. They are not:
// over a 1 s window their noise is as large as the accelerations the metric scale
// is read from, and noise in a regressor pulls the fitted scale toward zero. On
// EuRoC trajectories with 1 px of track noise the recovered scale was 0.23 of the
// true one (median), so the seed said "nearly still" on a platform moving at 1 m/s.
//
// Here the images are fitted directly. Over a window this short the IMU's own
// noise is far below a pixel, so the trajectory is a function of its start:
//
//   R(t) = R₀·ΔR(t; b_g)
//   v(t) = v₀ + g·t + R₀·Δv(t; b_g, b_a)
//   p(t) = v₀·t + ½·g·t² + R₀·Δp(t; b_g, b_a)
//
// and the unknowns are x = (R₀, v₀, b_g, b_a), 12 in all, plus each track's
// landmark in inverse depth from its first view. Gravity is known, so scale is
// metric throughout and there is no scale unknown. Levenberg–Marquardt on the
// whitened reprojection error, the landmarks eliminated by the Schur complement,
// leaves a 12 × 12 solve per step, whose inverse at the solution is what the track
// noise leaves unknown. That covariance is carried to the last frame. The IMU's
// noise is added to it twice over, through the same linearization: what it does to
// the state along the window, and how it misleads the fit, which takes the IMU as
// exact. With good tracks the second is most of the error in the biases.
//
// Clean-room from Dong-Si & Mourikis, "Estimator initialization in vision-aided
// inertial navigation with unknown camera-IMU calibration" (IROS 2012), and
// Martinelli, "Closed-form solution of visual-inertial structure from motion"
// (IJCV 2014), for the state at the window's start as the unknown; Forster et al.
// (TRO 2017) for the preintegrated deltas and their bias Jacobians; Civera,
// Davison & Montiel (TRO 2008) for inverse depth; Triggs et al. (1999) for the
// Schur complement. Header-only, C++20, type-generic.

#ifndef BRANES_SDK_SFM_JOINT_INIT_HPP
#define BRANES_SDK_SFM_JOINT_INIT_HPP

#include <branes/math/lie/so3.hpp>
#include <branes/sdk/imu_preintegration.hpp>
#include <branes/sdk/msckf/camera_updater.hpp>  // CameraExtrinsics, PixelNoise
#include <branes/sdk/msckf/dense.hpp>
#include <branes/sdk/sfm/bundle_adjust.hpp>  // detail::inverse3, detail::huber_cost
#include <branes/sdk/sfm/init_window.hpp>    // InitFrame

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace branes::sdk::sfm {

template <math::Scalar T>
struct JointInitOptions {
    T track_sigma = T{1} / T{460};           ///< track noise per image coordinate, normalized units
    const msckf::PixelNoise<T>* noise = {};  ///< the noise's shape through the lens; null = isotropic
    T gravity = T{981} / T{100};
    T gyro_noise_density = T{0};   ///< rad/s/√Hz, for the covariance at the window's end
    T accel_noise_density = T{0};  ///< m/s²/√Hz
    T gyro_bias_sigma = T(0.1);    ///< prior on b_g about zero (the filter's own)
    T accel_bias_sigma = T(0.2);   ///< prior on b_a about zero (VioConfig::accel_bias_prior_sigma)
    T yaw_sigma = T(0.1);          ///< yaw is a gauge: this is only what the seed claims about it
    T velocity_sigma = T{10};      ///< weak prior on v₀, so a window without motion stays solvable
    T inverse_depth = T(0.3);      ///< every landmark starts here (1/m)
    /// How weakly they are held to it, all of them together. One σ per landmark
    /// would count a guess at the scene's depth once per track, and a window at
    /// constant velocity, where nothing measures the scale, would pass for one
    /// that knows its speed.
    T inverse_depth_sigma = T{1};
    T huber = T{3};                    ///< whitened residual above which an observation counts linearly
    std::size_t min_views = 3;         ///< tracks seen in fewer frames are not used
    std::size_t min_tracks = 15;       ///< fewer than this: declined
    std::size_t max_iterations = 100;  ///< most windows need 11, one in ten over 60
    /// Accept only if the velocity at the window's end is known to this σ along
    /// its worst axis (m/s). It is the σ a fresh filter state claims.
    T max_velocity_sigma = T(0.1);
    /// Accept only if the window's displacement is known to this share of its
    /// length, that is, three σ away from zero. A window whose scale nothing
    /// measures can shrink the whole motion to nearly nothing, and a σ in m/s
    /// shrinks with it (#628).
    T max_scale_sigma = T{1} / T{3};
    /// Accept only if the translation moved a landmark at the median depth by
    /// this many track σ. Below it the images do not tell a resting platform
    /// from one moving past a distant scene.
    T min_parallax_sigmas = T{10};
    T max_reduced_chi2 = T{3};  ///< accept only if the kept observations fit this well
    /// Accept only if at most this share of the observations was dropped: more
    /// than slipped tracks explain means that the fit, not the tracks, is off.
    T max_rejected = T(0.2);
};

enum class JointInitStatus : int {
    Ok = 0,
    TooFewFrames = 1,
    TooFewTracks = 2,
    NotConverged = 3,       ///< no step lowered the cost, or the system is singular
    PoorFit = 4,            ///< max_reduced_chi2
    NoParallax = 5,         ///< min_parallax_sigmas
    VelocityUncertain = 6,  ///< max_velocity_sigma
    ScaleUncertain = 7,     ///< max_scale_sigma
};

/// The state at the window's last frame, in a world with gravity along −z and
/// that frame's IMU position as the origin.
template <math::Scalar T>
struct JointInitResult {
    using SO3 = math::lie::SO3<T>;
    bool success = false;
    JointInitStatus status = JointInitStatus::TooFewFrames;
    SO3 R_world_imu{};
    Vec3<T> velocity{};
    Vec3<T> gyro_bias{};
    Vec3<T> accel_bias{};
    /// 12 × 12 covariance of (δθ, δv, δb_g, δb_a), R = R̂·Exp(δθ).
    msckf::DynMat<T> covariance{12, 12};
    T velocity_sigma = T{0};   ///< along the worst axis
    T reduced_chi2 = T{0};     ///< of the kept observations
    T parallax_sigmas = T{0};  ///< see JointInitOptions::min_parallax_sigmas
    T scale_sigma = T{0};      ///< σ of the displacement along itself ÷ its length
    Vec3<T> displacement{};    ///< IMU position at the last frame minus the first
    std::size_t tracks = 0;    ///< landmarks used
    std::size_t rejected = 0;  ///< observations dropped as outliers
    std::size_t iterations = 0;
};

namespace detail {

template <math::Scalar T>
struct JointInitProblem {
    static constexpr std::size_t kDim = 12;  ///< δθ₀, δv₀, δb_g, δb_a
    using SO3 = math::lie::SO3<T>;
    using V = Vec3<T>;
    using M = Mat3<T>;

    struct Obs {
        std::size_t frame = 0;
        Vec2<T> x{};
        std::array<T, 4> W{};  ///< whitening, row-major 2×2
        bool on = true;
    };
    struct Track {
        std::vector<Obs> obs;  ///< the first one is the anchor view
        bool on = true;
    };
    struct Point {
        T x{}, y{}, rho{};  ///< in the anchor camera: (x, y, 1)/ρ
    };
    struct State {
        SO3 R0{};
        V v0{}, bg{}, ba{};
        std::vector<Point> pts;
    };
    struct Pose {
        SO3 R{};
        V p{}, v{};
        std::array<T, 72> J{};  ///< ∂(δθ, δp)/∂x, row-major 6×12
    };
    struct Normal {
        msckf::DynMat<T> H{kDim, kDim}, g{kDim, 1};
        std::vector<std::array<T, 9>> Hp;
        std::vector<V> gp;
        std::vector<std::array<T, 36>> C;  ///< 12×3 coupling per point
    };

    std::span<const InitFrame<T>> frames;
    msckf::CameraExtrinsics<T> extr;
    JointInitOptions<T> opt;
    std::vector<Track> tracks;

    [[nodiscard]] std::vector<Pose> trajectory(const State& s) const {
        std::vector<Pose> out(frames.size());
        ImuPreintegrator<T> q(s.bg, s.ba);
        const V g{{T{0}, T{0}, -opt.gravity}};
        const M R0 = s.R0.matrix();
        for (std::size_t f = 0; f < frames.size(); ++f) {
            if (f > 0)
                for (const auto& u : frames[f].imu)
                    q.integrate(u.gyro, u.accel, u.dt);
            const T t = q.delta_time();
            Pose& o = out[f];
            o.R = s.R0 * q.delta_rotation();
            o.v = s.v0 + g * t + R0 * q.delta_velocity();
            o.p = s.v0 * t + g * (t * t / T{2}) + R0 * q.delta_position();
            const M a = ld::transpose(q.delta_rotation().matrix());
            const M& b = q.d_rotation_d_gyro_bias();
            const M c = R0 * ld::hat(q.delta_position());
            const M d = R0 * q.d_position_d_gyro_bias();
            const M e = R0 * q.d_position_d_accel_bias();
            for (std::size_t i = 0; i < 3; ++i) {
                o.J[(3 + i) * kDim + 3 + i] = t;
                for (std::size_t j = 0; j < 3; ++j) {
                    o.J[i * kDim + j] = a(i, j);
                    o.J[i * kDim + 6 + j] = b(i, j);
                    o.J[(3 + i) * kDim + j] = -c(i, j);
                    o.J[(3 + i) * kDim + 6 + j] = d(i, j);
                    o.J[(3 + i) * kDim + 9 + j] = e(i, j);
                }
            }
        }
        return out;
    }

    struct Jacobians {
        std::array<T, 24> x{};                ///< 2×12, in the state at the start
        std::array<T, 6> point{};             ///< 2×3, in the landmark
        std::array<T, 12> anchor{}, frame{};  ///< 2×6, in (δθ, δp) of the two poses
    };

    /// The whitened residual of one observation, and with `J` its Jacobians. False
    /// behind the camera. The point is carried scaled by ρ, so a landmark at
    /// infinity is regular.
    [[nodiscard]] bool
    residual(const Point& q, const Pose& a, const Pose& f, const Obs& o, std::array<T, 2>& r, Jacobians* J) const {
        const M Ric = extr.R_imu_cam.matrix(), A = ld::transpose(Ric);
        const V m{{q.x, q.y, T{1}}};
        const V da = Ric * m + extr.p_imu_cam * q.rho;                 // in the anchor's body, ×ρ
        const V b = f.R.inverse() * (a.R * da + (a.p - f.p) * q.rho);  // in the observing body, ×ρ
        const V y = A * (b - extr.p_imu_cam * q.rho);
        if (!(y[2] > T(1e-3)))
            return false;
        const T iz = T{1} / y[2];
        const T e0 = y[0] * iz - o.x[0], e1 = y[1] * iz - o.x[1];
        r = {o.W[0] * e0 + o.W[1] * e1, o.W[2] * e0 + o.W[3] * e1};
        if (J == nullptr)
            return true;
        const std::array<T, 6> K{iz, T{0}, -y[0] * iz * iz, T{0}, iz, -y[1] * iz * iz};
        std::array<T, 6> WK{};
        for (std::size_t i = 0; i < 2; ++i)
            for (std::size_t j = 0; j < 3; ++j)
                WK[i * 3 + j] = o.W[i * 2] * K[j] + o.W[i * 2 + 1] * K[3 + j];
        const M ARf = A * ld::transpose(f.R.matrix());
        const M Ra = a.R.matrix();
        const M dthf = A * ld::hat(b);            // ∂y/∂δθ_f
        const M dtha = (ARf * Ra) * ld::hat(da);  // −∂y/∂δθ_a
        const M dm = ARf * Ra * Ric;              // ∂y/∂m
        const V drho = ARf * (Ra * extr.p_imu_cam + (a.p - f.p)) - A * extr.p_imu_cam;
        for (std::size_t i = 0; i < 2; ++i) {
            for (std::size_t l = 0; l < 3; ++l) {
                T f_th = T{0}, a_th = T{0}, a_p = T{0}, m_l = T{0};
                for (std::size_t j = 0; j < 3; ++j) {
                    f_th += WK[i * 3 + j] * dthf(j, l);
                    a_th -= WK[i * 3 + j] * dtha(j, l);
                    a_p += WK[i * 3 + j] * ARf(j, l) * q.rho;
                    m_l += WK[i * 3 + j] * (l < 2 ? dm(j, l) : drho[j]);
                }
                J->frame[i * 6 + l] = f_th;
                J->frame[i * 6 + 3 + l] = -a_p;
                J->anchor[i * 6 + l] = a_th;
                J->anchor[i * 6 + 3 + l] = a_p;
                J->point[i * 3 + l] = m_l;
            }
            for (std::size_t k = 0; k < kDim; ++k) {
                T z = T{0};
                for (std::size_t l = 0; l < 6; ++l)
                    z += J->frame[i * 6 + l] * f.J[l * kDim + k] + J->anchor[i * 6 + l] * a.J[l * kDim + k];
                J->x[i * kDim + k] = z;
            }
        }
        return true;
    }

    /// The cost at `s`, and with `n` the normal equations there.
    [[nodiscard]] T cost(const State& s, const std::vector<Pose>& poses, Normal* n) const {
        T c = T{0};
        std::size_t used = 0;
        for (const Track& t : tracks)
            used += t.on ? 1 : 0;
        const T depth_weight = T{1} / (opt.inverse_depth_sigma * ld::sqrt_(static_cast<T>(used > 0 ? used : 1)));
        for (std::size_t p = 0; p < tracks.size(); ++p) {
            if (!tracks[p].on)
                continue;
            const Pose& a = poses[tracks[p].obs.front().frame];
            for (const Obs& o : tracks[p].obs) {
                if (!o.on)
                    continue;
                std::array<T, 2> r{};
                Jacobians jac;
                if (!residual(s.pts[p], a, poses[o.frame], o, r, n ? &jac : nullptr)) {
                    c += T{10000};  // behind the camera: no gradient, but never an improvement
                    continue;
                }
                T w = T{1};
                c += huber_cost<T>(r[0] * r[0] + r[1] * r[1], opt.huber, &w);
                if (n == nullptr)
                    continue;
                const auto& J = jac.x;
                const auto& Q = jac.point;
                for (std::size_t i = 0; i < kDim; ++i) {
                    for (std::size_t j = 0; j < kDim; ++j)
                        n->H(i, j) += w * (J[i] * J[j] + J[kDim + i] * J[kDim + j]);
                    n->g(i, 0) += w * (J[i] * r[0] + J[kDim + i] * r[1]);
                    for (std::size_t j = 0; j < 3; ++j)
                        n->C[p][i * 3 + j] += w * (J[i] * Q[j] + J[kDim + i] * Q[3 + j]);
                }
                for (std::size_t i = 0; i < 3; ++i) {
                    for (std::size_t j = 0; j < 3; ++j)
                        n->Hp[p][i * 3 + j] += w * (Q[i] * Q[j] + Q[3 + i] * Q[3 + j]);
                    n->gp[p][i] += w * (Q[i] * r[0] + Q[3 + i] * r[1]);
                }
            }
            const T iw = depth_weight;
            const T d = (s.pts[p].rho - opt.inverse_depth) * iw;
            c += d * d;
            if (n) {
                n->Hp[p][8] += iw * iw;
                n->gp[p][2] += d * iw;
            }
        }
        const auto prior = [&](std::size_t at, const V& x, T sigma) {
            const T iw = T{1} / sigma;
            for (std::size_t i = 0; i < 3; ++i) {
                c += x[i] * iw * x[i] * iw;
                if (n) {
                    n->H(at + i, at + i) += iw * iw;
                    n->g(at + i, 0) += x[i] * iw * iw;
                }
            }
        };
        prior(3, s.v0, opt.velocity_sigma);
        prior(6, s.bg, opt.gyro_bias_sigma);
        prior(9, s.ba, opt.accel_bias_sigma);
        // Yaw is a gauge: the cost does not depend on it, so it gets a weight that
        // keeps the system regular and no residual of its own.
        if (n) {
            const V u = s.R0.inverse() * V{{T{0}, T{0}, T{1}}};
            const T iw = T{1} / opt.yaw_sigma;
            for (std::size_t i = 0; i < 3; ++i)
                for (std::size_t j = 0; j < 3; ++j)
                    n->H(i, j) += u[i] * u[j] * iw * iw;
        }
        return c;
    }

    [[nodiscard]] Normal normal(const State& s, const std::vector<Pose>& poses) const {
        Normal n;
        n.Hp.assign(tracks.size(), {});
        n.gp.assign(tracks.size(), V{});
        n.C.assign(tracks.size(), {});
        (void)cost(s, poses, &n);
        return n;
    }

    /// Eliminate the landmarks, with Marquardt damping `lambda`. False if one of
    /// them cannot be: left in, it would count as known exactly.
    [[nodiscard]] bool reduce(
        const Normal& n, T lambda, msckf::DynMat<T>& A, msckf::DynMat<T>& b, std::vector<std::array<T, 9>>& Hi) const {
        A = n.H;
        b = n.g;
        for (std::size_t i = 0; i < kDim; ++i)
            A(i, i) += lambda * n.H(i, i);
        Hi.assign(tracks.size(), {});
        for (std::size_t p = 0; p < tracks.size(); ++p) {
            if (!tracks[p].on)
                continue;
            auto h = n.Hp[p];
            for (std::size_t i = 0; i < 3; ++i)
                h[i * 4] += lambda * h[i * 4];
            if (!(h[0] > T{0}) && !(h[4] > T{0}))
                continue;  // every view is behind the camera: it adds nothing to A
            // Scaled to a unit diagonal first: a far landmark's depth is known many
            // orders of magnitude less well than its direction.
            std::array<T, 3> d{};
            for (std::size_t i = 0; i < 3; ++i) {
                if (!(h[i * 4] > T{0}))
                    return false;
                d[i] = T{1} / ld::sqrt_(h[i * 4]);
            }
            for (std::size_t i = 0; i < 3; ++i)
                for (std::size_t j = 0; j < 3; ++j)
                    h[i * 3 + j] *= d[i] * d[j];
            if (!inverse3<T>(h, Hi[p]))
                return false;
            for (std::size_t i = 0; i < 3; ++i)
                for (std::size_t j = 0; j < 3; ++j)
                    Hi[p][i * 3 + j] *= d[i] * d[j];
            std::array<T, 36> W{};
            for (std::size_t i = 0; i < kDim; ++i)
                for (std::size_t j = 0; j < 3; ++j)
                    for (std::size_t k = 0; k < 3; ++k)
                        W[i * 3 + j] += n.C[p][i * 3 + k] * Hi[p][k * 3 + j];
            for (std::size_t i = 0; i < kDim; ++i) {
                for (std::size_t j = 0; j < kDim; ++j)
                    for (std::size_t k = 0; k < 3; ++k)
                        A(i, j) -= W[i * 3 + k] * n.C[p][j * 3 + k];
                for (std::size_t k = 0; k < 3; ++k)
                    b(i, 0) -= W[i * 3 + k] * n.gp[p][k];
            }
        }
        return true;
    }

    /// How the reduced normal equations answer to an error in the trajectory that
    /// the fit takes as exact: per frame ∂b/∂(δθ, δp), row-major 12×6, with b and
    /// `Hi` as in `reduce`. An error η in frame f moves the solution by −A⁻¹·B_f·η.
    [[nodiscard]] std::vector<std::array<T, 72>> trajectory_coupling(const State& s,
                                                                     const std::vector<Pose>& poses,
                                                                     const Normal& n,
                                                                     const std::vector<std::array<T, 9>>& Hi) const {
        std::vector<std::array<T, 72>> B(poses.size());
        for (std::size_t p = 0; p < tracks.size(); ++p) {
            if (!tracks[p].on)
                continue;
            std::array<T, 36> W{};  // C·Hi, as in `reduce`
            for (std::size_t i = 0; i < kDim; ++i)
                for (std::size_t j = 0; j < 3; ++j)
                    for (std::size_t k = 0; k < 3; ++k)
                        W[i * 3 + j] += n.C[p][i * 3 + k] * Hi[p][k * 3 + j];
            const std::size_t anchor = tracks[p].obs.front().frame;
            for (const Obs& o : tracks[p].obs) {
                std::array<T, 2> r{};
                Jacobians J;
                if (!o.on || !residual(s.pts[p], poses[anchor], poses[o.frame], o, r, &J))
                    continue;
                T w = T{1};
                (void)huber_cost<T>(r[0] * r[0] + r[1] * r[1], opt.huber, &w);
                for (std::size_t i = 0; i < kDim; ++i)
                    for (std::size_t m = 0; m < 2; ++m) {
                        T e = J.x[m * kDim + i];
                        for (std::size_t j = 0; j < 3; ++j)
                            e -= W[i * 3 + j] * J.point[m * 3 + j];
                        for (std::size_t l = 0; l < 6; ++l) {
                            B[o.frame][i * 6 + l] += w * e * J.frame[m * 6 + l];
                            B[anchor][i * 6 + l] += w * e * J.anchor[m * 6 + l];
                        }
                    }
            }
        }
        return B;
    }

    /// Levenberg–Marquardt from `s`, in place. False if the first system is singular.
    [[nodiscard]] bool solve(State& s, std::size_t& iterations) const {
        auto poses = trajectory(s);
        T current = cost(s, poses, nullptr);
        T lambda = T{1} / T{1000};
        for (std::size_t it = 0; it < opt.max_iterations; ++it) {
            const Normal n = normal(s, poses);
            bool stepped = false;
            for (int attempt = 0; attempt < 12 && !stepped; ++attempt) {
                msckf::DynMat<T> A, b, L;
                std::vector<std::array<T, 9>> Hi;
                if (!reduce(n, lambda, A, b, Hi) || !msckf::cholesky(A, L)) {
                    lambda *= T{10};
                    continue;
                }
                const auto d = msckf::cholesky_solve(L, b);  // the step is −d
                const auto step = [&](std::size_t at) { return V{{-d(at, 0), -d(at + 1, 0), -d(at + 2, 0)}}; };
                State x = s;
                x.R0 = s.R0 * SO3::exp(step(0));
                x.v0 = s.v0 + step(3);
                x.bg = s.bg + step(6);
                x.ba = s.ba + step(9);
                for (std::size_t p = 0; p < tracks.size(); ++p) {
                    if (!tracks[p].on)
                        continue;
                    V rhs = n.gp[p];
                    for (std::size_t j = 0; j < 3; ++j)
                        for (std::size_t i = 0; i < kDim; ++i)
                            rhs[j] -= n.C[p][i * 3 + j] * d(i, 0);
                    std::array<T, 3> dp{};
                    for (std::size_t i = 0; i < 3; ++i)
                        for (std::size_t j = 0; j < 3; ++j)
                            dp[i] -= Hi[p][i * 3 + j] * rhs[j];
                    x.pts[p].x += dp[0];
                    x.pts[p].y += dp[1];
                    x.pts[p].rho += dp[2];
                    if (!(x.pts[p].rho > T{0}))
                        x.pts[p].rho = T{0};  // at infinity, not behind the camera
                }
                auto next_poses = trajectory(x);
                const T next = cost(x, next_poses, nullptr);
                if (next < current) {
                    const T decrease = current - next;
                    s = std::move(x);
                    poses = std::move(next_poses);
                    current = next;
                    lambda = lambda > T(1e-8) ? lambda / T{10} : lambda;
                    stepped = true;
                    ++iterations;
                    if (decrease < T(1e-2))  // of a χ²: far below what moves the estimate
                        return true;
                } else {
                    lambda *= T{10};
                }
            }
            if (!stepped)
                return it > 0;  // no damping lowers the cost: at a minimum
        }
        return false;  // still moving: a longer window will tell
    }
};

}  // namespace detail

/// Fit the window. `frames` carry their raw IMU steps (`InitFrame::imu`); the
/// track ids and normalized observations are those of the two-step path.
template <math::Scalar T>
[[nodiscard]] JointInitResult<T> joint_init(std::span<const InitFrame<T>> frames,
                                            const msckf::CameraExtrinsics<T>& extr,
                                            const JointInitOptions<T>& opt = {}) {
    using P = detail::JointInitProblem<T>;
    using SO3 = math::lie::SO3<T>;
    constexpr std::size_t kDim = P::kDim;
    JointInitResult<T> out;
    if (frames.size() < 3 || !(opt.track_sigma > T{0}))
        return out;

    P prob{frames, extr, opt, {}};
    std::vector<std::pair<std::uint64_t, typename P::Track>> found;
    for (std::size_t f = 0; f < frames.size(); ++f) {
        if (frames[f].ids.size() != frames[f].obs.size() || (f > 0 && frames[f].imu.empty()))
            return out;
        for (std::size_t i = 0; i < frames[f].ids.size(); ++i) {
            typename P::Obs o;
            o.frame = f;
            o.x = frames[f].obs[i];
            const T is = T{1} / opt.track_sigma;
            o.W = {is, T{0}, T{0}, is};
            if (opt.noise != nullptr) {
                const auto w = opt.noise->whitener(o.x);
                for (std::size_t k = 0; k < 4; ++k)
                    o.W[k] = w[k] * is;
            }
            const auto it =
                std::find_if(found.begin(), found.end(), [&](const auto& t) { return t.first == frames[f].ids[i]; });
            if (it == found.end())
                found.push_back({frames[f].ids[i], typename P::Track{{o}, true}});
            else
                it->second.obs.push_back(o);
        }
    }
    typename P::State s;
    for (auto& [id, t] : found)
        if (t.obs.size() >= opt.min_views) {
            s.pts.push_back({t.obs.front().x[0], t.obs.front().x[1], opt.inverse_depth});
            prob.tracks.push_back(std::move(t));
        }
    out.status = JointInitStatus::TooFewTracks;
    if (prob.tracks.size() < opt.min_tracks)
        return out;

    // Start: up along the window's mean specific force, everything else at zero.
    ImuPreintegrator<T> whole;
    for (std::size_t f = 1; f < frames.size(); ++f)
        for (const auto& u : frames[f].imu)
            whole.integrate(u.gyro, u.accel, u.dt);
    out.status = JointInitStatus::NotConverged;
    const T fn = ld::norm(whole.delta_velocity());
    if (!(fn > T{0}) || !(whole.delta_time() > T{0}))
        return out;
    {
        const Vec3<T> up = whole.delta_velocity() * (T{1} / fn);
        const Vec3<T> ez{{T{0}, T{0}, T{1}}};
        const Vec3<T> axis = ld::cross(up, ez);
        const T sn = ld::norm(axis), cs = ld::dot(up, ez);
        if (sn > math::at_least_roundoff(T(1e-9)))
            s.R0 = SO3::exp(axis * (ld::atan2_(sn, cs) / sn));
        else if (cs < T{0})
            s.R0 = SO3::exp(Vec3<T>{{ld::atan2_(T{0}, T{-1}), T{0}, T{0}}});
    }

    if (!prob.solve(s, out.iterations))
        return out;
    // Drop what the fit does not explain (a slipped track), and fit again.
    {
        const auto poses = prob.trajectory(s);
        std::size_t left = 0;
        for (std::size_t p = 0; p < prob.tracks.size(); ++p) {
            auto& t = prob.tracks[p];
            std::size_t views = 0;
            for (auto& o : t.obs) {
                std::array<T, 2> r{};
                o.on = prob.residual(s.pts[p], poses[t.obs.front().frame], poses[o.frame], o, r, nullptr) &&
                       r[0] * r[0] + r[1] * r[1] <= T(13.8);  // χ²₂ at 0.1 %
                views += o.on ? 1 : 0;
                out.rejected += o.on ? 0 : 1;
            }
            t.on = views >= opt.min_views;
            left += t.on ? 1 : 0;
        }
        out.status = JointInitStatus::TooFewTracks;
        if (left < opt.min_tracks)
            return out;
        std::size_t all = 0;
        for (const auto& t : prob.tracks)
            all += t.obs.size();
        out.status = JointInitStatus::PoorFit;
        if (static_cast<T>(out.rejected) > opt.max_rejected * static_cast<T>(all))
            return out;
        out.status = JointInitStatus::NotConverged;
        if (out.rejected > 0 && !prob.solve(s, out.iterations))
            return out;
    }

    const auto poses = prob.trajectory(s);
    // The fit of the kept observations, and how far translation moved them.
    T chi2 = T{0};
    std::size_t rows = 0;
    std::vector<T> rho;
    for (std::size_t p = 0; p < prob.tracks.size(); ++p) {
        const auto& t = prob.tracks[p];
        if (!t.on)
            continue;
        ++out.tracks;
        rho.push_back(s.pts[p].rho);
        for (const auto& o : t.obs) {
            std::array<T, 2> r{};
            if (o.on && prob.residual(s.pts[p], poses[t.obs.front().frame], poses[o.frame], o, r, nullptr)) {
                chi2 += r[0] * r[0] + r[1] * r[1];
                rows += 2;
            }
        }
    }
    const std::size_t unknowns = 3 * out.tracks + kDim;
    if (rows <= unknowns)
        return out;
    out.reduced_chi2 = chi2 / static_cast<T>(rows - unknowns);
    std::nth_element(rho.begin(), rho.begin() + static_cast<std::ptrdiff_t>(rho.size() / 2), rho.end());
    T moved = T{0};
    for (const auto& q : poses) {
        const T d = ld::norm(q.p - poses.front().p);
        if (d > moved)
            moved = d;
    }
    out.parallax_sigmas = moved * rho[rho.size() / 2] / opt.track_sigma;

    // The covariance at the window's start, then at its end. It is what the
    // measurements say: the guess at the landmarks' depth is as good as left out
    // (a trace of it keeps a landmark without parallax regular). With it in, a
    // window at constant velocity, whose scale nothing measures, would look known.
    prob.opt.inverse_depth_sigma = opt.inverse_depth_sigma * T{100};
    msckf::DynMat<T> A, b, L;
    std::vector<std::array<T, 9>> Hi;
    const auto normal = prob.normal(s, poses);
    if (!prob.reduce(normal, T{0}, A, b, Hi) || !msckf::cholesky(A, L))
        return out;
    const auto S0 = msckf::cholesky_solve(L, msckf::DynMat<T>::identity(kDim));

    // The IMU steps again, linearized, and where the last frame is.
    struct Step {
        Mat3<T> E, Ra;  ///< ∂δθ⁺/∂δθ, and ΔR·[a]×
        T dt;
    };
    std::vector<std::vector<Step>> steps(frames.size());
    ImuPreintegrator<T> q(s.bg, s.ba);
    for (std::size_t f = 1; f < frames.size(); ++f)
        for (const auto& u : frames[f].imu) {
            if (!(u.dt > T{0}))
                continue;  // as the integrator
            steps[f].push_back({ld::transpose(SO3::exp((u.gyro - s.bg) * u.dt).matrix()),
                                q.delta_rotation().matrix() * ld::hat(u.accel - s.ba),
                                u.dt});
            q.integrate(u.gyro, u.accel, u.dt);
        }
    const Mat3<T> R0 = s.R0.matrix();
    // The output rows: the state at the last frame, then the displacement.
    constexpr std::size_t kOut = kDim + 3;
    msckf::DynMat<T> J(kOut, kDim);
    {
        const Mat3<T> tt = ld::transpose(q.delta_rotation().matrix());
        const Mat3<T> vt = R0 * ld::hat(q.delta_velocity());
        const Mat3<T> vg = R0 * q.d_velocity_d_gyro_bias(), va = R0 * q.d_velocity_d_accel_bias();
        const Mat3<T>& tg = q.d_rotation_d_gyro_bias();
        for (std::size_t i = 0; i < 3; ++i) {
            J(3 + i, 3 + i) = J(6 + i, 6 + i) = J(9 + i, 9 + i) = T{1};
            for (std::size_t j = 0; j < 3; ++j) {
                J(i, j) = tt(i, j);
                J(i, 6 + j) = tg(i, j);
                J(3 + i, j) = -vt(i, j);
                J(3 + i, 6 + j) = vg(i, j);
                J(3 + i, 9 + j) = va(i, j);
            }
            // The first frame is the origin, so ∂p_end/∂x is the displacement's.
            for (std::size_t k = 0; k < kDim; ++k)
                J(kDim + i, k) = poses.back().J[(3 + i) * kDim + k];
        }
    }
    const auto JS = msckf::mul(J, S0);
    auto cov = msckf::mul(JS, msckf::transpose(J));
    // The IMU's noise. One sample's reaches the output along two ways that belong
    // together: the trajectory it bends up to the last frame, and the start and the
    // biases that the fit turns to follow the images along that trajectory. So carry
    // ∂output/∂(δθ, δv, δp) backwards, δv and δp in the first frame's axes, and add
    // each sample's share where it enters.
    {
        const auto B = prob.trajectory_coupling(s, poses, normal, Hi);
        msckf::DynMat<T> S(kOut, 9);
        for (std::size_t i = 0; i < 3; ++i) {
            S(i, i) = T{1};
            for (std::size_t j = 0; j < 3; ++j)
                S(3 + i, 3 + j) = S(kDim + i, 6 + j) = R0(i, j);
        }
        for (std::size_t f = frames.size(); f-- > 1;) {
            for (std::size_t i = 0; i < kOut; ++i)
                for (std::size_t k = 0; k < kDim; ++k)
                    for (std::size_t j = 0; j < 3; ++j) {
                        S(i, j) -= JS(i, k) * B[f][k * 6 + j];
                        for (std::size_t l = 0; l < 3; ++l)
                            S(i, 6 + j) -= JS(i, k) * B[f][k * 6 + 3 + l] * R0(l, j);
                    }
            for (std::size_t m = steps[f].size(); m-- > 0;) {
                const Step& u = steps[f][m];
                const T half = u.dt / T{2};
                const T qg = opt.gyro_noise_density * opt.gyro_noise_density * u.dt;
                const T qa = opt.accel_noise_density * opt.accel_noise_density * u.dt;
                msckf::DynMat<T> F(kOut, 3);  // what a change of velocity in this step does
                for (std::size_t i = 0; i < kOut; ++i)
                    for (std::size_t j = 0; j < 3; ++j)
                        F(i, j) = S(i, 3 + j) + half * S(i, 6 + j);
                for (std::size_t i = 0; i < kOut; ++i)
                    for (std::size_t k = 0; k < kOut; ++k)
                        for (std::size_t j = 0; j < 3; ++j)
                            cov(i, k) += qg * S(i, j) * S(k, j) + qa * F(i, j) * F(k, j);
                for (std::size_t i = 0; i < kOut; ++i) {
                    Vec3<T> th{};
                    for (std::size_t j = 0; j < 3; ++j)
                        for (std::size_t l = 0; l < 3; ++l)
                            th[j] += S(i, l) * u.E(l, j) - F(i, l) * u.Ra(l, j) * u.dt;
                    for (std::size_t j = 0; j < 3; ++j) {
                        S(i, j) = th[j];
                        S(i, 3 + j) += S(i, 6 + j) * u.dt;
                    }
                }
            }
        }
    }
    for (std::size_t i = 0; i < kDim; ++i)
        for (std::size_t j = 0; j < kDim; ++j)
            out.covariance(i, j) = (cov(i, j) + cov(j, i)) / T{2};

    out.R_world_imu = poses.back().R;
    out.velocity = poses.back().v;
    out.gyro_bias = s.bg;
    out.accel_bias = s.ba;
    out.displacement = poses.back().p - poses.front().p;
    {
        const T d2 = ld::dot(out.displacement, out.displacement);
        T var = T{0};
        for (std::size_t i = 0; i < 3; ++i)
            for (std::size_t j = 0; j < 3; ++j)
                var += out.displacement[i] * cov(kDim + i, kDim + j) * out.displacement[j];
        if (d2 > T{0} && var > T{0})
            out.scale_sigma = ld::sqrt_(var) / d2;
    }
    // The velocity's σ along its worst axis, in the body frame: seen from there
    // it does not depend on yaw, whose σ is the gauge's.
    const Vec3<T> vb = out.R_world_imu.inverse() * out.velocity;
    const Mat3<T> hv = ld::hat(vb), Rt = ld::transpose(out.R_world_imu.matrix());
    msckf::DynMat<T> B(3, kDim);
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j) {
            B(i, j) = hv(i, j);
            B(i, 3 + j) = Rt(i, j);
        }
    const auto Cv = msckf::mul(msckf::mul(B, out.covariance), msckf::transpose(B));
    ld::Mat<T, 3, 3> C3, V3;
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j)
            C3(i, j) = Cv(i, j);
    ld::Vec<T, 3> ev;
    jacobi_eigh<T, 3>(C3, V3, ev);
    T worst = ev[0];
    for (std::size_t i = 1; i < 3; ++i)
        if (ev[i] > worst)
            worst = ev[i];
    out.velocity_sigma = worst > T{0} ? ld::sqrt_(worst) : T{0};

    if (!(out.reduced_chi2 <= opt.max_reduced_chi2))
        out.status = JointInitStatus::PoorFit;
    else if (!(out.parallax_sigmas >= opt.min_parallax_sigmas))
        out.status = JointInitStatus::NoParallax;
    else if (!(worst > T{0}) || !(out.velocity_sigma <= opt.max_velocity_sigma))
        out.status = JointInitStatus::VelocityUncertain;
    else if (!(out.scale_sigma > T{0}) || !(out.scale_sigma <= opt.max_scale_sigma))
        out.status = JointInitStatus::ScaleUncertain;
    else {
        out.status = JointInitStatus::Ok;
        out.success = true;
    }
    return out;
}

}  // namespace branes::sdk::sfm

#endif  // BRANES_SDK_SFM_JOINT_INIT_HPP
