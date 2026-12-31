// SPDX-License-Identifier: MIT
//
// branes/sdk/msckf/camera_updater.hpp — the MSCKF camera measurement
// update. A feature tracked across a window of cloned poses is
// triangulated, its stacked reprojection residual and Jacobians are
// formed, the feature is marginalized by left-null-space projection, the
// innovation is Mahalanobis-gated, and the surviving constraint is fed to
// the EKF update. Clean-room from the MSCKF measurement model (Mourikis &
// Roumeliotis, 2007).
//
// Works in *normalized* image coordinates (x/z, y/z): camera intrinsics
// and distortion are removed by the front end, so the updater is
// intrinsics-agnostic. Mono and stereo are handled uniformly — an
// observation names the clone it was taken in and the camera (extrinsic)
// it came through, so a stereo feature simply contributes observations
// through two extrinsics that share the same clone poses.
//
// Extension hook: any sensor updater (GPS, wheel, lidar, …) follows the
// same recipe — build (H, r, R), optionally gate, then call
// StateHelper::ekf_update. This class is the camera instance of it.
//
// Header-only, C++20, type-generic.

#ifndef BRANES_SDK_MSCKF_CAMERA_UPDATER_HPP
#define BRANES_SDK_MSCKF_CAMERA_UPDATER_HPP

#include <branes/math/cameras/detail.hpp>
#include <branes/math/stats.hpp>
#include <branes/sdk/features/msckf_nullspace.hpp>
#include <branes/sdk/msckf/state_helper.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace branes::sdk::msckf {

/// Camera→IMU extrinsics: the camera pose in the IMU frame. `R_imu_cam`
/// rotates camera axes into the IMU frame; `p_imu_cam` is the camera
/// origin in the IMU frame. Identity = camera coincident with the IMU.
template <math::Scalar T>
struct CameraExtrinsics {
    using SO3 = math::lie::SO3<T>;
    using Vec3 = math::lie::detail::Vec<T, 3>;
    SO3 R_imu_cam{};
    Vec3 p_imu_cam{};
};

/// One normalized observation of a feature: which clone it was seen in,
/// which camera (index into the updater's extrinsics), and the normalized
/// image coordinates (x/z, y/z).
template <math::Scalar T>
struct CameraObservation {
    std::size_t clone_index = 0;
    std::size_t camera_index = 0;
    math::lie::detail::Vec<T, 2> xy{};
};

/// A feature track: the same landmark observed in several clones (and/or
/// cameras). MSCKF needs ≥ 2 observations so that 2·m > 3 and the feature
/// can be marginalized.
template <math::Scalar T>
struct FeatureTrack {
    std::vector<CameraObservation<T>> observations;
};

/// Per-update innovation telemetry: the Normalized Innovation Squared
/// `value = νᵀ S⁻¹ ν` and its degrees of freedom `dof` (the projected residual
/// dimension). `valid` is false when the innovation covariance was
/// ill-conditioned (no usable NIS). Kept here in `msckf` (a plain struct, no
/// `eval` dependency) so the backend can bridge it into a consistency
/// accumulator without a layering cycle. See issue #264.
template <math::Scalar T>
struct NisSample {
    T value = T{0};
    std::size_t dof = 0;
    bool valid = false;
    /// Signed innovation statistic Σ_k (r_k / σ) over the projected residual.
    /// Under a consistent, zero-mean filter this is ~N(0, dof); its run mean
    /// tests for a *systematic* (biased) innovation, which NIS (a magnitude)
    /// cannot see.
    T innov_sum = T{0};
};

/// The S6d Mahalanobis gate's acceptance line for a k-row projected residual.
enum class GateRule {
    /// γ ≤ χ²₁₋α(k): the χ² quantile at significance `gate_alpha`. A consistent
    /// inlier passes with probability 1 − α at every k (#481).
    chi2_quantile,
    /// γ ≤ `chi2_per_dof` · k: the original fixed per-dof line. Far above the
    /// quantile at low k (5 vs 3.84 at k = 1, 15 vs 7.81 at k = 3), so it admits
    /// most 2σ-biased short tracks; and far above it at high k (105 vs 32.7 at
    /// k = 21). Kept for comparison runs.
    per_dof,
};

/// A camera's pixel noise carried to normalized image coordinates. The noise is
/// isotropic in pixels; undoing the lens distortion stretches it, by up to 1.9x
/// in σ near the edge of EuRoC's barrel-distorted cam0. W = ∂(pixel)/∂(x/z, y/z)
/// ÷ fx at the observed point undoes that: W·(residual) has the isotropic σ
/// `normalized_sigma` (= σ_px / fx) again, so one R fits every row.
template <math::Scalar T>
struct PixelNoise {
    math::cameras::detail::RadTan<T> distortion{};
    T aspect{1};  ///< fy / fx

    /// W at the normalized point `xy`, row-major 2×2.
    [[nodiscard]] math::cameras::Mat22<T> whitener(const math::lie::detail::Vec<T, 2>& xy) const {
        auto w = distortion.jacobian({xy[0], xy[1]});
        w[2] *= aspect;
        w[3] *= aspect;
        return w;
    }
};

template <math::Scalar T>
struct CameraUpdaterOptions {
    T normalized_sigma = T{1} / T{100};  ///< measurement σ in normalized image coords
    /// S6d gate: reject the track if its Mahalanobis distance γ = rᵀS⁻¹r is
    /// above the line `gate_rule` picks for its k projected rows.
    GateRule gate_rule = GateRule::chi2_quantile;
    /// Significance of the χ²-quantile gate: the fraction of consistent inliers
    /// it rejects. Used by `GateRule::chi2_quantile` only.
    double gate_alpha = 0.05;
    /// Per-dof gate line, used by `GateRule::per_dof` only.
    T chi2_per_dof = T{5};
    bool enable_gating = true;
    std::size_t max_triangulation_iters = 5;  ///< Gauss-Newton refinement steps
    /// S5 parallax gate: reject a triangulation whose maximum inter-view parallax
    /// angle is below this (degenerate depth — see eval/triangulation_probe.hpp).
    /// Default 0 (off), on purpose: see VioConfig::min_parallax_deg.
    T min_parallax_deg = T{0};
    /// S10 calibration-uncertainty term (radians). The filter otherwise treats
    /// the camera↔IMU calibration (extrinsics `T_CI`, time offset, intrinsics) as
    /// PERFECTLY known, so its true uncertainty appears nowhere in the noise
    /// budget and the update is over-confident (the #212 symptom; the empirical
    /// "R×4 restores NEES" — see eval/calibration_probe.hpp). This carries the
    /// dominant, depth-independent piece of that uncertainty — a camera↔IMU
    /// **extrinsic-rotation** σ — directly in `R`: a bearing uncertainty δθ maps to
    /// a normalized-image σ of ≈δθ, so the effective per-measurement variance
    /// becomes `normalized_sigma² + calib_rot_sigma²`. The term is isotropic, so
    /// the left-null-space projection still yields `σ²·I` on the surviving rows
    /// (the S6 algebra is unchanged). **Default 0 (disabled).** At 1° (0.0175 rad)
    /// with the default `normalized_sigma` this reproduces the empirical R×4
    /// (variance ×(1 + (0.0175/0.01)²) ≈ ×4). The depth-dependent translation and
    /// motion-dependent time-offset pieces are deferred — they are per-feature and
    /// would break the isotropy this relies on.
    T calib_rot_sigma = T{0};
    /// Per camera (indexed by camera id): the lens the pixel noise went through.
    /// A camera without an entry has isotropic noise in normalized coordinates.
    std::vector<PixelNoise<T>> pixel_noise{};
};

/// S6a output: one feature track's stacked measurement system — the feature
/// Jacobian H_f (2m×3), the state Jacobian H_x (2m×n) and the residual r (2m),
/// all row-major, in normalized image coordinates.
template <math::Scalar T>
struct MeasurementSystem {
    std::vector<T> Hf;
    std::vector<T> Hx;
    std::vector<T> r;
    std::size_t rows = 0;  ///< 2m
    std::size_t cols = 0;  ///< n = state dimension
};

/// S6b / S6c output: the feature-free system the gate and the EKF update consume,
/// H (k×n) and r (k), with k = 2m − 3 after the null-space projection.
template <math::Scalar T>
struct ProjectedMeasurement {
    DynMat<T> H;
    std::vector<T> r;
};

/// S6d output: the χ² gate decision and the innovation NIS it was taken on.
/// `nis` is filled only when it was requested (or gating needed it).
template <math::Scalar T>
struct GateDecision {
    bool accepted = false;
    NisSample<T> nis{};
};

template <math::Scalar T>
class CameraUpdater {
public:
    using SO3 = math::lie::SO3<T>;
    using Vec2 = math::lie::detail::Vec<T, 2>;
    using Vec3 = math::lie::detail::Vec<T, 3>;
    using Mat3 = math::lie::detail::Mat<T, 3, 3>;
    using Options = CameraUpdaterOptions<T>;
    using Extrinsics = CameraExtrinsics<T>;

    CameraUpdater(std::vector<Extrinsics> cameras, const Options& opts = {})
        : cameras_(std::move(cameras)), opts_(opts) {
        // Reject misconfiguration at the SDK boundary: a non-positive σ
        // would feed zero/negative noise into ekf_update (which requires
        // strictly positive noise), and a non-positive gate would reject
        // or admit everything.
        if (!(opts_.normalized_sigma > T{0}))
            throw std::invalid_argument("CameraUpdater: normalized_sigma must be positive");
        if (opts_.enable_gating && opts_.gate_rule == GateRule::per_dof && !(opts_.chi2_per_dof > T{0}))
            throw std::invalid_argument("CameraUpdater: chi2_per_dof must be positive when gating");
        // Checked on 1 - alpha, the probability the quantile takes: an alpha below 2^-53
        // rounds it to exactly 1, which would throw mid-run instead of here.
        if (opts_.enable_gating && opts_.gate_rule == GateRule::chi2_quantile &&
            !(opts_.gate_alpha > 0.0 && 1.0 - opts_.gate_alpha < 1.0 && 1.0 - opts_.gate_alpha > 0.0))
            throw std::invalid_argument("CameraUpdater: gate_alpha must be in (0,1) when gating");
        if (opts_.calib_rot_sigma < T{0})
            throw std::invalid_argument("CameraUpdater: calib_rot_sigma must be non-negative");
    }

    /// Triangulate (S5), stack the Jacobians (S6a), marginalize the feature (S6b),
    /// gate (S6d), and — if accepted — apply the EKF update (S6e) for one feature
    /// track. Returns true iff the state was updated. Tracks that are too short,
    /// triangulate behind a camera, or fail the Mahalanobis gate are skipped (the
    /// filter is unchanged). The same sequence, step by step, is
    /// msckf/stages/s6_msckf_update.hpp.
    template <class Cov>
    bool update(State<T, Cov>& s, const FeatureTrack<T>& track, NisSample<T>* nis_out = nullptr) const {
        if (!validate_track(s, track))
            return false;
        Vec3 p_f;
        if (!triangulate(s, track.observations, p_f))
            return false;
        MeasurementSystem<T> sys;
        if (!measurement_system(s, track.observations, p_f, sys))
            return false;
        ProjectedMeasurement<T> pm;
        if (!nullspace_project(sys, pm))
            return false;
        const GateDecision<T> gd = gate(s, pm, nis_out != nullptr);
        if (nis_out != nullptr)
            *nis_out = gd.nis;
        if (!gd.accepted)
            return false;  // ill-conditioned innovation or gated out
        (void)apply_update(s, pm);
        return true;
    }

    // ── The update's steps, each callable in isolation (#452) ──────────

    /// S5 precondition: ≥ 2 observations (2m > 3, so the feature can be
    /// marginalized), every clone and camera index in range.
    template <class Cov>
    [[nodiscard]] bool validate_track(const State<T, Cov>& s, const FeatureTrack<T>& track) const {
        const auto& obs = track.observations;
        if (obs.size() < 2)
            return false;
        for (const auto& o : obs)
            if (o.clone_index >= s.clones.size() || o.camera_index >= cameras_.size())
                return false;
        return true;
    }

    /// S6a: the stacked feature Jacobian H_f (2m×3), state Jacobian H_x (2m×N),
    /// and residual r (2m) at the triangulated `p_f`. H_x is zero except in each
    /// observation's clone columns (and, with online calibration, its camera's
    /// calibration columns). False if the feature is behind any observing camera.
    template <class Cov>
    [[nodiscard]] bool measurement_system(const State<T, Cov>& s,
                                          const std::vector<CameraObservation<T>>& obs,
                                          const Vec3& p_f,
                                          MeasurementSystem<T>& out) const {
        const std::size_t m = obs.size();
        const std::size_t n = s.dim();
        const std::size_t rows2 = 2 * m;
        out.rows = rows2;
        out.cols = n;
        out.Hf.assign(rows2 * 3, T{0});
        out.Hx.assign(rows2 * n, T{0});
        out.r.assign(rows2, T{0});
        std::vector<T>& Hf = out.Hf;
        std::vector<T>& Hx = out.Hx;
        std::vector<T>& r = out.r;

        for (std::size_t i = 0; i < m; ++i) {
            Jacobians J;
            if (!project(s, obs[i], p_f, J) || !linearize_at_first(s, obs[i], p_f, J))
                return false;  // feature behind a camera ⇒ drop the track
            Vec2 res{{obs[i].xy[0] - J.h[0], obs[i].xy[1] - J.h[1]}};
            whiten(obs[i], J, res);
            const std::size_t row = 2 * i;
            const std::size_t off = s.clone_offset(obs[i].clone_index);
            for (std::size_t a = 0; a < 2; ++a) {
                r[row + a] = res[a];
                for (std::size_t b = 0; b < 3; ++b) {
                    Hf[(row + a) * 3 + b] = J.Hf(a, b);
                    Hx[(row + a) * n + off + b] = J.Htheta(a, b);   // δθ block
                    Hx[(row + a) * n + off + 3 + b] = -J.Hf(a, b);  // δp block = −Hf
                }
            }
            // Online calibration (S10): every observation through this camera
            // contributes to its shared extrinsic block — that coupling across
            // the window is what makes T_CI observable. Off ⇒ no calib columns.
            // Guard per-observation on the camera index: a partially-calibrated
            // multi-camera setup estimates only the leading cameras (matching the
            // `extrinsic_of` fallback), so cameras without a block contribute none.
            if (obs[i].camera_index < s.calib.size()) {
                const std::size_t coff = s.calib_offset(obs[i].camera_index);
                for (std::size_t a = 0; a < 2; ++a)
                    for (std::size_t b = 0; b < 3; ++b) {
                        Hx[(row + a) * n + coff + b] = J.Hext_theta(a, b);  // δθ_ic
                        Hx[(row + a) * n + coff + 3 + b] = J.Hext_p(a, b);  // δp_ic
                    }
            }
        }
        return true;
    }

    /// Scale one observation's residual and Jacobian rows so that its noise is
    /// isotropic with σ `normalized_sigma` (`PixelNoise`). `J.h` stays in
    /// normalized coordinates. A no-op for a camera without a noise model.
    /// The S10 calibration term is isotropic before the scaling, not after it,
    /// so with one the rows are scaled by the sum of both covariances: what
    /// comes out has the variance `measurement_variance()` on both axes.
    template <class Jac>
    void whiten(const CameraObservation<T>& o, Jac& J, Vec2& res) const {
        if (o.camera_index >= opts_.pixel_noise.size())
            return;
        auto w = opts_.pixel_noise[o.camera_index].whitener(o.xy);
        if (opts_.calib_rot_sigma > T{0}) {
            using std::sqrt;
            // W·C·Wᵀ = σ²·I + c²·W·Wᵀ = L·Lᵀ; then √(σ² + c²)·L⁻¹·W whitens C.
            const T s2 = opts_.normalized_sigma * opts_.normalized_sigma;
            const T c2 = opts_.calib_rot_sigma * opts_.calib_rot_sigma;
            const T l00 = sqrt(s2 + c2 * (w[0] * w[0] + w[1] * w[1]));
            const T l10 = c2 * (w[0] * w[2] + w[1] * w[3]) / l00;
            const T l11 = sqrt(s2 + c2 * (w[2] * w[2] + w[3] * w[3]) - l10 * l10);
            const T k = sqrt(s2 + c2);
            const T a0 = w[0] / l00, a1 = w[1] / l00;
            w[2] = k * (w[2] - l10 * a0) / l11;
            w[3] = k * (w[3] - l10 * a1) / l11;
            w[0] = k * a0;
            w[1] = k * a1;
        }
        const auto rows = [&w](auto& m) {
            for (std::size_t b = 0; b < 3; ++b) {
                const T x = m(0, b), y = m(1, b);
                m(0, b) = w[0] * x + w[1] * y;
                m(1, b) = w[2] * x + w[3] * y;
            }
        };
        rows(J.Hf);
        rows(J.Htheta);
        rows(J.Hext_theta);
        rows(J.Hext_p);
        res = Vec2{{w[0] * res[0] + w[1] * res[1], w[2] * res[0] + w[3] * res[1]}};
    }

    /// S6b: marginalize the feature by left-null-space projection. The
    /// reflectors are orthonormal, so the projected measurement noise stays σ²·I
    /// on the surviving rows. False if nothing survives (2m ≤ 3).
    [[nodiscard]] static bool nullspace_project(const MeasurementSystem<T>& sys, ProjectedMeasurement<T>& out) {
        const std::size_t n = sys.cols;
        const auto proj = features::msckf_left_nullspace_project<T>(sys.Hf, sys.Hx, sys.r, sys.rows, n);
        if (proj.rows == 0)
            return false;
        out.H = DynMat<T>(proj.rows, n);
        for (std::size_t i = 0; i < proj.rows; ++i)
            for (std::size_t j = 0; j < n; ++j)
                out.H(i, j) = proj.H_x[i * n + j];
        out.r = proj.r;
        return true;
    }

    /// Effective per-measurement variance: the assumed image noise plus the S10
    /// calibration-uncertainty term (isotropic, so the projected noise stays σ²·I
    /// on the surviving rows — the S6 invariant holds).
    [[nodiscard]] T measurement_variance() const {
        return opts_.normalized_sigma * opts_.normalized_sigma + opts_.calib_rot_sigma * opts_.calib_rot_sigma;
    }

    /// S6d: innovation NIS (γ = rᵀ S⁻¹ r, dof = rows) and the Mahalanobis gate.
    /// γ is computed once — only when `want_nis` or gating needs it — and serves
    /// both the consistency telemetry and the gate.
    template <class Cov>
    [[nodiscard]] GateDecision<T> gate(const State<T, Cov>& s, const ProjectedMeasurement<T>& pm, bool want_nis) const {
        GateDecision<T> out;
        const std::size_t k = pm.H.rows;
        const T r2 = measurement_variance();
        using std::sqrt;  // ADL: a non-IEEE T (posit) supplies its own
        const T meas_sigma = sqrt(r2);
        T gamma = T{0};
        bool nis_valid = false;
        if (want_nis || opts_.enable_gating) {
            nis_valid = s.cov.mahalanobis(pm.H, std::span<const T>{pm.r}, r2, gamma);
            if (want_nis) {
                T isum{0};
                for (std::size_t i = 0; i < k; ++i)
                    isum += pm.r[i];
                out.nis = NisSample<T>{gamma, k, nis_valid, isum / meas_sigma};
            }
        }
        out.accepted = !(opts_.enable_gating && (!nis_valid || gamma > gate_threshold(k)));
        return out;
    }

    /// The S6d gate line for a k-row projected residual: γ is accepted iff
    /// γ ≤ gate_threshold(k). Zero when gating is off or k = 0. A configuration
    /// constant, computed in double (math/stats.hpp) and cast to T.
    [[nodiscard]] T gate_threshold(std::size_t k) const {
        if (!opts_.enable_gating || k == 0)
            return T{0};
        if (opts_.gate_rule == GateRule::per_dof)
            return opts_.chi2_per_dof * static_cast<T>(k);
        return static_cast<T>(math::chi_square_quantile(1.0 - opts_.gate_alpha, k));
    }

    /// S6e: the EKF update with R = measurement_variance()·I; the covariance
    /// policy updates P and the correction δx is box-plussed onto the mean.
    /// Returns δx.
    template <class Cov>
    std::vector<T> apply_update(State<T, Cov>& s, const ProjectedMeasurement<T>& pm) const {
        const std::vector<T> R_diag(pm.H.rows, measurement_variance());
        return StateHelper<T>::ekf_update(s, pm.H, std::span<const T>{pm.r}, std::span<const T>{R_diag});
    }

    [[nodiscard]] const Options& options() const noexcept {
        return opts_;
    }

    /// The per-camera extrinsics the updater was built with (indexed by camera id).
    [[nodiscard]] const std::vector<Extrinsics>& cameras() const noexcept {
        return cameras_;
    }

    /// Update with a batch of tracks, returning how many were applied.
    template <class Cov>
    std::size_t update_all(State<T, Cov>& s, std::span<const FeatureTrack<T>> tracks) const {
        std::size_t applied = 0;
        for (const auto& t : tracks)
            applied += update(s, t) ? 1 : 0;
        return applied;
    }

private:
    // Per-observation projection h(p_f) and its Jacobians w.r.t. the
    // feature position (Hf), the clone orientation error (Htheta), and — for
    // online calibration (S10) — the camera↔IMU extrinsic error (Hext_theta on
    // δθ_ic, Hext_p on δp_ic). The extrinsic blocks are always computed but only
    // wired into H_x when calibration is being estimated.
    struct Jacobians {
        Vec2 h{};
        math::lie::detail::Mat<T, 2, 3> Hf{};
        math::lie::detail::Mat<T, 2, 3> Htheta{};
        math::lie::detail::Mat<T, 2, 3> Hext_theta{};
        math::lie::detail::Mat<T, 2, 3> Hext_p{};
    };

    // The extrinsics to use for camera `cam`: the in-state estimate when online
    // calibration is enabled (a calibration block exists for it), else the fixed
    // construction-time value. Returned by value (CalibState and CameraExtrinsics
    // share the same R_imu_cam / p_imu_cam fields).
    template <class Cov>
    Extrinsics extrinsic_of(const State<T, Cov>& s, std::size_t cam) const {
        if (cam < s.calib.size())
            return Extrinsics{s.calib[cam].R_imu_cam, s.calib[cam].p_imu_cam};
        return cameras_[cam];
    }

    template <class Cov>
    bool project(const State<T, Cov>& s, const CameraObservation<T>& o, const Vec3& p_f, Jacobians& J) const {
        const auto& cl = s.clones[o.clone_index];
        return project_from(s, o.camera_index, cl.R, cl.p, p_f, J);
    }

    // With FEJ, replace the Jacobians in `J` (not h) by those at the clone's
    // first estimate and the feature position `p_lin`; a no-op otherwise.
    template <class Cov>
    bool
    linearize_at_first(const State<T, Cov>& s, const CameraObservation<T>& o, const Vec3& p_lin, Jacobians& J) const {
        const auto& cl = s.clones[o.clone_index];
        if (!cl.has_first)
            return true;
        Jacobians F;
        if (!project_from(s, o.camera_index, cl.R_first, cl.p_first, p_lin, F))
            return false;
        F.h = J.h;
        J = F;
        return true;
    }

    template <class Cov>
    bool project_from(const State<T, Cov>& s,
                      std::size_t cam,
                      const SO3& R_wi,
                      const Vec3& p_wi,
                      const Vec3& p_f,
                      Jacobians& J) const {
        const Extrinsics ex = extrinsic_of(s, cam);
        const Mat3 Rit = R_wi.inverse().matrix();
        const Mat3 Rct = ex.R_imu_cam.inverse().matrix();
        const Vec3 y = Rit * (p_f - p_wi);          // feature in the IMU frame (for the orientation Jacobian)
        const Vec3 p_c = Rct * (y - ex.p_imu_cam);  // feature in the camera frame
        if (!(p_c[2] > T{0}))
            return false;  // must be in front of the camera
        const T z = p_c[2];
        const T inv = T{1} / z;
        J.h = Vec2{{p_c[0] * inv, p_c[1] * inv}};

        // ∂h/∂p_c = (1/z)[[1,0,−x/z],[0,1,−y/z]].
        math::lie::detail::Mat<T, 2, 3> dh{};
        dh(0, 0) = inv;
        dh(0, 2) = -p_c[0] * inv * inv;
        dh(1, 1) = inv;
        dh(1, 2) = -p_c[1] * inv * inv;

        const Mat3 M = Rct * Rit;  // ∂p_c/∂p_f
        // ∂p_c/∂δθ = R_camᵀ · [y]×  (right perturbation R ← R·Exp(δθ)).
        const Mat3 dpc_dtheta = Rct * math::lie::detail::hat(y);
        J.Hf = dh * M;
        J.Htheta = dh * dpc_dtheta;

        // Online-calibration (S10) Jacobians. With p_c = R_icᵀ·(y − p_ic) and the
        // right perturbation R_ic ← R_ic·Exp(δθ_ic): R_icᵀ ← Exp(−δθ_ic)·R_icᵀ, so
        //   ∂p_c/∂δθ_ic = [p_c]×   and   ∂p_c/∂δp_ic = −R_icᵀ = −R_ct.
        const Mat3 dpc_dext_theta = math::lie::detail::hat(p_c);
        const math::lie::detail::Mat<T, 2, 3> dh_Rct = dh * Rct;
        J.Hext_theta = dh * dpc_dext_theta;
        for (std::size_t a = 0; a < 2; ++a)
            for (std::size_t b = 0; b < 3; ++b)
                J.Hext_p(a, b) = -dh_Rct(a, b);  // ∂h/∂δp_ic = −dh·R_ct
        return true;
    }

public:
    // Test/probe seam: the per-observation projection `h(p_f)` and its analytic
    // Jacobians w.r.t. the feature, the clone orientation, and (S10) the
    // extrinsic rotation/translation — exactly what `update()` stacks into H.
    // Exposed so the S10 probe / tests can finite-difference the calibration
    // Jacobians (the S5 triangulator is exposed the same way). `valid` is false
    // if the feature is behind the camera.
    struct ObsJacobians {
        Vec2 h{};
        math::lie::detail::Mat<T, 2, 3> Hf{};
        math::lie::detail::Mat<T, 2, 3> Htheta{};
        math::lie::detail::Mat<T, 2, 3> Hext_theta{};
        math::lie::detail::Mat<T, 2, 3> Hext_p{};
        bool valid = false;
    };
    template <class Cov>
    ObsJacobians projection_jacobians(const State<T, Cov>& s, const CameraObservation<T>& o, const Vec3& p_f) const {
        Jacobians J;
        ObsJacobians out;
        out.valid = project(s, o, p_f, J);
        out.h = J.h;
        out.Hf = J.Hf;
        out.Htheta = J.Htheta;
        out.Hext_theta = J.Hext_theta;
        out.Hext_p = J.Hext_p;
        return out;
    }

    /// The Jacobians the update uses for an in-state landmark: h(p) at the
    /// current mean, and its derivatives at the first estimates (`p_lin` and the
    /// clone's) when the clone carries one.
    template <class Cov>
    ObsJacobians
    landmark_jacobians(const State<T, Cov>& s, const CameraObservation<T>& o, const Vec3& p, const Vec3& p_lin) const {
        Jacobians J;
        ObsJacobians out;
        out.valid = project(s, o, p, J) && linearize_at_first(s, o, p_lin, J);
        out.h = J.h;
        out.Hf = J.Hf;
        out.Htheta = J.Htheta;
        out.Hext_theta = J.Hext_theta;
        out.Hext_p = J.Hext_p;
        return out;
    }

    // Probe seam: the observing camera's pose in the world for observation `o`
    // (world ← camera rotation and the optical center), with the same
    // extrinsics the projection uses. Lets alternative S5 triangulators share
    // the updater's camera model instead of re-deriving it.
    struct CameraPose {
        Mat3 R_wc{};
        Vec3 center{};
    };
    template <class Cov>
    CameraPose camera_pose(const State<T, Cov>& s, const CameraObservation<T>& o) const {
        const auto& cl = s.clones[o.clone_index];
        const Extrinsics ex = extrinsic_of(s, o.camera_index);
        return CameraPose{(cl.R * ex.R_imu_cam).matrix(), cl.p + cl.R.matrix() * ex.p_imu_cam};
    }

    // Linear (ray-perpendicular) triangulation, then a few Gauss-Newton
    // reprojection refinements. Solves Σ(I − d̂d̂ᵀ)·p_f = Σ(I − d̂d̂ᵀ)·C.
    // Public so the S5 stage probe (eval/triangulation_probe.hpp) can drive the
    // shipped triangulator directly; used internally by update().
    template <class Cov>
    bool triangulate(const State<T, Cov>& s, const std::vector<CameraObservation<T>>& obs, Vec3& p_f) const {
        DynMat<T> A(3, 3);
        DynMat<T> b(3, 1);
        std::vector<Vec3> bearings;  // world-frame unit rays, for the parallax gate
        bearings.reserve(obs.size());
        for (const auto& o : obs) {
            const auto& cl = s.clones[o.clone_index];
            const Extrinsics ex = extrinsic_of(s, o.camera_index);
            const Mat3 Rwc = (cl.R * ex.R_imu_cam).matrix();  // world ← camera
            const Vec3 center = cl.p + cl.R.matrix() * ex.p_imu_cam;
            Vec3 d = Rwc * Vec3{{o.xy[0], o.xy[1], T{1}}};
            const T dn = math::lie::detail::norm(d);
            if (!(dn > T{0}))
                return false;
            d = d * (T{1} / dn);
            bearings.push_back(d);
            // I − d̂ d̂ᵀ
            for (std::size_t a = 0; a < 3; ++a) {
                for (std::size_t bb = 0; bb < 3; ++bb) {
                    const T proj = (a == bb ? T{1} : T{0}) - d[a] * d[bb];
                    A(a, bb) += proj;
                    b(a, 0) += proj * center[bb];
                }
            }
        }
        // S5 parallax gate: a low max inter-view parallax means depth is
        // near-unobservable, so the triangulation would inject optimistic
        // information into the update. Reject it rather than admit it at full weight.
        if (opts_.min_parallax_deg > T{0} && !has_sufficient_parallax(bearings, opts_.min_parallax_deg))
            return false;
        DynMat<T> L;
        if (!cholesky(A, L))
            return false;  // degenerate geometry (parallel rays)
        const DynMat<T> x = cholesky_solve(L, b);
        p_f = Vec3{{x(0, 0), x(1, 0), x(2, 0)}};

        // Gauss-Newton refinement on the reprojection error.
        for (std::size_t it = 0; it < opts_.max_triangulation_iters; ++it) {
            Mat3 H{};
            Vec3 g{};
            for (const auto& o : obs) {
                Jacobians J;
                if (!project(s, o, p_f, J))
                    return false;
                Vec2 res{{o.xy[0] - J.h[0], o.xy[1] - J.h[1]}};
                whiten(o, J, res);
                // Normal equations on Hf (2×3): H += HfᵀHf, g += Hfᵀ res.
                for (std::size_t a = 0; a < 3; ++a) {
                    for (std::size_t bb = 0; bb < 3; ++bb)
                        for (std::size_t k = 0; k < 2; ++k)
                            H(a, bb) += J.Hf(k, a) * J.Hf(k, bb);
                    for (std::size_t k = 0; k < 2; ++k)
                        g[a] += J.Hf(k, a) * res[k];
                }
            }
            DynMat<T> Hn(3, 3), gn(3, 1), Ln;
            for (std::size_t a = 0; a < 3; ++a) {
                for (std::size_t bb = 0; bb < 3; ++bb)
                    Hn(a, bb) = H(a, bb);
                // A REGULARIZER, a fixed 1e-9, not scaled with T (#449). It keeps
                // a depth-degenerate H (a feature seen along one ray)
                // factorable, and must stay far below H's informative
                // eigenvalues: a ridge λ shrinks the solution along each
                // eigenvector by λ/(σᵢ + λ). Do not scale it with ε_T: a T-scaled
                // ridge biased the initializer's alignment solve by 17 % in float
                // (imu_init.hpp).
                // Representability: double, float and posit32 hold 1e-9, and
                // posit16 rounds it up to its minpos (3.7e-9). IEEE half and
                // Q16.16 fixed point round it to 0, so in those types there is no
                // ridge: a degenerate H fails the Cholesky below and refinement
                // stops at the current estimate. Supporting such a type needs a
                // rescaled problem or a ridge policy of its own, not
                // at_least_roundoff (a tolerance helper). See docs-site
                // …/debugging/numerical-thresholds.mdx.
                Hn(a, a) += T(1e-9);
                gn(a, 0) = g[a];
            }
            if (!cholesky(Hn, Ln))
                break;
            const DynMat<T> dx = cholesky_solve(Ln, gn);
            p_f = p_f + Vec3{{dx(0, 0), dx(1, 0), dx(2, 0)}};
        }
        return true;
    }

    // Max inter-view parallax angle over the unit bearings, in degrees, vs the
    // gate threshold. < 2 views → no parallax. The widest pair of rays sets it.
    static bool has_sufficient_parallax(const std::vector<Vec3>& d, T min_deg) {
        if (d.size() < 2)
            return false;
        T min_dot = T{1};  // widest angle ⇔ smallest dot product
        for (std::size_t i = 0; i < d.size(); ++i)
            for (std::size_t j = i + 1; j < d.size(); ++j) {
                const T dot = d[i][0] * d[j][0] + d[i][1] * d[j][1] + d[i][2] * d[j][2];
                min_dot = std::min(min_dot, dot);
            }
        using std::acos;  // ADL: a non-IEEE T (posit) supplies its own
        const T pi = acos(T{-1});
        const T max_angle_deg = acos(std::clamp(min_dot, T{-1}, T{1})) * T{180} / pi;
        return max_angle_deg >= min_deg;
    }

private:
    std::vector<Extrinsics> cameras_;
    Options opts_;
};

}  // namespace branes::sdk::msckf

#endif  // BRANES_SDK_MSCKF_CAMERA_UPDATER_HPP
