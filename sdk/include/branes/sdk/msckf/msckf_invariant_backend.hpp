// SPDX-License-Identifier: MIT
//
// branes/sdk/msckf/msckf_invariant_backend.hpp — the Right-Invariant EKF MSCKF
// backend (issue #347, Phase B). Wires the three validated pieces into one filter:
//   • SE₂(3) state + biases               (invariant_propagator.hpp)
//   • invariant IMU propagation Φ          (invariant_propagator.hpp)
//   • invariant camera measurement update  (invariant_update.hpp)
// over a SINGLE joint right-invariant covariance [nav(15) ⊕ 6·#clones].
//
// The point of the whole R-IEKF programme: the measurement Jacobian and the
// propagation Φ both annihilate / preserve the 4-DoF unobservable gauge (global
// translation + gravity-yaw) BY CONSTRUCTION, with no FEJ. So a camera update can
// never inject information along the yaw gauge — the structural cure for the #212
// over-confidence that no first-estimates variant could fix. This class is the
// world-frame mirror of the body-frame State + StateHelper + CameraUpdater stack;
// it is built alongside (not replacing) that stack until the EuRoC verdict clears.
//
// Its operations follow the same stage shape as msckf/stages/ (#452):
// propagate = S2_propagation, augment_clone = S3_augmentation,
// marginalize_clone = S9_marginalization, enable_calibration =
// S10_online_calibration, and update = S5_triangulation → S6a_jacobians →
// S6b_nullspace_projection → S6c_compression → S6d_gating → S6e_ekf_update.
//
// Header-only, C++20, type-generic.

#ifndef BRANES_SDK_MSCKF_MSCKF_INVARIANT_BACKEND_HPP
#define BRANES_SDK_MSCKF_MSCKF_INVARIANT_BACKEND_HPP

#include <branes/math/stats.hpp>
#include <branes/sdk/msckf/camera_updater.hpp>
#include <branes/sdk/msckf/covariance.hpp>
#include <branes/sdk/msckf/invariant_propagator.hpp>
#include <branes/sdk/msckf/invariant_update.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <vector>

namespace branes::sdk::msckf {

/// A feature track for the invariant backend: the per-clone normalized observations.
template <math::Scalar T>
using InvariantTrack = std::vector<InvariantObs<T>>;

/// Right-Invariant MSCKF backend. `Cov` is a covariance representation policy
/// (FullCovariance by default; the sqrt form satisfies the same interface).
template <math::Scalar T, class Cov = FullCovariance<T>>
class MsckfInvariantBackend {
public:
    using Nav = InvariantNavState<T>;
    using Clone = InvariantClone<T>;
    using Calib = InvariantCalib<T>;
    using Vec3 = math::lie::detail::Vec<T, 3>;
    using SE23 = math::lie::SE23<T>;
    using SO3 = math::lie::SO3<T>;

    struct Config {
        ImuNoise<T> noise{};
        Vec3 gravity{{T{0}, T{0}, T{-981} / T{100}}};
        std::size_t max_clones = 11;         ///< sliding-window size
        T initial_sigma = T{1} / T{10};      ///< nav prior σ
        T normalized_sigma = T{1} / T{100};  ///< per-pixel (normalized) measurement σ
        /// χ² innovation gate: reject a track when γ = rᵀS⁻¹r exceeds the line
        /// `gate_rule` names for its k projected rows: `chi2_per_dof · k`
        /// (per_dof, the default here), or the χ²₁₋α(k) quantile at `gate_alpha`
        /// (chi2_quantile, the shipped MSCKF's rule since #481; the EuRoC adapter
        /// selects it, #608).
        T chi2_per_dof = T{5};
        bool enable_gating = true;
        GateRule gate_rule = GateRule::per_dof;
        double gate_alpha = 0.05;  ///< chi2_quantile only: the significance, in (0,1)
        /// S5 Gauss-Newton refinement steps after the linear triangulation
        /// (`refine_invariant_feature`, #548). It converges in fewer on most
        /// tracks; low-parallax ones (a slow start) need up to ~20. 0 keeps
        /// the bare linear solve, which is over-confident on a slow start.
        std::size_t max_triangulation_iters = 20;
        /// S5 parallax gate and S6 lens noise model, as in CameraUpdaterOptions
        /// (0 / empty = off).
        T min_parallax_deg = T{0};
        std::vector<PixelNoise<T>> pixel_noise{};
        SO3 R_imu_cam{};   ///< camera↔IMU extrinsic rotation
        Vec3 p_imu_cam{};  ///< camera origin in the IMU frame
    };

    explicit MsckfInvariantBackend(const Config& cfg = {})
        : cfg_(cfg), prop_(cfg.noise, cfg_.gravity), cov_(cfg.initial_sigma, Nav::kDim) {
        if (cfg_.enable_gating && cfg_.gate_rule == GateRule::chi2_quantile &&
            !(cfg_.gate_alpha > 0.0 && cfg_.gate_alpha < 1.0))
            throw std::invalid_argument("MsckfInvariantBackend: gate_alpha must be in (0,1) when gating");
        if (cfg_.enable_gating && cfg_.gate_rule == GateRule::per_dof && !(cfg_.chi2_per_dof > T{0}))
            throw std::invalid_argument("MsckfInvariantBackend: chi2_per_dof must be positive when gating");
    }

    // ── accessors ────────────────────────────────────────────────────
    [[nodiscard]] const Nav& nav() const noexcept {
        return nav_;
    }
    [[nodiscard]] const std::vector<Clone>& clones() const noexcept {
        return clones_;
    }
    [[nodiscard]] const std::vector<Calib>& calib() const noexcept {
        return calib_;
    }
    [[nodiscard]] std::size_t num_clones() const noexcept {
        return clones_.size();
    }
    [[nodiscard]] std::size_t calib_dim() const noexcept {
        return kCalibBlock * calib_.size();
    }
    [[nodiscard]] std::size_t dim() const noexcept {
        return Nav::kDim + calib_dim() + kCloneDim * clones_.size();
    }
    [[nodiscard]] std::size_t calib_offset(std::size_t j) const noexcept {
        return Nav::kDim + kCalibBlock * j;
    }
    [[nodiscard]] std::size_t clone_offset(std::size_t i) const noexcept {
        return Nav::kDim + calib_dim() + kCloneDim * i;
    }
    [[nodiscard]] DynMat<T> covariance() const {
        return cov_.covariance();
    }
    /// The innovation telemetry of the last `update`: NIS γ = rᵀS⁻¹r, its dof,
    /// and the signed sum Σ r_k / σ for the whiteness test, as the body-frame
    /// CameraUpdater reports them (#264). Invalid when the last update stopped
    /// before S6d (no triangulation, no rows) or S was not positive-definite;
    /// valid whether or not the gate then accepted the track (#608).
    [[nodiscard]] const NisSample<T>& last_nis() const noexcept {
        return last_nis_;
    }
    void set_nav(const SE23& X, const Vec3& bg, const Vec3& ba, double t = 0.0) {
        nav_.X = X;
        nav_.bg = bg;
        nav_.ba = ba;
        nav_.timestamp = t;
    }
    /// Replace the nav covariance with G·Gᵀ (G is kDim × kDim, in this filter's
    /// error state: δθ, ν, ρ, δb_g, δb_a). Seeds the prior from another
    /// filter's, mapped into the right-invariant error (#608). Only before any
    /// clone or calibration block exists.
    void seed_covariance(const DynMat<T>& G) {
        if (!clones_.empty() || !calib_.empty())
            throw std::logic_error("seed_covariance must precede any clone or calibration block");
        if (G.rows != Nav::kDim || G.cols != Nav::kDim)
            throw std::invalid_argument("seed_covariance: G must be kDim x kDim");
        cov_ = Cov(T{1}, Nav::kDim);
        cov_.transform(G);
    }

    /// Set the filter clock. `propagate` advances it by T(dt), which a narrow T
    /// rounds; a driver that holds the double sample times resets it to them.
    void set_timestamp(double t) noexcept {
        nav_.timestamp = t;
    }

    /// S10_online_calibration: turn on online extrinsic calibration — append a
    /// calibration block.
    void enable_calibration(std::vector<Calib> init, T rot_sigma, T trans_sigma) {
        if (!clones_.empty())
            throw std::logic_error("enable_calibration must precede any clone");
        if (!calib_.empty())
            throw std::logic_error("enable_calibration: calibration already enabled");
        const std::size_t add = kCalibBlock * init.size();
        if (add == 0)
            return;
        const std::size_t d0 = cov_.dim();  // 15
        DynMat<T> G(d0 + add, d0);
        for (std::size_t i = 0; i < d0; ++i)
            G(i, i) = T{1};
        cov_.transform(G);
        DynMat<T> Iden(d0 + add, d0 + add);
        for (std::size_t i = 0; i < d0 + add; ++i)
            Iden(i, i) = T{1};
        std::vector<NoiseTerm<T>> q;
        q.reserve(add);
        for (std::size_t j = 0; j < init.size(); ++j) {
            const std::size_t off = Nav::kDim + kCalibBlock * j;
            for (std::size_t a = 0; a < 3; ++a)
                q.push_back({off + a, rot_sigma * rot_sigma});
            for (std::size_t a = 0; a < 3; ++a)
                q.push_back({off + 3 + a, trans_sigma * trans_sigma});
        }
        // To preserve positive semidefiniteness and comply with the generic CovarianceModel
        // interface policy (supporting both FullCovariance and SqrtCovariance), we inject
        // the initial calibration priors as process noise via `predict()` with identity.
        cov_.predict(Iden, q);
        calib_ = std::move(init);
    }

    // ── filter operations ────────────────────────────────────────────
    /// S2_propagation: propagate the live nav state and the joint covariance over
    /// one IMU interval, the samples at both of its ends (#616).
    /// The clone block is static under propagation (cross-covariance via the joint
    /// Φ = blkdiag(Φ_nav, I)); only the nav rows/cols evolve.
    void propagate(const ImuInterval<T>& in) {
        const T dt = in.dt;
        if (!(dt > T{0}))
            return;
        const std::size_t d = dim();
        // Joint Φ: nav block from the invariant propagator, clones identity.
        DynMat<T> F = DynMat<T>::identity(d);
        const DynMat<T> Fn = prop_.phi(nav_.X.rotation(), nav_.X.velocity(), nav_.X.position(), dt);
        for (std::size_t i = 0; i < Nav::kDim; ++i)
            for (std::size_t j = 0; j < Nav::kDim; ++j)
                F(i, j) = Fn(i, j);
        // Joint noise factor: the nav rows from the propagator, zero elsewhere.
        const DynMat<T> Ln = prop_.noise_factor(nav_.X.rotation(), nav_.X.velocity(), nav_.X.position(), dt);
        DynMat<T> L(d, Ln.cols);
        for (std::size_t i = 0; i < Nav::kDim; ++i)
            for (std::size_t j = 0; j < Ln.cols; ++j)
                L(i, j) = Ln(i, j);
        cov_.predict_factor(F, L);
        prop_.propagate_mean(nav_, in);  // joint covariance handled above
        nav_.timestamp += static_cast<double>(dt);
    }
    /// The same over `dt` on one sample held constant (ImuInterval::held).
    void propagate(const Vec3& gyro, const Vec3& accel, T dt) {
        propagate(ImuInterval<T>::held(gyro, accel, dt));
    }

    /// S3_augmentation: append a clone of the current nav pose to the window (then
    /// S9 if the window overflows). The clone shares the
    /// nav error at clone time: δθ_c = δθ_nav, δρ_c = δp_nav.
    void augment_clone() {
        const std::size_t d = dim();
        DynMat<T> G(d + kCloneDim, d);
        for (std::size_t i = 0; i < d; ++i)
            G(i, i) = T{1};
        for (std::size_t i = 0; i < 3; ++i) {
            G(d + i, Nav::kTheta + i) = T{1};    // clone δθ_c = δθ
            G(d + 3 + i, Nav::kPos + i) = T{1};  // clone δρ_c = δp
        }
        cov_.transform(G);
        clones_.push_back({nav_.X.rotation(), nav_.X.position()});
        if (clones_.size() > cfg_.max_clones)
            marginalize_clone(0);  // drop the oldest
    }

    /// S9_marginalization: drop clone `idx` — delete its 6 joint rows/cols and erase it.
    void marginalize_clone(std::size_t idx) {
        if (idx >= clones_.size())
            return;
        const std::size_t d = dim();
        const std::size_t off = clone_offset(idx);
        std::vector<std::size_t> keep;
        keep.reserve(d - kCloneDim);
        for (std::size_t i = 0; i < d; ++i)
            if (i < off || i >= off + kCloneDim)
                keep.push_back(i);
        cov_.marginalize(keep);
        clones_.erase(clones_.begin() + static_cast<std::ptrdiff_t>(idx));
    }

    /// Process one feature track over the current window: triangulate (S5), build
    /// the invariant measurement on the joint state (S6a; nav columns zero — the
    /// feature constrains only the clones; the nav is corrected through
    /// cross-covariance), marginalize the feature (S6b), gate (S6d), EKF-update
    /// (S6e), and retract nav + clones in the right-invariant box-plus. Returns
    /// true iff the state was updated.
    bool update(const InvariantTrack<T>& track) {
        last_nis_ = NisSample<T>{};
        if (track.size() < 2 || clones_.empty())
            return false;
        InvariantTrack<T> obs = track;
        for (auto& o : obs)
            if (o.camera_index < cfg_.pixel_noise.size())
                o.W = cfg_.pixel_noise[o.camera_index].whitener(o.xy);
        // Keep fixed projection extrinsics separate from "estimated calibration columns" fallback.
        // If calib_ is empty (calibration is disabled), we fall back to static non-estimable cfg_ parameters.
        const auto& active_cal = calib_.empty() ? std::vector<Calib>{{cfg_.R_imu_cam, cfg_.p_imu_cam}} : calib_;
        const bool estimate_cal = !calib_.empty();

        // S5_triangulation
        if (cfg_.min_parallax_deg > T{0} && !sufficient_parallax(obs, active_cal))
            return false;
        auto tri = triangulate_invariant<T>(clones_, obs, active_cal);
        if (!tri.ok || !refine_invariant_feature<T>(clones_, obs, tri.p_f, active_cal, cfg_.max_triangulation_iters))
            return false;
        // S6a_jacobians
        const auto M = build_invariant_measurement<T>(clones_, obs, tri.p_f, active_cal, estimate_cal);
        if (!M.ok)
            return false;
        const std::vector<T> Hj = joint_jacobian(M);
        // S6b_nullspace_projection
        const std::size_t d = dim();
        const auto proj = features::msckf_left_nullspace_project<T>(M.H_f, Hj, M.r, M.rows2, d);
        if (proj.rows == 0)
            return false;
        DynMat<T> H(proj.rows, d);
        for (std::size_t i = 0; i < proj.rows; ++i)
            for (std::size_t j = 0; j < d; ++j)
                H(i, j) = proj.H_x[i * d + j];
        // S6c_compression: the identity — one feature per update leaves 2m − 3
        // rows, fewer than the joint dimension.
        // S6d_gating, with the NIS reported whether or not the gate accepts
        const T r2 = cfg_.normalized_sigma * cfg_.normalized_sigma;
        if (!gate(H, proj.r, r2))
            return false;
        // S6e_ekf_update
        return ekf_update(H, proj.r, r2);
    }

    /// S8: the v = 0 pseudo-measurement, posed in the body frame as the base
    /// filter's is (stages::s8_zero_velocity::apply). With R = Exp(δθ)·R̂ and
    /// v = Exp(δθ)·v̂ + ν the body velocity is Rᵀv ≈ R̂ᵀ(v̂ + ν): the attitude error
    /// drops out, so yaw, which is δθ = ẑ in this error, gets no information. Each
    /// axis has the same variance σ², so the rows may be turned by R̂, which leaves
    /// H_ν = I and r = −v̂. Posed in the world frame, H_θ = −[v̂]× measured yaw
    /// whenever v̂ ≠ 0 (#628). Returns true iff the state was updated.
    bool zero_velocity_update(T velocity_sigma) {
        const std::size_t d = dim();
        DynMat<T> H(3, d);
        const Vec3& v = nav_.X.velocity();
        std::vector<T> r(3);
        for (std::size_t i = 0; i < 3; ++i) {
            H(i, Nav::kVel + i) = T{1};
            r[i] = -v[i];
        }
        return ekf_update(H, r, velocity_sigma * velocity_sigma);
    }

    /// S8: the b_g = ω̄ pseudo-measurement at rest (the bias is additive in
    /// this error state): H selects δb_g, r = ω̄ − b̂_g, σ² per axis.
    bool gyro_bias_update(const Vec3& mean_rate, T sigma) {
        const std::size_t d = dim();
        DynMat<T> H(3, d);
        std::vector<T> r(3);
        for (std::size_t i = 0; i < 3; ++i) {
            H(i, Nav::kBg + i) = T{1};
            r[i] = mean_rate[i] - nav_.bg[i];
        }
        return ekf_update(H, r, sigma * sigma);
    }

    static constexpr std::size_t kCloneDim = 6;
    static constexpr std::size_t kCalibBlock = 6;

private:
    /// S5 parallax gate: the widest angle between the track's world-frame rays.
    [[nodiscard]] bool sufficient_parallax(const InvariantTrack<T>& obs, const std::vector<Calib>& cal) const {
        std::vector<Vec3> rays;
        rays.reserve(obs.size());
        for (const auto& o : obs) {
            if (o.clone_index >= clones_.size() || o.camera_index >= cal.size())
                return false;
            const Vec3 d = (clones_[o.clone_index].R * cal[o.camera_index].R_imu_cam) * Vec3{{o.xy[0], o.xy[1], T{1}}};
            rays.push_back(d * (T{1} / math::lie::detail::norm(d)));
        }
        return CameraUpdater<T>::has_sufficient_parallax(rays, cfg_.min_parallax_deg);
    }

    /// S6a: scatter the clone-only H_x (2m × nc_calib) into the joint H (2m × dim),
    /// placing each clone/calib block at its joint offset; nav columns stay zero.
    template <class Measurement>
    [[nodiscard]] std::vector<T> joint_jacobian(const Measurement& M) const {
        const std::size_t d = dim();
        const std::size_t nc6 = kCloneDim * clones_.size();
        const std::size_t n_calib = kCalibBlock * calib_.size();
        const std::size_t nc_calib = nc6 + n_calib;
        std::vector<T> Hj(M.rows2 * d, T{0});
        for (std::size_t row = 0; row < M.rows2; ++row) {
            for (std::size_t c = 0; c < clones_.size(); ++c)
                for (std::size_t k = 0; k < kCloneDim; ++k)
                    Hj[row * d + clone_offset(c) + k] = M.H_x[row * nc_calib + kCloneDim * c + k];
            for (std::size_t j = 0; j < calib_.size(); ++j)
                for (std::size_t k = 0; k < kCalibBlock; ++k)
                    Hj[row * d + calib_offset(j) + k] = M.H_x[row * nc_calib + nc6 + kCalibBlock * j + k];
        }
        return Hj;
    }

    /// S6d: χ² innovation gate. A single bad/low-parallax track can otherwise
    /// drive a large wrong correction. γ = rᵀS⁻¹r; reject if ill-conditioned or
    /// too large. Always passes when gating is disabled.
    [[nodiscard]] bool gate(const DynMat<T>& H, const std::vector<T>& r, T r2) {
        T gamma = T{0};
        const bool ok = cov_.mahalanobis(H, std::span<const T>{r}, r2, gamma);
        using std::sqrt;  // ADL: a non-IEEE T supplies its own
        T isum{0};
        for (const T v : r)
            isum += v;
        last_nis_ = NisSample<T>{gamma, H.rows, ok, isum / sqrt(r2)};
        if (!cfg_.enable_gating)
            return true;
        return ok && !(gamma > gate_line(H.rows));
    }

    /// The gate's acceptance line for k projected rows (as CameraUpdater's).
    [[nodiscard]] T gate_line(std::size_t k) const {
        if (cfg_.gate_rule == GateRule::per_dof)
            return cfg_.chi2_per_dof * static_cast<T>(k);
        return static_cast<T>(math::chi_square_quantile(1.0 - cfg_.gate_alpha, k));
    }

    /// S6e: the EKF update and the right-invariant retraction. A filter must
    /// never apply a non-finite correction, nor let a pathological update poison
    /// the covariance. The χ² gate (cholesky) rejects a non-PD S, but on real
    /// data a barely-conditioned sqrt-form update can still emit a non-finite
    /// δx; snapshot, and on any non-finite component restore the covariance and
    /// reject the track (it never happened). Keeps the estimator alive on a
    /// degenerate measurement instead of aborting in SO3::normalize.
    bool ekf_update(const DynMat<T>& H, const std::vector<T>& r, T r2) {
        const std::vector<T> R_diag(H.rows, r2);
        const Cov cov_snapshot = cov_;
        const std::vector<T> dx = cov_.update(H, std::span<const T>{r}, std::span<const T>{R_diag});
        // δx = K·r is the sentinel: a non-finite update means the gain/innovation
        // blew up, and the same factorization would have poisoned the covariance —
        // restoring the snapshot rolls both back. (A covariance that turns
        // non-finite while δx stays finite resurfaces as a non-finite δx on the
        // next update and is caught here then.) Use an unqualified isfinite so a
        // custom math::Scalar (e.g. a Universal posit) supplies its own via ADL —
        // never narrow to double, per the no-hardcoded-double rule.
        using std::isfinite;
        for (const T v : dx) {
            if (!isfinite(v)) {
                cov_ = cov_snapshot;
                return false;
            }
        }
        retract(dx);
        return true;
    }

    /// Box-plus the joint correction: nav on SE₂(3) (left/world-frame), biases
    /// additively (imperfect IEKF), each clone in the right-invariant retraction.
    void retract(const std::vector<T>& dx) {
        // Simplified Left-Invariant retraction (dR*p + rho) matching the propagator.
        const Vec3 dphi{{dx[Nav::kTheta], dx[Nav::kTheta + 1], dx[Nav::kTheta + 2]}};
        const Vec3 dnu{{dx[Nav::kVel], dx[Nav::kVel + 1], dx[Nav::kVel + 2]}};
        const Vec3 drho{{dx[Nav::kPos], dx[Nav::kPos + 1], dx[Nav::kPos + 2]}};
        const SO3 dR = SO3::exp(dphi);
        nav_.X = SE23(dR * nav_.X.rotation(), dR * nav_.X.velocity() + dnu, dR * nav_.X.position() + drho);
        nav_.bg = nav_.bg + Vec3{{dx[Nav::kBg], dx[Nav::kBg + 1], dx[Nav::kBg + 2]}};
        nav_.ba = nav_.ba + Vec3{{dx[Nav::kBa], dx[Nav::kBa + 1], dx[Nav::kBa + 2]}};
        if (!calib_.empty()) {
            for (std::size_t j = 0; j < calib_.size(); ++j) {
                const std::size_t off = calib_offset(j);
                const Vec3 dtheta{{dx[off], dx[off + 1], dx[off + 2]}};
                const Vec3 dp{{dx[off + 3], dx[off + 4], dx[off + 5]}};
                // Rotation retracts via right-multiplication semantics matching the Jacobian's perturbation convention
                calib_[j].R_imu_cam = calib_[j].R_imu_cam * SO3::exp(dtheta);
                calib_[j].p_imu_cam = calib_[j].p_imu_cam + dp;
            }
        }
        for (std::size_t c = 0; c < clones_.size(); ++c) {
            const std::size_t off = clone_offset(c);
            retract_invariant<T>(
                clones_[c], Vec3{{dx[off], dx[off + 1], dx[off + 2]}}, Vec3{{dx[off + 3], dx[off + 4], dx[off + 5]}});
        }
    }

    Config cfg_;
    InvariantPropagator<T> prop_;
    Nav nav_{};
    std::vector<Clone> clones_;
    std::vector<Calib> calib_;
    Cov cov_;
    NisSample<T> last_nis_{};
};

}  // namespace branes::sdk::msckf

#endif  // BRANES_SDK_MSCKF_MSCKF_INVARIANT_BACKEND_HPP
