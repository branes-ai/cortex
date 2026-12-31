// SPDX-License-Identifier: MIT
//
// branes/sdk/msckf/stages/s7_slam_features.hpp — stage S7: long-lived features
// kept in the filter state (docs/pipeline/canonical-pipeline.md §S7).
//
//   initialize(state, updater, id, track)  → state + landmark, by delayed initialization
//   update(state, updater, observations)   → state', every landmark seen in the newest clone
//   marginalize_unseen(state, seen)        → state without the landmarks whose track ended
//
// The MSCKF spends a feature once: at the latest when its track spans the whole
// window. A feature still tracked then can keep constraining the pose for as
// long as it is seen, but only if its position error stays correlated with the
// state, so it moves into the state (Li & Mourikis 2013, the hybrid
// MSCKF/SLAM filter; Geneva et al. 2020).
//
// Delayed initialization. The track's stacked system r = H_x δx + H_f δp_f + n
// is rotated by an orthogonal Qᵀ that makes H_f upper triangular:
//   [ r₁ ]   [ H_x1 ]      [ R_f ]         [ n₁ ]
//   [ r₂ ] = [ H_x2 ] δx + [  0  ] δp_f +  [ n₂ ]
// The top three rows define the landmark, δp_f = R_f⁻¹(r₁ − H_x1 δx − n₁), and
// with it its covariance and its correlation with every state; n₁ is
// independent of n₂. The bottom rows are the MSCKF update of the same track,
// gated and applied as usual, so the information is used exactly once.
//
// Positions are global with additive error. With FEJ (State::fej) the
// landmark's Jacobians stay at its first estimate, so in-state features add no
// information along global yaw and position either.
//
// Clean room, from the papers. Header-only, C++20, type-generic.

#ifndef BRANES_SDK_MSCKF_STAGES_S7_SLAM_FEATURES_HPP
#define BRANES_SDK_MSCKF_STAGES_S7_SLAM_FEATURES_HPP

#include <branes/math/lie/detail.hpp>
#include <branes/sdk/msckf/camera_updater.hpp>
#include <branes/sdk/msckf/state_helper.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace branes::sdk::msckf::stages::s7_slam_features {

/// Largest σ(position) / depth a landmark may start with. Its later updates
/// linearize the projection about the estimate, which holds only while the
/// uncertainty is small against the depth; an uncertain feature stays with the
/// MSCKF update, which marginalizes it instead.
inline constexpr double kMaxRelativeSigma = 0.1;

/// Consecutive gated observations after which a landmark is dropped. One is
/// within the gate's own false-rejection rate (α); two in a row means the
/// track has left the point.
inline constexpr int kMaxGated = 2;

template <math::Scalar T>
struct InitResult {
    bool added = false;    ///< the landmark is in the state
    NisSample<T> nis{};    ///< of the track's MSCKF part (valid when it was gated)
    bool updated = false;  ///< the MSCKF part was applied
};

/// The track's system rotated so that H_f is upper triangular (Givens).
template <math::Scalar T>
struct SplitSystem {
    DynMat<T> Rf;                    ///< 3×3, upper triangular
    DynMat<T> Hx1;                   ///< 3×n
    std::vector<T> r1;               ///< 3
    ProjectedMeasurement<T> bottom;  ///< (2m − 3) rows, free of the feature
};

template <math::Scalar T>
[[nodiscard]] SplitSystem<T> split(const MeasurementSystem<T>& sys) {
    using math::lie::detail::sqrt_;
    const std::size_t m = sys.rows, n = sys.cols, w = 3 + n + 1;
    DynMat<T> a(m, w);
    for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t j = 0; j < 3; ++j)
            a(i, j) = sys.Hf[i * 3 + j];
        for (std::size_t j = 0; j < n; ++j)
            a(i, 3 + j) = sys.Hx[i * n + j];
        a(i, 3 + n) = sys.r[i];
    }
    for (std::size_t c = 0; c < 3; ++c)
        for (std::size_t i = m - 1; i > c; --i) {
            const T x = a(i - 1, c), y = a(i, c);
            if (y == T{0})
                continue;
            const T h = sqrt_(x * x + y * y);
            const T cs = x / h, sn = y / h;
            for (std::size_t j = c; j < w; ++j) {
                const T u = a(i - 1, j), v = a(i, j);
                a(i - 1, j) = cs * u + sn * v;
                a(i, j) = cs * v - sn * u;
            }
        }
    SplitSystem<T> out{DynMat<T>(3, 3), DynMat<T>(3, n), std::vector<T>(3), {DynMat<T>(m - 3, n), {}}};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = i; j < 3; ++j)
            out.Rf(i, j) = a(i, j);
        for (std::size_t j = 0; j < n; ++j)
            out.Hx1(i, j) = a(i, 3 + j);
        out.r1[i] = a(i, 3 + n);
    }
    out.bottom.r.resize(m - 3);
    for (std::size_t i = 3; i < m; ++i) {
        for (std::size_t j = 0; j < n; ++j)
            out.bottom.H(i - 3, j) = a(i, 3 + j);
        out.bottom.r[i - 3] = a(i, 3 + n);
    }
    return out;
}

/// Move the feature of `track` into the state. Nothing changes (`added` false,
/// `nis` possibly set) when it does not triangulate, is too uncertain for its
/// depth, or fails the χ² gate; the caller may then treat it as an MSCKF track.
template <math::Scalar T, class Cov>
InitResult<T>
initialize(State<T, Cov>& s, const CameraUpdater<T>& updater, std::uint64_t id, const FeatureTrack<T>& track) {
    using St = State<T, Cov>;
    using Vec3 = typename St::Vec3;
    InitResult<T> out;
    if (!updater.validate_track(s, track))
        return out;
    Vec3 p_f;
    MeasurementSystem<T> sys;
    if (!updater.triangulate(s, track.observations, p_f) ||
        !updater.measurement_system(s, track.observations, p_f, sys) || sys.rows <= 3)
        return out;
    const SplitSystem<T> sp = split(sys);

    // R_f⁻¹ by back substitution.
    DynMat<T> Ri(3, 3);
    for (std::size_t c = 0; c < 3; ++c)
        for (std::size_t ii = 3; ii-- > 0;) {
            if (sp.Rf(ii, ii) == T{0})
                return out;
            T x = ii == c ? T{1} : T{0};
            for (std::size_t k = ii + 1; k < 3; ++k)
                x -= sp.Rf(ii, k) * Ri(k, c);
            Ri(ii, c) = x / sp.Rf(ii, ii);
        }
    // σ(p_f | poses) against the distance to the newest view.
    T frob{0};
    for (const T& x : Ri.d)
        frob += x * x;
    const T depth = math::lie::detail::norm(p_f - updater.camera_pose(s, track.observations.back()).center);
    const T var = updater.measurement_variance();
    const T limit = static_cast<T>(kMaxRelativeSigma) * depth;
    if (!(var * frob < limit * limit))
        return out;

    const auto gate = updater.gate(s, sp.bottom, true);
    out.nis = gate.nis;
    if (!gate.accepted)
        return out;

    // P ← [I; −R_f⁻¹H_x1] P [·]ᵀ + R_f⁻¹ σ²I R_f⁻ᵀ, in two steps every covariance
    // policy supports: append the noise n₁ as three states of variance σ², then
    // map it (and δx) onto the landmark.
    const std::size_t d = s.dim();
    DynMat<T> grow(d + 3, d), hold = DynMat<T>::identity(d + 3), map = DynMat<T>::identity(d + 3);
    for (std::size_t i = 0; i < d; ++i)
        grow(i, i) = T{1};
    s.cov.transform(grow);
    const std::vector<NoiseTerm<T>> q{{d, var}, {d + 1, var}, {d + 2, var}};
    s.cov.predict(hold, std::span<const NoiseTerm<T>>{q});
    const DynMat<T> J = mul(Ri, sp.Hx1);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < d; ++j)
            map(d + i, j) = -J(i, j);
        for (std::size_t j = 0; j < 3; ++j)
            map(d + i, d + j) = Ri(i, j);
    }
    s.cov.transform(map);
    typename St::Landmark lm;
    lm.id = id;
    lm.p_first = p_f;  // the Jacobians above were taken here
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j)
            p_f[i] += Ri(i, j) * sp.r1[j];
    lm.p = p_f;
    s.landmarks.push_back(lm);
    out.added = true;

    // The rest of the track, which does not involve the landmark.
    ProjectedMeasurement<T> rest{DynMat<T>(sp.bottom.H.rows, d + 3), sp.bottom.r};
    for (std::size_t i = 0; i < rest.H.rows; ++i)
        for (std::size_t j = 0; j < d; ++j)
            rest.H(i, j) = sp.bottom.H(i, j);
    (void)updater.apply_update(s, rest);
    out.updated = true;
    return out;
}

/// One landmark's observation in the newest clone.
template <math::Scalar T>
struct Observation {
    std::uint64_t id = 0;
    std::size_t camera_index = 0;
    math::lie::detail::Vec<T, 2> xy{};
};

template <math::Scalar T>
struct UpdateResult {
    std::size_t used = 0;
    std::size_t gated = 0;
    std::vector<NisSample<T>> nis;  ///< one 2-dof sample per landmark observed
};

/// Update with every landmark observed in the newest clone: each passes the χ²
/// gate on its own, and the survivors are applied together, linearized at one
/// state. A landmark gated `kMaxGated` frames in a row is dropped; a frame counts
/// as gated if no camera's observation passed.
/// Precondition: the newest clone was taken at the observations' time.
template <math::Scalar T, class Cov>
UpdateResult<T>
update(State<T, Cov>& s, const CameraUpdater<T>& updater, std::span<const Observation<T>> observations) {
    using St = State<T, Cov>;
    UpdateResult<T> out;
    if (s.clones.empty() || s.landmarks.empty())
        return out;
    const std::size_t n = s.dim(), clone = s.clones.size() - 1, coff = s.clone_offset(clone);
    std::vector<ProjectedMeasurement<T>> kept;
    enum class Seen : char { no, behind, gated, accepted };
    std::vector<Seen> seen(s.landmarks.size(), Seen::no);  // this frame, over all cameras
    for (const auto& o : observations) {
        const auto it =
            std::find_if(s.landmarks.begin(), s.landmarks.end(), [&](const auto& l) { return l.id == o.id; });
        if (it == s.landmarks.end())
            continue;
        auto& verdict = seen[static_cast<std::size_t>(it - s.landmarks.begin())];
        const CameraObservation<T> co{clone, o.camera_index, o.xy};
        auto J = updater.landmark_jacobians(s, co, it->p, s.fej ? it->p_first : it->p);
        if (!J.valid) {
            verdict = std::max(verdict, Seen::behind);
            continue;
        }
        math::lie::detail::Vec<T, 2> res{{o.xy[0] - J.h[0], o.xy[1] - J.h[1]}};
        updater.whiten(co, J, res);
        const std::size_t loff = s.landmark_offset(static_cast<std::size_t>(it - s.landmarks.begin()));
        ProjectedMeasurement<T> m{DynMat<T>(2, n), std::vector<T>(2)};
        for (std::size_t a = 0; a < 2; ++a) {
            m.r[a] = res[a];
            for (std::size_t b = 0; b < 3; ++b) {
                m.H(a, coff + b) = J.Htheta(a, b);
                m.H(a, coff + 3 + b) = -J.Hf(a, b);
                m.H(a, loff + b) = J.Hf(a, b);
                if (o.camera_index < s.calib.size()) {
                    m.H(a, s.calib_offset(o.camera_index) + b) = J.Hext_theta(a, b);
                    m.H(a, s.calib_offset(o.camera_index) + 3 + b) = J.Hext_p(a, b);
                }
            }
        }
        const auto gate = updater.gate(s, m, true);
        out.nis.push_back(gate.nis);
        if (!gate.accepted) {
            verdict = std::max(verdict, Seen::gated);
            ++out.gated;
            continue;
        }
        verdict = Seen::accepted;
        kept.push_back(std::move(m));
    }
    for (std::size_t l = 0; l < seen.size(); ++l) {
        auto& gated = s.landmarks[l].gated;
        if (seen[l] == Seen::accepted)
            gated = 0;
        else if (seen[l] == Seen::gated)
            ++gated;
        else if (seen[l] == Seen::behind)
            gated = kMaxGated;  // behind the camera: the estimate is wrong
    }
    out.used = kept.size();
    if (!kept.empty()) {
        ProjectedMeasurement<T> all{DynMat<T>(2 * kept.size(), n), std::vector<T>(2 * kept.size())};
        for (std::size_t k = 0; k < kept.size(); ++k)
            for (std::size_t a = 0; a < 2; ++a) {
                all.r[2 * k + a] = kept[k].r[a];
                for (std::size_t j = 0; j < n; ++j)
                    all.H(2 * k + a, j) = kept[k].H(a, j);
            }
        (void)updater.apply_update(s, all);
    }
    for (std::size_t l = s.landmarks.size(); l-- > 0;)
        if (s.landmarks[l].gated >= kMaxGated)
            StateHelper<T>::marginalize_landmark(s, l);
    return out;
}

/// Drop the landmarks whose track ended (`seen(id)` false this frame).
/// Returns how many.
template <math::Scalar T, class Cov, class Seen>
std::size_t marginalize_unseen(State<T, Cov>& s, Seen&& seen) {
    std::size_t dropped = 0;
    for (std::size_t l = s.landmarks.size(); l-- > 0;)
        if (!seen(s.landmarks[l].id)) {
            StateHelper<T>::marginalize_landmark(s, l);
            ++dropped;
        }
    return dropped;
}

}  // namespace branes::sdk::msckf::stages::s7_slam_features

#endif  // BRANES_SDK_MSCKF_STAGES_S7_SLAM_FEATURES_HPP
