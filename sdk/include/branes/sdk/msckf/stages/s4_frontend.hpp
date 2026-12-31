// SPDX-License-Identifier: MIT
//
// branes/sdk/msckf/stages/s4_frontend.hpp — stage S4_frontend as an explicit
// transformation on the backend side (issue #452,
// docs/pipeline/canonical-pipeline.md §S4).
//
//   track(frontend state, image, params)               → (state', observations, diagnostics)
//   apply(tracks, t, frame observations, S0 normalize) → (tracks', diagnostics: ended tracks)
//   assemble(track records, state)                     → FeatureTrack for S5/S6
//
// `track` is the image-domain front end (#456): pyramidal KLT of the existing
// tracks into the new frame, the optional forward-backward gate, and FAST
// replenishment up to the target count — producing one pixel observation per
// surviving track with a stable id. VioEstimator runs it per frame.
//
// `apply` is the hand-off to the backend: each observation is normalized by
// S0_sensor_model and appended to its feature's track, keyed by the clone TIME it
// was taken at (clone indices shift on marginalization; times do not). A
// feature not observed in this frame has ended; its id is released, in feature-id
// order, to the update.
//
// Header-only, C++20, type-generic.

#ifndef BRANES_SDK_MSCKF_STAGES_S4_FRONTEND_HPP
#define BRANES_SDK_MSCKF_STAGES_S4_FRONTEND_HPP

#include <branes/cv/fast.hpp>
#include <branes/cv/histogram.hpp>
#include <branes/cv/image.hpp>
#include <branes/cv/klt.hpp>
#include <branes/cv/pyramid.hpp>
#include <branes/sdk/msckf/camera_updater.hpp>
#include <branes/sdk/msckf/state.hpp>
#include <branes/sdk/sfm/two_view.hpp>
#include <branes/sdk/vio_backend.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace branes::sdk {

/// Front-end tuning. Defaults target a ~480p grayscale stream.
struct FrontendParams {
    int pyramid_levels = 5;              ///< a fast rotation moves features tens of pixels a frame
    double fast_threshold = 20.0;        ///< FAST-9 contrast threshold
    std::size_t target_features = 150;   ///< re-detect when tracked count drops below
    double min_feature_distance = 15.0;  ///< px; suppress detections near existing tracks
    /// S4 forward-backward gate: re-track each survivor back to the previous frame
    /// and drop it if the round-trip error exceeds this (px). Rejects tracks that
    /// drifted to a confidently-wrong location before they reach the backend.
    /// Costs a second KLT pass. Without it and the epipolar check, 10–52% of the
    /// tracks on EuRoC are more than 3 px off ground truth; with both, 1–6%.
    /// 0 disables it.
    double fb_max_residual = 1.0;
    /// S4 detection margin (#474): seed only corners the KLT can place a template
    /// for on every pyramid level (`cv::klt_trackable`). FAST finds corners up to
    /// 3 px from the edge, but the coarsest level needs about (hw + 1)·2^(levels−1)
    /// px (≈24 at the defaults), so without this most new tracks in that band die
    /// on their first tracked frame (81% on EuRoC V1_01; 2.9% with it).
    /// **Default false**: turning it on costs about 10% EuRoC ATE on V1_01 and
    /// V2_03 (a tie on MH_05) with the body-frame filter, for reasons still open
    /// (#574), so it stays opt-in until that is understood.
    bool detect_trackable_only = false;
    /// Equalize each frame's histogram before tracking and detecting, so an
    /// exposure change does not read as motion or as lost contrast.
    bool equalize = false;
    /// S4 epipolar RANSAC (geneva2020, visual tracking): drop a track whose
    /// frame-to-frame motion is more than this many pixels (Sampson distance)
    /// from the essential matrix most tracks agree on. Works on undistorted
    /// points, so it needs the camera's `unproject`; 0 disables it.
    double ransac_threshold_px = 1.0;
    cv::KltParams klt{.window_half = 7};
};

}  // namespace branes::sdk

namespace branes::sdk::msckf::stages::s4_frontend {

using Pixel = std::uint8_t;

/// One live image-domain track: a stable id and its current pixel position.
struct FrontendTrack {
    std::uint64_t id = 0;
    float x = 0.0f;
    float y = 0.0f;
};

/// The front end's state between frames: the previous frame's pyramid and the
/// live tracks, with the next id to assign.
struct FrontendState {
    cv::Pyramid<Pixel> prev_pyramid{};
    bool have_prev = false;
    std::vector<FrontendTrack> tracks;
    std::uint64_t next_id = 0;
};

struct TrackDiagnostics {
    std::size_t tracks_in = 0;        ///< live tracks entering the frame
    std::size_t klt_lost = 0;         ///< lost or out of bounds in forward KLT
    std::size_t fb_rejected = 0;      ///< failed the forward-backward gate (when enabled)
    std::size_t detected = 0;         ///< new tracks from FAST replenishment
    std::size_t tracks_out = 0;       ///< live tracks after the frame (= observations)
    std::size_t ransac_rejected = 0;  ///< off the consensus epipolar geometry (when enabled)
};

template <math::Scalar T>
struct TrackResult {
    std::vector<FrontendObservation<T>> observations;  ///< one per surviving track, camera 0
    TrackDiagnostics diag;
};

namespace detail {
// Add the strongest FAST corners that are far enough from every existing
// track, up to the target count. With `detect_trackable_only`, a corner the KLT
// could not place a template for on every pyramid level is skipped (#474).
inline std::size_t detect_new(FrontendState& st, const cv::Pyramid<Pixel>& pyr, const FrontendParams& fe) {
    auto kps = cv::detect_fast(pyr.level(0), fe.fast_threshold);
    std::sort(
        kps.begin(), kps.end(), [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });
    const double min_d2 = fe.min_feature_distance * fe.min_feature_distance;
    std::size_t added = 0;
    for (const auto& kp : kps) {
        if (st.tracks.size() >= fe.target_features)
            break;
        if (fe.detect_trackable_only && !cv::klt_trackable(pyr, kp.x, kp.y, fe.klt))
            continue;
        bool too_close = false;
        for (const auto& t : st.tracks) {
            const double dx = static_cast<double>(kp.x) - t.x;
            const double dy = static_cast<double>(kp.y) - t.y;
            if (dx * dx + dy * dy < min_d2) {
                too_close = true;
                break;
            }
        }
        if (!too_close) {
            st.tracks.push_back(FrontendTrack{st.next_id++, kp.x, kp.y});
            ++added;
        }
    }
    return added;
}

// Keep only the tracks consistent with the epipolar geometry most of them agree
// on. `from[i]` is kept[i]'s position in the previous frame. With fewer than
// `kMinTracks` tracks, or no consensus of half of them, nothing is dropped: the
// geometry is not known well enough to accuse a track. A pure rotation leaves E
// undetermined, but every correct track still satisfies the E that is drawn.
template <class Camera>
std::size_t reject_off_epipolar(std::vector<FrontendTrack>& kept,
                                const std::vector<cv::KeyPoint>& from,
                                double threshold_px,
                                const Camera& camera) {
    constexpr std::size_t kMinTracks = 16;
    const std::size_t n = kept.size();
    if (n < kMinTracks)
        return 0;
    using C = std::remove_cvref_t<decltype(camera.fx())>;
    std::vector<sfm::Vec2<double>> a(n), b(n);
    const auto normalized = [&](float x, float y) {
        const auto r = camera.unproject({static_cast<C>(x), static_cast<C>(y)});
        return sfm::Vec2<double>{{static_cast<double>(r[0] / r[2]), static_cast<double>(r[1] / r[2])}};
    };
    for (std::size_t i = 0; i < n; ++i) {
        a[i] = normalized(from[i].x, from[i].y);
        b[i] = normalized(kept[i].x, kept[i].y);
    }
    const auto in = sfm::epipolar_inliers<double>(a, b, threshold_px / static_cast<double>(camera.fx()));
    if (2 * in.size() < n)
        return 0;
    std::vector<FrontendTrack> out;
    out.reserve(in.size());
    for (const std::size_t i : in)
        out.push_back(kept[i]);
    kept = std::move(out);
    return n - in.size();
}
}  // namespace detail

/// The `unproject` of a caller without a camera model: no epipolar RANSAC.
struct NoCamera {};

/// Track the live features into `image`, replenish with new FAST detections,
/// and return one observation per surviving track. `camera` is camera 0's model
/// (`unproject({u, v})` → bearing, and `fx()`), which the epipolar RANSAC needs.
template <math::Scalar T, class Camera = NoCamera>
TrackResult<T>
track(FrontendState& st, cv::Image<const Pixel> image, const FrontendParams& fe, const Camera& camera = {}) {
    TrackResult<T> out;
    out.diag.tracks_in = st.tracks.size();
    // At least one level, so level(0) is always valid even if a caller sets a
    // non-positive pyramid_levels.
    cv::OwnedImage<Pixel> equalized;
    if (fe.equalize)
        equalized = cv::equalize_histogram(image);
    cv::Pyramid<Pixel> next(fe.equalize ? std::as_const(equalized).view() : image, std::max(1, fe.pyramid_levels));

    if (st.have_prev && !st.tracks.empty()) {
        std::vector<cv::KeyPoint> pts;
        pts.reserve(st.tracks.size());
        for (const auto& t : st.tracks)
            pts.push_back(cv::KeyPoint{t.x, t.y, 0.0f});
        const auto res = cv::track_klt_pyramidal(st.prev_pyramid, next, pts, fe.klt);

        // Forward-backward consistency: re-track the forward survivors back to
        // the previous frame; a self-consistent track returns to its origin.
        std::vector<cv::KeyPoint> back_pts;
        std::vector<cv::KltResult> back;
        if (fe.fb_max_residual > 0.0) {
            back_pts.reserve(res.size());
            for (const auto& rr : res)
                back_pts.push_back(cv::KeyPoint{rr.x, rr.y, 0.0f});
            back = cv::track_klt_pyramidal(next, st.prev_pyramid, back_pts, fe.klt);
        }
        const double fb2 = fe.fb_max_residual * fe.fb_max_residual;

        std::vector<FrontendTrack> kept;
        std::vector<cv::KeyPoint> from;  // each kept track's previous position
        kept.reserve(st.tracks.size());
        from.reserve(st.tracks.size());
        for (std::size_t i = 0; i < res.size(); ++i) {
            if (res[i].status != cv::TrackStatus::Tracked) {
                ++out.diag.klt_lost;
                continue;
            }
            if (fe.fb_max_residual > 0.0) {
                if (back[i].status != cv::TrackStatus::Tracked) {
                    ++out.diag.fb_rejected;
                    continue;  // can't verify the round trip → drop
                }
                const double dx = static_cast<double>(back[i].x) - pts[i].x;
                const double dy = static_cast<double>(back[i].y) - pts[i].y;
                if (dx * dx + dy * dy > fb2) {
                    ++out.diag.fb_rejected;
                    continue;  // failed forward-backward → drop the outlier
                }
            }
            FrontendTrack t = st.tracks[i];
            t.x = res[i].x;
            t.y = res[i].y;
            kept.push_back(t);
            from.push_back(pts[i]);
        }
        if constexpr (!std::is_same_v<Camera, NoCamera>)
            if (fe.ransac_threshold_px > 0.0)
                out.diag.ransac_rejected = detail::reject_off_epipolar(kept, from, fe.ransac_threshold_px, camera);
        st.tracks = std::move(kept);
    }

    if (st.tracks.size() < fe.target_features)
        out.diag.detected = detail::detect_new(st, next, fe);

    out.observations.reserve(st.tracks.size());
    for (const auto& t : st.tracks) {
        FrontendObservation<T> o;
        o.feature_id = t.id;
        o.camera_id = 0;
        o.u = static_cast<T>(t.x);
        o.v = static_cast<T>(t.y);
        out.observations.push_back(o);
    }
    out.diag.tracks_out = st.tracks.size();

    st.prev_pyramid = std::move(next);
    st.have_prev = true;
    return out;
}

/// One stored observation of a feature, tagged by the clone time it was taken at.
template <math::Scalar T>
struct ObsRec {
    double clone_time = 0.0;
    std::uint32_t camera_id = 0;
    math::lie::detail::Vec<T, 2> xy{};  ///< normalized image point
};

/// The live feature tracks, by feature id.
template <math::Scalar T>
using TrackTable = std::unordered_map<std::uint64_t, std::vector<ObsRec<T>>>;

struct Diagnostics {
    std::size_t ingested = 0;          ///< observations appended to a track
    std::size_t rejected = 0;          ///< observations S0 rejected (behind the camera, unknown camera)
    std::vector<std::uint64_t> ended;  ///< features not seen this frame, ascending id
};

/// Ingest one frame's observations at clone time `t`. `normalize(camera_id, u,
/// v, xy) → bool` is the S0 sensor model for that camera. Returns the features
/// whose track ended, sorted by id: tracks is an unordered_map whose iteration
/// order is hash-driven and varies across STL implementations, and sorting keeps
/// the EKF update sequence — and the order-dependent innovation-whiteness lag-1
/// telemetry — reproducible.
template <math::Scalar T, class Normalize>
Diagnostics apply(TrackTable<T>& tracks, double t, std::span<const FrontendObservation<T>> obs, Normalize&& normalize) {
    Diagnostics d;
    std::unordered_set<std::uint64_t> seen;
    seen.reserve(obs.size());
    for (const auto& o : obs) {
        math::lie::detail::Vec<T, 2> xy;
        if (!normalize(o.camera_id, o.u, o.v, xy)) {
            ++d.rejected;
            continue;  // behind the camera / bad calibration index
        }
        tracks[o.feature_id].push_back(ObsRec<T>{t, o.camera_id, xy});
        seen.insert(o.feature_id);
        ++d.ingested;
    }
    for (const auto& [id, recs] : tracks)
        if (seen.find(id) == seen.end())
            d.ended.push_back(id);
    std::sort(d.ended.begin(), d.ended.end());
    return d;
}

/// Index of the clone taken at time `t`, or npos if it has been marginalized.
template <math::Scalar T, class Cov>
[[nodiscard]] std::size_t clone_index_at(const State<T, Cov>& s, double t) {
    for (std::size_t i = 0; i < s.clones.size(); ++i)
        if (s.clones[i].timestamp == t)
            return i;
    return static_cast<std::size_t>(-1);
}

/// The updater's view of one feature: its observations whose clone is still in
/// the window, with clone times resolved to current clone indices.
template <math::Scalar T, class Cov>
[[nodiscard]] FeatureTrack<T> assemble(const std::vector<ObsRec<T>>& recs, const State<T, Cov>& s) {
    FeatureTrack<T> track;
    track.observations.reserve(recs.size());
    for (const ObsRec<T>& rec : recs) {
        const std::size_t ci = clone_index_at(s, rec.clone_time);
        if (ci != static_cast<std::size_t>(-1))
            track.observations.push_back({ci, rec.camera_id, rec.xy});
    }
    return track;
}

}  // namespace branes::sdk::msckf::stages::s4_frontend

#endif  // BRANES_SDK_MSCKF_STAGES_S4_FRONTEND_HPP
