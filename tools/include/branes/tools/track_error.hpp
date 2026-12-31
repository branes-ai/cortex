// SPDX-License-Identifier: MIT
//
// branes/tools/track_error.hpp — the S4 front end's error against ground truth,
// with no filter in the loop.
//
// Every track is cut into the spans the MSCKF consumes (at most `window`
// frames), each span is triangulated by the shipped S5 solver from the
// GROUND-TRUTH camera poses, and its reprojection residual is reported as a
// per-axis pixel σ: sqrt(SSE / (2m − 3)), three degrees of freedom going to the
// feature. With correct tracks this is the front end's pixel noise plus the
// ground truth's own relative-pose error over the span; a track that slid to
// another surface or onto a moving edge stands far above it. That is what S6's
// R must describe and its χ² gate must reject.
//
// Header-only, C++20.

#ifndef BRANES_TOOLS_TRACK_ERROR_HPP
#define BRANES_TOOLS_TRACK_ERROR_HPP

#include <branes/sdk/msckf/camera_updater.hpp>
#include <branes/sdk/msckf/state.hpp>
#include <branes/sdk/vio_backend.hpp>
#include <branes/tools/ideal_tracks.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace branes::tools {

struct TrackErrorSummary {
    std::size_t tracks = 0;    ///< spans scored (≥ 3 observations, triangulated)
    std::size_t failed = 0;    ///< spans S5 could not triangulate from the true poses
    double mean_length = 0.0;  ///< observations per scored span
    double median_px = 0.0;    ///< per-span residual σ
    double p90_px = 0.0;
    double outlier_share = 0.0;  ///< spans above `outlier_px`, failed ones included
    double inlier_rms_px = 0.0;  ///< pooled over the spans below it
};

class TrackErrorMeter {
public:
    using SE3 = math::lie::SE3<double>;

    TrackErrorMeter(std::vector<sdk::eval::StampedPose<double>> gt,
                    const math::cameras::PinholeRadtanCamera<double>& camera,
                    const SE3& T_imu_cam,
                    std::size_t window = 11,
                    double outlier_px = 3.0)
        : poses_(std::move(gt), camera, T_imu_cam), cam_(camera),
          updater_({sdk::msckf::CameraExtrinsics<double>{T_imu_cam.rotation(), T_imu_cam.translation()}}),
          window_(window), outlier_px_(outlier_px) {
        if (window_ < 3)
            throw std::invalid_argument("TrackErrorMeter: a span needs at least 3 observations");
    }

    /// One frame's front-end observations. Frames the ground truth does not
    /// cover are skipped, ending every open span.
    void add(double t_s, std::span<const sdk::FrontendObservation<double>> obs) {
        const auto pose = poses_.pose_at(t_s);
        if (!pose) {
            flush();
            return;
        }
        std::map<std::uint64_t, Span> next;
        for (const auto& o : obs) {
            const auto b = cam_.unproject({o.u, o.v});
            Span s;
            if (auto it = open_.find(o.feature_id); it != open_.end()) {
                s = std::move(it->second);
                open_.erase(it);
            }
            s.push_back({*pose, {{b[0] / b[2], b[1] / b[2]}}, {{o.u, o.v}}});
            if (s.size() == window_) {
                score(s);
                s.clear();
            }
            next.emplace(o.feature_id, std::move(s));
        }
        flush();  // what is left in open_ was not seen this frame: ended
        open_ = std::move(next);
    }

    [[nodiscard]] TrackErrorSummary finish() {
        flush();
        TrackErrorSummary out;
        out.tracks = sigma_.size();
        out.failed = failed_;
        if (sigma_.empty()) {
            out.outlier_share = failed_ > 0 ? 1.0 : 0.0;
            return out;
        }
        std::size_t obs = 0, bad = failed_, dof = 0;
        double sse = 0.0;
        std::vector<double> s;
        for (const auto& r : sigma_) {
            s.push_back(r.sigma_px);
            obs += r.length;
            if (r.sigma_px > outlier_px_) {
                ++bad;
                continue;
            }
            const std::size_t k = 2 * r.length - 3;
            dof += k;
            sse += r.sigma_px * r.sigma_px * static_cast<double>(k);
        }
        std::sort(s.begin(), s.end());
        out.mean_length = static_cast<double>(obs) / static_cast<double>(s.size());
        out.median_px = s[s.size() / 2];
        out.p90_px = s[std::min(s.size() - 1, s.size() * 9 / 10)];
        out.outlier_share = static_cast<double>(bad) / static_cast<double>(s.size() + failed_);
        out.inlier_rms_px = dof ? std::sqrt(sse / static_cast<double>(dof)) : 0.0;
        return out;
    }

private:
    struct Obs {
        SE3 pose;
        math::lie::detail::Vec<double, 2> xy;  ///< normalized, undistorted
        math::lie::detail::Vec<double, 2> px;  ///< as measured
    };
    using Span = std::vector<Obs>;
    struct Row {
        double sigma_px;
        std::size_t length;
    };

    void flush() {
        for (const auto& [id, s] : open_)
            score(s);
        open_.clear();
    }

    void score(const Span& span) {
        if (span.size() < 3)
            return;
        sdk::msckf::State<double> st;
        sdk::msckf::FeatureTrack<double> track;
        for (std::size_t i = 0; i < span.size(); ++i) {
            st.clones.push_back({span[i].pose.rotation(), span[i].pose.translation(), static_cast<double>(i)});
            track.observations.push_back({i, 0, span[i].xy});
        }
        math::lie::detail::Vec<double, 3> p;
        if (!updater_.triangulate(st, track.observations, p)) {
            ++failed_;
            return;
        }
        double sse = 0.0;
        for (const auto& o : track.observations) {
            const auto J = updater_.projection_jacobians(st, o, p);
            if (!J.valid) {
                ++failed_;
                return;
            }
            // In the image: the lens distortion shrinks a pixel's share of the
            // normalized plane toward the edges, so fx alone would not do.
            const auto uv = cam_.project({J.h[0], J.h[1], 1.0});
            const auto& px = span[o.clone_index].px;
            sse += (px[0] - uv[0]) * (px[0] - uv[0]) + (px[1] - uv[1]) * (px[1] - uv[1]);
        }
        sigma_.push_back({std::sqrt(sse / static_cast<double>(2 * span.size() - 3)), span.size()});
    }

    IdealTracks<double> poses_;  // for the interpolated ground-truth pose
    math::cameras::PinholeRadtanCamera<double> cam_;
    sdk::msckf::CameraUpdater<double> updater_;
    std::size_t window_;
    double outlier_px_;
    std::map<std::uint64_t, Span> open_;
    std::vector<Row> sigma_;
    std::size_t failed_ = 0;
};

}  // namespace branes::tools

#endif  // BRANES_TOOLS_TRACK_ERROR_HPP
