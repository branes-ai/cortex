// SPDX-License-Identifier: MIT
//
// branes/sdk/msckf/stages/s8_zero_velocity.hpp — stage S8_zero_velocity
// (issue #600, docs/pipeline/canonical-pipeline.md §S8).
//
//   Detector::push_imu(gyro)        → the recent angular rates
//   Detector::push_frame(obs, cam)  → the recent pixel tracks of one camera
//   Detector::check()               → is the platform at rest? (both tests)
//   apply(state, sigma)             → the v = 0 pseudo-measurement update
//   apply_gyro_bias(state, ω̄, σ)    → the b_g = ω̄ pseudo-measurement update
//
// At rest a monocular MSCKF sees no translational parallax, so vision cannot
// hold the velocity, and the IMU's errors integrate freely: on EuRoC MH_01 the
// estimated speed grows from 0.06 to 1.6 m/s over the 22 s the drone rests on
// the ground. A zero-velocity update pins it.
//
// The detector needs both tests, and a wrong v = 0 would bias the filter, so
// both must agree:
// - the IMU's, the rate variation below a 20 Hz low-pass (as ImuInitializer's
//   vibration-robust rest test, #591). It cannot tell rest from motion at a
//   constant velocity: MH_01 at 46 s moves at 0.17 m/s with a rate variation
//   of 0.010 rad/s;
// - the image's, the median feature displacement over 0.25 s. It sees a
//   translation, which moves the features, but a pure rotation moves them as
//   well, and the IMU's test rejects that. Track noise displaces a feature as
//   much over one frame as over five, while motion adds up, so the one-frame
//   median is taken out in quadrature. It is measured about the displacement the
//   features share, which is motion, even one that reverses every frame, and is
//   the smallest of the window's. Without that, 1 px of noise (1.7 px of
//   median displacement) hid every rest, and the free velocity diverged.
// On the 11 EuRoC sequences the pair, before the noise was taken out (#600),
// fired at none of the 24,353 frames whose
// ground truth moves faster than 0.05 m/s, and at 47–78 % of the frames at
// rest: a measurement on those runs, not a guarantee.
//
// Header-only, C++20, type-generic.

#ifndef BRANES_SDK_MSCKF_STAGES_S8_ZERO_VELOCITY_HPP
#define BRANES_SDK_MSCKF_STAGES_S8_ZERO_VELOCITY_HPP

#include <branes/math/lie/detail.hpp>
#include <branes/sdk/msckf/dense.hpp>
#include <branes/sdk/msckf/state_helper.hpp>
#include <branes/sdk/vio_backend.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace branes::sdk::msckf::stages::s8_zero_velocity {

template <math::Scalar T>
struct Options {
    std::size_t imu_samples = 50;     ///< the IMU test's window (0.25 s at 200 Hz)
    std::size_t gyro_lowpass = 10;    ///< block length of the low-pass (50 ms: 20 Hz)
    T max_rate_variation = T(0.008);  ///< rad/s: at rest on EuRoC 0.001–0.005, moving ≥ 0.010
    std::size_t frames = 5;           ///< the disparity is over this many frames back, ≥ 2 (0.25 s at 20 Hz)
    T max_disparity_px = T{1};        ///< median feature displacement over those frames, pixels
    /// Scatter per frame above which the tracks give no verdict, pixels: track
    /// noise of 1 px scatters by 1.7, so more than this is motion (flow that
    /// differs between features, as when moving along the optical axis).
    T max_noise_px = T{2};
    std::size_t min_features = 10;  ///< features seen in both frames, else no visual verdict (not still)
    T velocity_sigma = T(0.01);     ///< m/s: σ of the v = 0 pseudo-measurement, per axis
};

/// What the detector saw.
template <math::Scalar T>
struct Diagnostics {
    bool still = false;  ///< both tests passed
    bool imu_still = false;
    bool vision_still = false;
    T rate_variation = T{0};   ///< rad/s
    T disparity_px = T{0};     ///< median over `frames`, less the noise, pixels
    T noise_px = T{0};         ///< what the track noise alone displaces in one frame (median)
    std::size_t features = 0;  ///< features the disparity is the median of
};

/// The stillness detector. Feed it every IMU sample and every frame after
/// initialization; ask it at each frame.
template <math::Scalar T>
class Detector {
public:
    using Vec3 = math::lie::detail::Vec<T, 3>;

    explicit Detector(const Options<T>& opt = {}) : opt_(opt) {
        if (opt_.frames < 2)  // over one frame, motion and track noise look the same
            throw std::invalid_argument("s8_zero_velocity::Detector: frames must be at least 2");
    }

    void reset() {
        gyro_.clear();
        frames_.clear();
    }

    void push_imu(const Vec3& gyro) {
        gyro_.push_back(gyro);
        while (gyro_.size() > opt_.imu_samples)
            gyro_.pop_front();
    }

    /// Keep camera `camera`'s pixel observations of this frame.
    void push_frame(std::span<const FrontendObservation<T>> obs, std::uint32_t camera = 0) {
        std::vector<std::pair<std::uint64_t, std::pair<T, T>>> f;
        f.reserve(obs.size());
        for (const auto& o : obs)
            if (o.camera_id == camera)
                f.emplace_back(o.feature_id, std::pair<T, T>{o.u, o.v});
        std::sort(f.begin(), f.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        frames_.push_back(std::move(f));
        while (frames_.size() > opt_.frames + 1)
            frames_.pop_front();
    }

    [[nodiscard]] Diagnostics<T> check() const {
        Diagnostics<T> d;
        if (gyro_.size() >= opt_.imu_samples) {
            d.rate_variation = rate_variation();
            d.imu_still = d.rate_variation <= opt_.max_rate_variation;
        }
        if (frames_.size() == opt_.frames + 1) {
            const auto [n, across] = median_displacement(frames_.front(), frames_.back());
            d.features = n;
            if (n >= opt_.min_features) {
                d.noise_px = track_noise();
                const T part = std::min(d.noise_px, across);  // the noise's share of the displacement
                d.disparity_px = math::lie::detail::sqrt_(across * across - part * part);
                d.vision_still = d.noise_px <= opt_.max_noise_px && d.disparity_px <= opt_.max_disparity_px;
            }
        }
        d.still = d.imu_still && d.vision_still;
        return d;
    }

    [[nodiscard]] const Options<T>& options() const noexcept {
        return opt_;
    }

    /// The mean angular rate over the IMU window: at rest, the gyro bias.
    [[nodiscard]] Vec3 mean_rate() const {
        Vec3 s{};
        for (const auto& g : gyro_)
            s = s + g;
        return gyro_.empty() ? s : s * (T{1} / static_cast<T>(gyro_.size()));
    }

private:
    using Frame = std::vector<std::pair<std::uint64_t, std::pair<T, T>>>;  ///< sorted by feature id

    [[nodiscard]] static T median(std::vector<T> x) {
        const auto mid = x.begin() + static_cast<std::ptrdiff_t>(x.size() / 2);
        std::nth_element(x.begin(), mid, x.end());
        return *mid;
    }

    /// How many features two frames share, and their median displacement (px),
    /// optionally about the component-wise median of all displacements.
    [[nodiscard]] static std::pair<std::size_t, T>
    median_displacement(const Frame& a, const Frame& b, bool about_common = false) {
        std::vector<T> du, dv;
        std::size_t i = 0, j = 0;
        while (i < a.size() && j < b.size()) {
            if (a[i].first < b[j].first) {
                ++i;
            } else if (b[j].first < a[i].first) {
                ++j;
            } else {
                du.push_back(b[j].second.first - a[i].second.first);
                dv.push_back(b[j].second.second - a[i].second.second);
                ++i;
                ++j;
            }
        }
        if (du.empty())
            return {0, T{0}};
        const T cu = about_common ? median(du) : T{0}, cv = about_common ? median(dv) : T{0};
        std::vector<T> disp(du.size());
        for (std::size_t k = 0; k < du.size(); ++k)
            disp[k] = math::lie::detail::sqrt_((du[k] - cu) * (du[k] - cu) + (dv[k] - cv) * (dv[k] - cv));
        const std::size_t count = disp.size();  // before the move: MSVC evaluates the braces out of order
        return {count, median(std::move(disp))};
    }

    /// The entries of `a` whose feature is also in `b`.
    [[nodiscard]] static Frame in_both(const Frame& a, const Frame& b) {
        Frame out;
        std::set_intersection(
            a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(out), [](const auto& x, const auto& y) {
                return x.first < y.first;
            });
        return out;
    }

    /// The smallest one-frame median displacement in the window, about the
    /// displacement all features share: that one is motion, not noise. The
    /// smallest, since a motion that has just begun is only in the last frames.
    /// Only over the features in the first and the last frame, whose displacement
    /// it is taken from; without enough of them it is 0, which subtracts nothing.
    [[nodiscard]] T track_noise() const {
        bool any = false;
        T least = T{0};
        const Frame ends = in_both(frames_.front(), frames_.back());
        for (std::size_t i = 1; i < frames_.size(); ++i) {
            const auto [n, step] = median_displacement(in_both(frames_[i - 1], ends), frames_[i], true);
            if (n >= opt_.min_features && (!any || step < least)) {
                least = step;
                any = true;
            }
        }
        return least;
    }

    /// The std (max over axes) of the means of consecutive blocks of
    /// `gyro_lowpass` samples: how much the rate varies below the low-pass.
    [[nodiscard]] T rate_variation() const {
        const std::size_t k = opt_.gyro_lowpass > 0 ? opt_.gyro_lowpass : 1;
        const std::size_t blocks = gyro_.size() / k;
        if (blocks < 2)
            return T{0};
        std::vector<Vec3> means(blocks);
        const std::size_t first = gyro_.size() - blocks * k;
        for (std::size_t b = 0; b < blocks; ++b) {
            Vec3 s{};
            for (std::size_t i = 0; i < k; ++i)
                s = s + gyro_[first + b * k + i];
            means[b] = s * (T{1} / static_cast<T>(k));
        }
        Vec3 m{};
        for (const auto& x : means)
            m = m + x;
        m = m * (T{1} / static_cast<T>(blocks));
        T worst = T{0};
        for (std::size_t c = 0; c < 3; ++c) {
            T v = T{0};
            for (const auto& x : means)
                v += (x[c] - m[c]) * (x[c] - m[c]);
            const T s = math::lie::detail::sqrt_(v / static_cast<T>(blocks));
            if (s > worst)
                worst = s;
        }
        return worst;
    }

    Options<T> opt_;
    std::deque<Vec3> gyro_;
    std::deque<std::vector<std::pair<std::uint64_t, std::pair<T, T>>>> frames_;
};

/// The v = 0 pseudo-measurement, posed in the body frame: h(x) = Rᵀv, r = −Rᵀv,
/// and each axis has variance σ². Returns the error-state correction.
///
/// At a true v = 0 it says the same as v = 0 in the world frame. Off it, at the
/// estimate's v̂ ≠ 0, the world-frame form is not invariant to turning the world
/// about gravity: along that unobservable direction (δθ = Rᵀẑ, δv = ẑ × v̂) its H
/// gives ẑ × v̂, not zero, so every update adds |ẑ × v̂|²/σ² of yaw information
/// that no sensor measured, and the filter turns on it. The body velocity does
/// not depend on yaw, so here H is zero there (the observability argument of Li &
/// Mourikis, IJRR 2013). With R = R̂·Exp(δθ): ∂h/∂δθ = [R̂ᵀv̂]×, ∂h/∂δv = R̂ᵀ, both
/// taken at the first estimate with FEJ, as propagation takes its own (#628).
template <math::Scalar T, class Cov>
std::vector<T> apply(State<T, Cov>& s, T velocity_sigma) {
    namespace ld = math::lie::detail;
    const std::size_t n = s.dim();
    const auto v = s.R.inverse() * s.v;
    const auto Rt = ld::transpose(s.lin_R().matrix());
    const auto hv = ld::hat(Rt * s.lin_v());
    DynMat<T> H(3, n);
    std::vector<T> r(3), R(3, velocity_sigma * velocity_sigma);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            H(i, State<T>::kTheta + j) = hv(i, j);
            H(i, State<T>::kVel + j) = Rt(i, j);
        }
        r[i] = -v[i];
    }
    return StateHelper<T>::ekf_update(s, H, std::span<const T>{r}, std::span<const T>{R});
}

/// At rest the true angular rate is zero, so the mean measured rate is the gyro
/// bias: H selects the gyro-bias block, r = ω̄ − b_g, variance σ² per axis.
template <math::Scalar T, class Cov>
std::vector<T> apply_gyro_bias(State<T, Cov>& s, const math::lie::detail::Vec<T, 3>& mean_rate, T sigma) {
    const std::size_t n = s.dim();
    DynMat<T> H(3, n);
    std::vector<T> r(3), R(3, sigma * sigma);
    for (std::size_t i = 0; i < 3; ++i) {
        H(i, State<T>::kBg + i) = T{1};
        r[i] = mean_rate[i] - s.bg[i];
    }
    return StateHelper<T>::ekf_update(s, H, std::span<const T>{r}, std::span<const T>{R});
}

}  // namespace branes::sdk::msckf::stages::s8_zero_velocity

#endif  // BRANES_SDK_MSCKF_STAGES_S8_ZERO_VELOCITY_HPP
