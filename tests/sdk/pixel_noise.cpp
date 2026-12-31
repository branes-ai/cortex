// S6: the measurement noise through the lens. Pixel noise is isotropic in the
// image; undoing the lens distortion is not an isometry, so in the normalized
// coordinates the filter works in it is not. These tests size the mismatch on
// EuRoC's cam0 and check that the update accounts for it.

#include <branes/math/cameras/pinhole_radtan.hpp>
#include <branes/sdk/msckf.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace {

namespace ms = branes::sdk::msckf;
using T = double;
using Vec2 = ms::CameraUpdater<T>::Vec2;
using Vec3 = ms::CameraUpdater<T>::Vec3;

// EuRoC cam0, from its published calibration.
branes::math::cameras::PinholeRadtanCamera<T> euroc_cam0() {
    return {458.654, 457.296, 367.215, 248.375, -0.28340811, 0.07395907, 0.00019359, 1.76187114e-05};
}

// Box-Muller on raw mt19937: the same draws on every standard library.
struct Gauss {
    std::mt19937 rng{11};
    T operator()() {
        const auto u = [this] { return (static_cast<T>(rng()) + 0.5) / 4294967296.0; };
        const T r = std::sqrt(-2.0 * std::log(u()));
        return r * std::cos(6.283185307179586 * u());
    }
};

Vec2 normalized(const branes::math::cameras::PinholeRadtanCamera<T>& cam, T u, T v) {
    const auto b = cam.unproject({u, v});
    return {{b[0] / b[2], b[1] / b[2]}};
}

// σ along the two principal axes of 1 px of noise at pixel (u, v), in units of
// 1/fx, before and after whitening.
struct Spread {
    T max_raw, min_raw, max_white, min_white;
};
Spread spread_at(T u, T v) {
    const auto cam = euroc_cam0();
    const ms::PixelNoise<T> model{cam.radtan(), cam.fy() / cam.fx()};
    const Vec2 c = normalized(cam, u, v);
    const auto W = model.whitener(c);
    Gauss g;
    std::array<T, 3> raw{}, white{};
    constexpr int n = 40000;
    for (int i = 0; i < n; ++i) {
        const Vec2 q = normalized(cam, u + 0.5 * g(), v + 0.5 * g());
        const T x = 2.0 * cam.fx() * (q[0] - c[0]), y = 2.0 * cam.fx() * (q[1] - c[1]);
        const T a = W[0] * x + W[1] * y, b = W[2] * x + W[3] * y;
        raw = {raw[0] + x * x / n, raw[1] + x * y / n, raw[2] + y * y / n};
        white = {white[0] + a * a / n, white[1] + a * b / n, white[2] + b * b / n};
    }
    const auto axes = [](const std::array<T, 3>& s) {
        const T m = 0.5 * (s[0] + s[2]), d = std::hypot(0.5 * (s[0] - s[2]), s[1]);
        return std::array<T, 2>{std::sqrt(m + d), std::sqrt(m - d)};
    };
    const auto r = axes(raw), w = axes(white);
    return {r[0], r[1], w[0], w[1]};
}

// Mean NIS per dof of two-view-plus tracks whose pixels carry exactly the noise
// the filter is told (1 px), seen from known poses. Points are placed so that
// the image radius stays within [r_min, r_max] px of the principal point.
T nis_per_dof(T r_min, T r_max, bool lens_model) {
    const auto cam = euroc_cam0();
    ms::CameraUpdaterOptions<T> opt;
    opt.normalized_sigma = 1.0 / cam.fx();
    if (lens_model)
        opt.pixel_noise.push_back({cam.radtan(), cam.fy() / cam.fx()});
    const ms::CameraUpdater<T> up(std::vector<ms::CameraExtrinsics<T>>(1), opt);

    ms::State<T> s(1e-5);  // the poses are known: S is the measurement noise
    for (int i = 0; i < 6; ++i) {
        s.p = Vec3{{0.02 * i, 0.0, 0.0}};
        ms::StateHelper<T>::augment_clone(s);
    }
    Gauss g;
    T sum = 0;
    std::size_t dof = 0;
    for (int k = 0; k < 600; ++k) {
        const T phi = 6.283185307179586 * k / 600.0;
        const T rad = r_min + (r_max - r_min) * ((k * 7) % 600) / 600.0;
        const Vec2 q = normalized(cam, cam.cx() + rad * std::cos(phi), cam.cy() + rad * std::sin(phi));
        const Vec3 f{{5.0 * q[0], 5.0 * q[1], 5.0}};
        ms::FeatureTrack<T> tr;
        for (std::size_t c = 0; c < s.clones.size(); ++c) {
            const Vec3 y = f - s.clones[c].p;
            const auto uv = cam.project({y[0], y[1], y[2]});
            tr.observations.push_back({c, 0, normalized(cam, uv[0] + g(), uv[1] + g())});
        }
        Vec3 p_f;
        ms::MeasurementSystem<T> sys;
        ms::ProjectedMeasurement<T> pm;
        REQUIRE(up.triangulate(s, tr.observations, p_f));
        REQUIRE(up.measurement_system(s, tr.observations, p_f, sys));
        REQUIRE(up.nullspace_project(sys, pm));
        const auto d = up.gate(s, pm, true);
        REQUIRE(d.nis.valid);
        sum += d.nis.value;
        dof += d.nis.dof;
    }
    return sum / static_cast<T>(dof);
}

}  // namespace

TEST_CASE("S6 noise: undistorting stretches one pixel of noise near the edge", "[sdk][s6][noise]") {
    const auto cam = euroc_cam0();
    const auto center = spread_at(cam.cx(), cam.cy());
    CHECK(std::abs(center.max_raw - 1.0) < 0.03);
    CHECK(std::abs(center.min_raw - 1.0) < 0.03);
    // 350 px from the principal point, along x: 1.9 px-equivalents radially,
    // 1.2 across, where the filter assumed 1.
    const auto edge = spread_at(cam.cx() - 350.0, cam.cy());
    INFO("edge sigma " << edge.max_raw << " x " << edge.min_raw);
    CHECK(edge.max_raw > 1.8);
    CHECK(edge.max_raw < 2.0);
    CHECK(edge.min_raw > 1.15);
    CHECK(edge.min_raw < 1.35);
    // The whitened noise is 1 px in every direction at both places.
    for (const auto& s : {center, edge}) {
        CHECK(std::abs(s.max_white - 1.0) < 0.03);
        CHECK(std::abs(s.min_white - 1.0) < 0.03);
    }
}

TEST_CASE("S6 noise: the innovation is consistent across the image only with the lens model", "[sdk][s6][noise]") {
    // NIS per dof, target 1, on tracks with exactly the noise the filter is told.
    const T center_iso = nis_per_dof(0.0, 100.0, false), edge_iso = nis_per_dof(200.0, 235.0, false);
    const T center_lens = nis_per_dof(0.0, 100.0, true), edge_lens = nis_per_dof(200.0, 235.0, true);
    INFO("isotropic: center " << center_iso << " edge " << edge_iso << "; lens: center " << center_lens << " edge "
                              << edge_lens);
    CHECK(std::abs(center_iso - 1.0) < 0.1);
    CHECK(edge_iso > 1.25);  // the edge tracks look too noisy: they were over-trusted
    CHECK(std::abs(center_lens - 1.0) < 0.06);
    CHECK(std::abs(edge_lens - 1.0) < 0.06);
}

TEST_CASE("S6 noise: weighting an observation keeps the unobservable directions", "[sdk][s6][noise]") {
    // Row scaling cannot create information along the null space: translating
    // the clones and the feature together stays invisible.
    const auto cam = euroc_cam0();
    ms::CameraUpdaterOptions<T> opt;
    opt.pixel_noise.push_back({cam.radtan(), cam.fy() / cam.fx()});
    const ms::CameraUpdater<T> up(std::vector<ms::CameraExtrinsics<T>>(1), opt);
    ms::State<T> s(0.1);
    std::vector<ms::CameraObservation<T>> obs;
    const Vec3 f{{1.5, -0.8, 3.0}};
    for (std::size_t i = 0; i < 4; ++i) {
        s.p = Vec3{{0.2 * static_cast<T>(i), 0.05 * static_cast<T>(i), 0.0}};
        ms::StateHelper<T>::augment_clone(s);
        const Vec3 y = f - s.p;
        obs.push_back({i, 0, {{y[0] / y[2], y[1] / y[2]}}});
    }
    ms::MeasurementSystem<T> sys;
    REQUIRE(up.measurement_system(s, obs, f, sys));
    for (std::size_t row = 0; row < sys.rows; ++row)
        for (std::size_t b = 0; b < 3; ++b) {
            T x = sys.Hf[row * 3 + b];
            for (std::size_t c = 0; c < s.clones.size(); ++c)
                x += sys.Hx[row * sys.cols + s.clone_offset(c) + 3 + b];
            REQUIRE(std::abs(x) < 1e-12);
        }
}

TEST_CASE("S6 noise: the calibration term is whitened together with the pixel noise", "[sdk][s6][noise]") {
    // Total noise in normalized coordinates: C = sigma^2 (W^T W)^-1 + c^2 I. The
    // rows must come out with covariance (sigma^2 + c^2) I, the R of the update.
    const auto cam = euroc_cam0();
    const ms::PixelNoise<T> model{cam.radtan(), cam.fy() / cam.fx()};
    ms::CameraUpdaterOptions<T> opt;
    opt.normalized_sigma = 1.0 / cam.fx();
    opt.calib_rot_sigma = 3.0 / cam.fx();
    const std::vector<ms::CameraExtrinsics<T>> ext(1);
    const ms::CameraUpdater<T> plain(ext, opt);
    opt.pixel_noise.push_back(model);
    const ms::CameraUpdater<T> lens(ext, opt);

    ms::State<T> s(1e-5);
    for (int i = 0; i < 2; ++i) {
        s.p = Vec3{{0.02 * i, 0.0, 0.0}};
        ms::StateHelper<T>::augment_clone(s);
    }
    const Vec2 q = normalized(cam, cam.cx() - 330.0, cam.cy() + 100.0);
    const Vec3 f{{5.0 * q[0], 5.0 * q[1], 5.0}};
    const std::vector<ms::CameraObservation<T>> obs{{0, 0, q}, {1, 0, {{q[0] - 0.004, q[1]}}}};
    ms::MeasurementSystem<T> raw, white;
    REQUIRE(plain.measurement_system(s, obs, f, raw));
    REQUIRE(lens.measurement_system(s, obs, f, white));
    // V, the scaling applied to the first observation: white = V raw.
    const T a = raw.Hf[0], b = raw.Hf[1], c = raw.Hf[3], d = raw.Hf[4], det = a * d - b * c;
    std::array<T, 4> V{};
    for (std::size_t i = 0; i < 2; ++i) {
        const T x = white.Hf[3 * i], y = white.Hf[3 * i + 1];
        V[2 * i] = (x * d - y * c) / det;
        V[2 * i + 1] = (y * a - x * b) / det;
    }
    const auto W = model.whitener(q);
    const T s2 = opt.normalized_sigma * opt.normalized_sigma, c2 = opt.calib_rot_sigma * opt.calib_rot_sigma;
    const T g00 = W[0] * W[0] + W[2] * W[2], g01 = W[0] * W[1] + W[2] * W[3], g11 = W[1] * W[1] + W[3] * W[3];
    const T gd = g00 * g11 - g01 * g01;
    const T c00 = s2 * g11 / gd + c2, c01 = -s2 * g01 / gd, c11 = s2 * g00 / gd + c2;
    const auto cov = [&](std::size_t i, std::size_t j) {
        return (V[2 * i] * (c00 * V[2 * j] + c01 * V[2 * j + 1]) +
                V[2 * i + 1] * (c01 * V[2 * j] + c11 * V[2 * j + 1])) /
               (s2 + c2);
    };
    CHECK(std::abs(cov(0, 0) - 1.0) < 1e-9);
    CHECK(std::abs(cov(1, 1) - 1.0) < 1e-9);
    CHECK(std::abs(cov(0, 1)) < 1e-9);
}
