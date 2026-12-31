// S8 at rest under track noise. A still image does not hold a single camera's
// velocity: features infinitely far away explain it at any speed. Only the
// zero-velocity update does, so it must recognize a rest through the noise of
// the tracks.

#include <branes/math/cameras/pinhole_radtan.hpp>
#include <branes/sdk/msckf_backend.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

namespace {

using T = double;
using Backend = branes::sdk::MsckfBackend<T>;
using Obs = branes::sdk::FrontendObservation<T>;

struct Rest {
    T speed = 0;           ///< largest |v| over the last second
    std::size_t held = 0;  ///< frames S8 held
    bool initialized = false;
};

// Ten seconds on the ground: a level IMU with an accelerometer bias of
// 0.05 m/s^2 across gravity, and 80 features seen with `noise_px` of noise.
Rest at_rest(const branes::sdk::VioConfig& cfg, T noise_px) {
    Backend::CameraCalibration cal;
    cal.intrinsics = Backend::Camera(458.654, 457.296, 367.215, 248.375, -0.28340811, 0.07395907, 0.00019359, 1.76e-5);
    Backend b(std::vector<Backend::CameraCalibration>{cal});
    b.initialize(cfg);

    std::mt19937 rng(5);
    const auto gauss = [&rng] {
        const auto u = [&rng] { return (static_cast<T>(rng()) + 0.5) / 4294967296.0; };
        const T r = std::sqrt(-2.0 * std::log(u()));
        return r * std::cos(6.283185307179586 * u());
    };
    const T dt = 0.005, sg = cfg.gyro_noise_density / std::sqrt(dt), sa = cfg.accel_noise_density / std::sqrt(dt);

    Rest out;
    for (int k = 0; k <= 2000; ++k) {
        const T t = dt * k;
        branes::sdk::ImuMeasurement<T> m;
        m.timestamp_s = t;
        for (std::size_t a = 0; a < 3; ++a) {
            m.angular_velocity[a] = sg * gauss();
            m.linear_acceleration[a] = sa * gauss() + (a == 0 ? 0.05 : a == 2 ? cfg.gravity_magnitude : 0.0);
        }
        b.process_imu(m);
        if (k % 10 != 0)
            continue;
        // Each track lives 2 s, staggered, so some end at every frame.
        std::vector<Obs> obs;
        for (std::uint64_t i = 0; i < 80; ++i) {
            const auto age = static_cast<std::uint64_t>(k / 10) + i;
            Obs o;
            o.feature_id = 1000 * (age / 40) + i;
            o.u = 80.0 + 60.0 * static_cast<T>(i % 10) + noise_px * gauss();
            o.v = 60.0 + 50.0 * static_cast<T>(i / 10) + noise_px * gauss();
            obs.push_back(o);
        }
        b.process_camera(t, std::span<const Obs>{obs});
        if (b.initialized() && t > 9.0) {
            const auto& v = b.state().v;
            const T speed = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            REQUIRE(std::isfinite(speed));  // std::max would drop a NaN
            out.speed = std::max(out.speed, speed);
        }
    }
    out.initialized = b.initialized();
    out.held = b.zero_velocity_frames();
    return out;
}

}  // namespace

TEST_CASE("S8 at rest: track noise does not hide the rest", "[sdk][s8][rest]") {
    // S8 compared the displacement over 0.25 s with 1 px and took the noise for
    // motion: at 1 px of noise it never fired and |v| reached 0.72 m/s in 10 s.
    const branes::sdk::VioConfig cfg;
    for (const T px : {0.3, 1.0}) {
        const Rest r = at_rest(cfg, px);
        INFO(px << " px: |v| " << r.speed << ", S8 held " << r.held << " frames");
        REQUIRE(r.initialized);
        CHECK(r.held > 100);
        CHECK(r.speed < 0.02);
    }
}

TEST_CASE("S8 at rest: without it nothing holds the velocity", "[sdk][s8][rest]") {
    branes::sdk::VioConfig cfg;
    cfg.zero_velocity_update = false;
    const Rest r = at_rest(cfg, 1.0);
    INFO("|v| " << r.speed);
    REQUIRE(r.initialized);
    CHECK(r.held == 0);
    CHECK(r.speed > 0.1);
}

TEST_CASE("S8 detector: noise is not motion and slow motion is not noise", "[sdk][s8][rest]") {
    namespace s8 = branes::sdk::msckf::stages::s8_zero_velocity;
    std::mt19937 rng(3);
    std::uniform_real_distribution<T> jitter(-1.7, 1.7);  // sigma 1 px
    const auto verdict = [&](T px_per_frame) {
        s8::Detector<T> d;
        for (int k = 0; k < 50; ++k)
            d.push_imu({});
        for (int f = 0; f <= 5; ++f) {
            std::vector<Obs> obs(150);
            for (std::size_t i = 0; i < obs.size(); ++i) {
                obs[i].feature_id = i;
                obs[i].u = 100.0 + px_per_frame * f + jitter(rng);
                obs[i].v = 100.0 + jitter(rng);
            }
            d.push_frame(std::span<const Obs>{obs});
        }
        return d.check();
    };
    const auto rest = verdict(0.0), slow = verdict(0.6);  // 3 px over the 0.25 s
    INFO("rest " << rest.disparity_px << " (noise " << rest.noise_px << "), slow " << slow.disparity_px);
    CHECK(rest.still);
    CHECK_FALSE(slow.still);
    CHECK(slow.disparity_px > 2.0);
}
