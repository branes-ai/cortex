// The front end's score against ground truth (tools/track_error.hpp): it must
// read back the pixel noise it was given, and count the tracks that slipped.

#include <branes/tools/euroc_cam0.hpp>
#include <branes/tools/track_error.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

namespace {

namespace bt = branes::tools;
using Vec3 = branes::math::lie::detail::Vec<double, 3>;
using SE3 = branes::math::lie::SE3<double>;
using Obs = branes::sdk::FrontendObservation<double>;

constexpr std::size_t kFrames = 23;
constexpr double kDt = 0.05;

// The camera slides sideways past points 4 to 8 m away. Every `slip_every`-th
// track jumps `slip_px` halfway through each span (0 = none do).
bt::TrackErrorSummary score(double noise_px, std::size_t slip_every, double slip_px) {
    const auto cam0 = bt::euroc_cam0<double>();
    const SE3 T_ic(cam0.R_imu_cam, cam0.p_imu_cam);
    const SE3 T_ci = T_ic.inverse();
    std::vector<branes::sdk::eval::StampedPose<double>> gt;
    for (std::size_t i = 0; i <= 10 * kFrames; ++i) {
        const double t = 0.1 * kDt * static_cast<double>(i);
        // World = the first camera frame, moved along its x axis at 1 m/s.
        gt.push_back({t, SE3(branes::math::lie::SO3<double>{}, Vec3{{t, 0.0, 0.0}}) * T_ci});
    }
    bt::TrackErrorMeter meter(gt, cam0.intrinsics, T_ic);

    std::mt19937 rng(7);
    std::normal_distribution<double> noise(0.0, 1.0);
    std::uniform_real_distribution<double> x(-1.0, 2.0), y(-1.0, 1.0), z(4.0, 8.0);
    std::vector<Vec3> points;
    for (std::size_t k = 0; k < 200; ++k)
        points.push_back({{x(rng), y(rng), z(rng)}});
    for (std::size_t f = 0; f < kFrames; ++f) {
        const double t = kDt * static_cast<double>(f);
        std::vector<Obs> obs;
        for (std::size_t k = 0; k < points.size(); ++k) {
            const Vec3 q = points[k] - Vec3{{t, 0.0, 0.0}};
            const auto uv = cam0.intrinsics.project({q[0], q[1], q[2]});
            Obs o;
            o.feature_id = k;
            o.u = uv[0] + noise_px * noise(rng);
            o.v = uv[1] + noise_px * noise(rng);
            if (slip_every != 0 && k % slip_every == 0 && f % 11 >= 6)
                o.v += slip_px;
            obs.push_back(o);
        }
        meter.add(t, std::span<const Obs>{obs});
    }
    return meter.finish();
}

}  // namespace

TEST_CASE("track error meter: reads back the pixel noise of correct tracks", "[tools][s4]") {
    for (const double px : {0.5, 1.0}) {
        const auto s = score(px, 0, 0.0);
        INFO("noise " << px << " px, inlier rms " << s.inlier_rms_px);
        REQUIRE(s.tracks >= 400);  // two full spans per point
        REQUIRE(s.failed == 0);
        REQUIRE(s.outlier_share == 0.0);
        REQUIRE(std::abs(s.inlier_rms_px / px - 1.0) < 0.05);
    }
}

TEST_CASE("track error meter: counts the tracks that slipped", "[tools][s4]") {
    // Every fourth track slides 12 px across the motion, which no point explains.
    const auto s = score(0.5, 4, 12.0);
    INFO("outlier share " << s.outlier_share << ", inlier rms " << s.inlier_rms_px);
    REQUIRE(std::abs(s.outlier_share - 0.25) < 0.02);
    REQUIRE(std::abs(s.inlier_rms_px / 0.5 - 1.0) < 0.05);
}
