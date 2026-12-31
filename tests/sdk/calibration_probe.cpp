// S10 calibration probe (docs/pipeline/canonical-pipeline.md) — the leading
// #212 candidate: the filter treats camera↔IMU calibration as perfectly known.
//
// Locks two findings: (1) the analytic noise budget — a realistic ~1° extrinsic
// uncertainty induces a reprojection error larger than the filter's assumed
// pixel noise, an R-inflation of order the empirical R×4; (2) the end-to-end
// R-inflation sweep — with perfect calibration and clean sensors the synthetic
// backend is NOT over-confident (pose NEES < dof), so inflating R only adds
// pessimism. Before #537 the world's velocity step made it look over-confident
// (NEES ≈ 43, "reproducing" EuRoC MH_05); that reproduction was the defect.

#include <branes/sdk/eval/calibration_probe.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstdint>
#include <vector>

namespace {
namespace ev = branes::sdk::eval;
using T = double;
}  // namespace

TEST_CASE("S10 calibration noise budget: ~1deg extrinsic uncertainty ~ the empirical Rx4", "[sdk][s10][calibration]") {
    // 1° extrinsic, 10 mm translation, slow motion (small time-offset term).
    const auto b = ev::noise_budget<T>(/*ext_rot_deg=*/1.0,
                                       /*ext_trans_mm=*/10.0,
                                       /*time_offset_ms=*/0.0,
                                       /*px_per_ms=*/0.12,
                                       /*depth=*/5.0);
    // The calibration-induced reprojection error exceeds the assumed pixel noise…
    REQUIRE(b.total_calib_px > b.assumed_px);
    // …so the required measurement-noise inflation is of order the empirical R×4.
    REQUIRE(b.r_inflation_factor > 3.0);
    REQUIRE(b.r_inflation_factor < 6.0);

    // Monotone in the extrinsic uncertainty.
    const auto half = ev::noise_budget<T>(0.5, 10.0, 0.0, 0.12, 5.0);
    const auto two = ev::noise_budget<T>(2.0, 10.0, 0.0, 0.12, 5.0);
    REQUIRE(half.r_inflation_factor < b.r_inflation_factor);
    REQUIRE(two.r_inflation_factor > b.r_inflation_factor);
    // Translation sensitivity falls with depth (a near feature is more affected).
    REQUIRE(ev::noise_budget<T>(0.0, 10.0, 0.0, 0.0, 2.0).ext_trans_px >
            ev::noise_budget<T>(0.0, 10.0, 0.0, 0.0, 10.0).ext_trans_px);
}

TEST_CASE("S10 end-to-end: with perfect calibration and exact sensors the world is self-consistent",
          "[sdk][s10][calibration][slow]") {
    const auto sw = ev::r_inflation_sweep<T>();
    REQUIRE(sw.curve.size() >= 5);
    // With PERFECT calibration and EXACT sensors the pose NEES is below the
    // 6-DoF target (0.007 measured; 0.04 before the #609 seed prior) and the
    // pose tracks to centimetres. The
    // assumed R (4.6 px) is pessimistic against zero noise, so this checks the
    // world and the plumbing, not consistency under noise: that is the
    // matched-noise control below (#551).
    REQUIRE(sw.curve.front().r_scale == 1.0);
    REQUIRE(sw.curve.front().nees < 6.0);
    REQUIRE(sw.curve.front().ate < 0.05);
    // Inflating R never makes the filter over-confident. With exact sensors the
    // error grows with R about as fast as the covariance (NEES 0.007-0.009 from
    // R x1 to x64 since #609), so the NEES is flat, not falling: what holds at
    // every scale is that it stays under the dof.
    for (const auto& pt : sw.curve) {
        INFO("R x" << pt.r_scale << ": NEES " << pt.nees);
        REQUIRE(pt.nees < 6.0);
    }
    // …and no R-scale is needed to reach consistency.
    REQUIRE(sw.r_scale_for_consistency == 0.0);
    // The 1° calibration budget is a real fraction of that deficit (the R×4 part).
    REQUIRE(sw.budget_r_inflation_1deg > 3.0);
    REQUIRE(sw.budget_r_inflation_1deg < 6.0);
}

namespace {

struct Control {
    T rp, yaw, pos, ate, yaw_kept;  // medians over the seeds; yaw_kept = last / first yaw sigma
};

Control control(const branes::sdk::VioConfig& cfg, double coast_s = 0.4, T r_sigma_scale = 1.0) {
    std::vector<T> v[5];
    for (const std::uint32_t seed : {1u, 2u, 3u, 4u, 5u}) {
        const auto r = ev::matched_noise_control<T>(
            seed, 1.0, ev::SyntheticConfig<T>{}.onset_s, true, true, cfg, coast_s, r_sigma_scale);
        REQUIRE(r.frames > 100);
        const T x[5] = {r.nees_rp, r.nees_yaw, r.nees_pos, r.ate, r.yaw_sigma_last / r.yaw_sigma_first};
        for (std::size_t k = 0; k < 5; ++k)
            v[k].push_back(x[k]);
    }
    for (auto& x : v)
        std::sort(x.begin(), x.end());
    return {v[0][2], v[1][2], v[2][2], v[3][2], v[4][2]};
}

}  // namespace

// #551, #606: camera and IMU noise matched to what the filter assumes. Yaw is
// unobservable, so its sigma must not fall. Medians over seeds 1-8, targets
// (2, 1, 3):
//                          rp    yaw   pos   yaw sigma kept   ATE
//   MSCKF, no FEJ          2.0   5.2   0.5   0.13-0.43        0.070 m
//   MSCKF, FEJ             2.1   0.0   0.1   0.99             0.033 m
//   FEJ and S7             1.7   0.0   0.0   0.99             0.014 m
//   S7 without FEJ         4.5   717   0.3   0.01             0.052 m
// Those ran with R isotropic in undistorted coordinates. With R taken through
// the lens (noise_through_distortion, shipped) every ATE halves: seeds 1-5 give
// 0.045, 0.016 and 0.008 m for the first three rows.
TEST_CASE("S10 matched-noise control: FEJ keeps the yaw uncertainty and S7 adds accuracy",
          "[sdk][s10][calibration][fej][slow][nightly]") {
    branes::sdk::VioConfig shipped;
    auto msckf = shipped;
    msckf.max_slam_landmarks = 0;
    auto no_fej = msckf;
    no_fej.first_estimate_jacobians = false;

    const auto a = control(no_fej), b = control(msckf), c = control(shipped);
    INFO("no FEJ: rp " << a.rp << " yaw " << a.yaw << " kept " << a.yaw_kept << " ATE " << a.ate);
    INFO("FEJ:    rp " << b.rp << " yaw " << b.yaw << " kept " << b.yaw_kept << " ATE " << b.ate);
    INFO("+ S7:   rp " << c.rp << " yaw " << c.yaw << " kept " << c.yaw_kept << " ATE " << c.ate);
    CHECK(a.yaw_kept < 0.5);  // the leak
    CHECK(a.yaw > 1.0);
    for (const auto& r : {b, c}) {
        CHECK(r.yaw_kept > 0.9);
        CHECK(r.yaw < 1.5);
        CHECK(r.rp < 4.0);
        CHECK(r.pos < 3.0);
        CHECK(r.ate < 0.75 * a.ate);
    }
    CHECK(c.ate < b.ate);
}

// Landmarks that stay in the state gather the spurious yaw information of every
// frame, so S7 needs FEJ far more than the MSCKF update does: without it the yaw
// sigma fell to 1% and the yaw NEES was 717. The backend therefore creates no
// landmark then, and the run is the pure MSCKF's.
TEST_CASE("S10 matched-noise control: no S7 landmarks without FEJ", "[sdk][s10][calibration][fej][slow][nightly]") {
    branes::sdk::VioConfig cfg;
    cfg.first_estimate_jacobians = false;
    auto msckf = cfg;
    msckf.max_slam_landmarks = 0;
    REQUIRE(cfg.max_slam_landmarks > 0);
    const auto r = ev::matched_noise_control<T>(1, 1.0, ev::SyntheticConfig<T>{}.onset_s, true, true, cfg);
    const auto m = ev::matched_noise_control<T>(1, 1.0, ev::SyntheticConfig<T>{}.onset_s, true, true, msckf);
    CHECK(r.ate == m.ate);
    CHECK(r.yaw_sigma_last == m.yaw_sigma_last);
}

// S6: what an R that is too wide costs. The filter shipped with 0.01 normalized
// (4.6 px) against tracks of about 1 px, to survive the outliers S4 let through.
TEST_CASE("S10 matched-noise control: an R of 4.6 px against 1 px tracks costs accuracy",
          "[sdk][s10][calibration][slow][nightly]") {
    const branes::sdk::VioConfig cfg;
    const auto m = control(cfg), w = control(cfg, 0.4, 4.6);
    INFO("ATE matched " << m.ate << ", 4.6 px " << w.ate << "; yaw kept " << m.yaw_kept << ", " << w.yaw_kept);
    CHECK(w.ate > 1.1 * m.ate);
}

// S0/S6: the pixels carry isotropic noise and the lens bends it. With R isotropic
// in undistorted coordinates the true pixel sigma was not the best one: 4.6 px
// scored better than 1 px on 1 px tracks (0.009 against 0.014 m), which a filter
// told the truth must not do.
TEST_CASE("S10 matched-noise control: R that ignores the lens distortion costs accuracy",
          "[sdk][s10][calibration][noise][slow][nightly]") {
    const branes::sdk::VioConfig cfg;
    auto isotropic = cfg;
    isotropic.noise_through_distortion = false;
    const auto lens = control(cfg), iso = control(isotropic);
    INFO("ATE through the lens " << lens.ate << ", isotropic " << iso.ate);
    CHECK(iso.ate > 1.3 * lens.ate);
}

// The known limit of FEJ: after 1.5 s without an image the first corrections are
// tenths of a radian and the first estimates are a bad place to linearize.
// Pinned so that an improvement shows.
TEST_CASE("S10 matched-noise control: a long coast before the first image is not covered",
          "[sdk][s10][calibration][fej][slow][nightly]") {
    const branes::sdk::VioConfig cfg;
    const auto coast = control(cfg, 1.5), held = control(cfg);
    INFO("ATE " << coast.ate << " against " << held.ate << ", rp NEES " << coast.rp);
    CHECK(coast.ate > 3.0 * held.ate);
    CHECK(coast.rp > 5.0);
}
