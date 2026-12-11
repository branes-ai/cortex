// R-IEKF S6 stage bench: invariant camera update (issue #612, epic #444).
//
// Locks three invariants of the R-IEKF msckf_update stage:
//   (1) H matches finite differences of the world-frame retraction;
//   (2) the marginalized H annihilates the 4-DoF gauge (global yaw + 3 translations);
//   (3) P⁺ ⪯ P⁻: the update does not inflate the covariance.

#include <branes/tools/bench/s6_riekf_update_bench.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

namespace {
namespace bn = branes::tools::bench;
using B = bn::S6RiekfUpdateBench;
}  // namespace

TEST_CASE("S6 R-IEKF: every built-in fixture passes all invariants", "[tools][bench][s6][riekf]") {
    for (const auto& nf : B::builtin_fixtures()) {
        const auto in = B::decode_input<double>(nf.fixture.input);
        const auto out = B::run<double>(in, bn::kShipped);
        const auto rs = B::invariants<double>(in, out, nf.fixture);
        for (const auto& res : rs) {
            INFO(nf.name << " / " << res.name << " = " << res.value);
            REQUIRE(res.pass);
        }
    }
}

TEST_CASE("S6 R-IEKF: H annihilates the 4-DoF gauge at the synthetic scene",
          "[tools][bench][s6][riekf][observability]") {
    const auto sc = B::make_scene();
    B::Input<double> in;
    in.clones = sc.clones;
    in.p_f = sc.feats[0];
    in.obs = B::track(sc.clones, sc.feats[0]);
    in.sigma = 0.01;
    const auto out = B::run<double>(in, bn::kShipped);
    REQUIRE(out.applied);
    const auto rs = B::invariants<double>(in, out, {});
    const auto it =
        std::find_if(rs.begin(), rs.end(), [](const auto& r) { return r.name == "jacobian.annihilates_gauge"; });
    REQUIRE(it != rs.end());
    INFO("gauge leak = " << it->value);
    REQUIRE(it->pass);
}

TEST_CASE("S6 R-IEKF: degenerate track (1 obs) is rejected -- clones unchanged", "[tools][bench][s6][riekf][reject]") {
    using B = branes::tools::bench::S6RiekfUpdateBench;
    B::Input<double> in;
    // 3 identity clones
    for (int c = 0; c < 3; ++c) {
        branes::sdk::msckf::InvariantClone<double> cl;
        cl.p = branes::math::lie::detail::Vec<double, 3>{{0.5 * c, 0.0, 0.0}};
        in.clones.push_back(cl);
    }
    in.p_f = branes::math::lie::detail::Vec<double, 3>{{0.0, 0.0, 3.0}};
    in.sigma = 0.01;
    // only 1 observation — invariant_update returns false immediately
    in.obs = {{0, 0, branes::math::lie::detail::Vec<double, 2>{{0.0, 0.0}}}};

    const auto clones_before = in.clones;
    const auto out = B::run<double>(in, branes::tools::bench::kShipped);

    REQUIRE_FALSE(out.applied);
    REQUIRE(out.clones_after.size() == clones_before.size());
    for (std::size_t i = 0; i < clones_before.size(); ++i) {
        const auto qb = clones_before[i].R.quaternion();
        const auto qa = out.clones_after[i].R.quaternion();
        for (int k = 0; k < 4; ++k)
            REQUIRE(qb[k] == qa[k]);
        for (int k = 0; k < 3; ++k)
            REQUIRE(clones_before[i].p[k] == out.clones_after[i].p[k]);
    }
}

TEST_CASE("S6 R-IEKF: every built-in fixture passes all invariants (float)", "[tools][bench][s6][riekf][float]") {
    for (const auto& nf : B::builtin_fixtures()) {
        const auto in = B::decode_input<float>(nf.fixture.input);
        const auto out = B::run<float>(in, bn::kShipped);
        const auto rs = B::invariants<float>(in, out, nf.fixture);
        for (const auto& res : rs) {
            INFO(nf.name << " / " << res.name << " = " << res.value);
            REQUIRE(res.pass);
        }
    }
}

namespace {
template <typename T>
void check_update_reduces_residual() {
    namespace ms2 = branes::sdk::msckf;
    const auto sc = B::make_scene();
    B::Input<double> ind;
    ind.clones = sc.clones;
    ind.p_f = sc.feats[0];
    ind.sigma = 0.01;
    ind.obs = B::track(sc.clones, sc.feats[0]);  // exact observations from the true poses
    ind.clones[1].p[1] += 0.05;                  // perturb one clone; a feature shift cannot absorb this
    const auto in = B::decode_input<T>(B::encode_input(ind));

    auto res_norm = [&](const auto& cl) {
        const auto M = ms2::build_invariant_measurement<T>(cl, in.obs, in.p_f);
        REQUIRE(M.ok);
        double s = 0.0;
        for (const auto v : M.r)
            s += static_cast<double>(v) * static_cast<double>(v);
        return s;
    };
    const double before = res_norm(in.clones);
    const auto out = B::run<T>(in, bn::kShipped);
    REQUIRE(out.applied);
    const double after = res_norm(out.clones_after);
    INFO("residual^2 before = " << before << ", after = " << after);
    REQUIRE(after < before);
}
}  // namespace

TEST_CASE("S6 R-IEKF: update reduces reprojection residual (double)", "[tools][bench][s6][riekf][retraction]") {
    check_update_reduces_residual<double>();
}

TEST_CASE("S6 R-IEKF: update reduces reprojection residual (float)", "[tools][bench][s6][riekf][retraction][float]") {
    check_update_reduces_residual<float>();
}

TEST_CASE("S6 R-IEKF: Jacobian FD check tolerates large observation offsets", "[tools][bench][s6][riekf][fd]") {
    const auto sc = B::make_scene();
    B::Input<double> in;
    in.clones = sc.clones;
    in.p_f = sc.feats[0];
    in.sigma = 0.01;
    in.obs = B::track(sc.clones, sc.feats[0]);
    for (auto& o : in.obs)
        o.xy[0] += 1e9;  // large residual magnitude stresses cancellation in r+ - r-

    const auto out = B::run<double>(in, bn::kShipped);
    REQUIRE(out.applied);
    const auto rs = B::invariants<double>(in, out, B::known_answer());
    bool found = false;
    for (const auto& res : rs) {
        if (res.name == "jacobian.matches_finite_diff") {
            found = true;
            INFO("excess = " << res.value);
            REQUIRE(res.pass);
        }
    }
    REQUIRE(found);
}

TEST_CASE("S6 R-IEKF: known-answer fixture covariance trace strictly contracts", "[tools][bench][s6][riekf][strict]") {
    // Strict-contraction check for the known_answer fixture only.
    // The generic invariants() uses Bound::Report for the trace ratio so the
    // float boundary test can accept a one-ULP increase. Here we verify that
    // the known-answer fixture (exact observations, sigma=0.01) produces a
    // posterior with strictly smaller trace than the prior.
    const auto fixtures = B::builtin_fixtures();
    const auto it = std::find_if(
        fixtures.begin(), fixtures.end(), [](const auto& nf) { return nf.name == "known_answer_identity_clones"; });
    REQUIRE(it != fixtures.end());
    const auto in = B::decode_input<double>(it->fixture.input);
    const auto out = B::run<double>(in, bn::kShipped);
    REQUIRE(out.applied);
    const std::size_t n = out.clones_after.size() * 6;
    double tp = 0.0, tq = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        tp += 0.25;
        tq += out.cov_after[i * n + i];
    }
    INFO("trace prior = " << tp << " trace after = " << tq);
    REQUIRE(tq < tp);
}
