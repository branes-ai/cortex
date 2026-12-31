// First-estimates Jacobians (S2, S3, S6; issue #606).
//
// Global position and yaw are unobservable to a monocular VIO, so the stacked
// H Phi of a run must annihilate their directions N. Jacobians taken at the
// current mean do not: every update moves the mean, N moves with it, and the
// filter gains yaw information no camera supplied. These cases measure that
// defect with the flag off and check that it is roundoff with it on.

#include <branes/sdk/msckf.hpp>
#include <branes/sdk/msckf/stages.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace {

namespace ms = branes::sdk::msckf;
namespace st = branes::sdk::msckf::stages;
using T = double;
using St = ms::State<T>;
using Vec3 = St::Vec3;
using SO3 = St::SO3;

/// N at the values the Jacobians are taken at: 3 translations, then yaw.
ms::DynMat<T> basis(const St& s) {
    ms::DynMat<T> N(s.dim(), 4);
    const auto pose = [&](std::size_t th, std::size_t pos, const SO3& R, const Vec3& p) {
        const Vec3 u = R.inverse() * Vec3{{0.0, 0.0, 1.0}};
        for (std::size_t i = 0; i < 3; ++i) {
            N(pos + i, i) = 1.0;
            N(th + i, 3) = u[i];
        }
        N(pos, 3) = -p[1];
        N(pos + 1, 3) = p[0];
    };
    const Vec3 v = s.lin_v();
    pose(St::kTheta, St::kPos, s.lin_R(), s.lin_p());
    N(St::kVel, 3) = -v[1];
    N(St::kVel + 1, 3) = v[0];
    for (std::size_t c = 0; c < s.clones.size(); ++c)
        pose(s.clone_offset(c), s.clone_offset(c) + 3, s.clones[c].lin_R(), s.clones[c].lin_p());
    return N;
}

T max_abs(const ms::DynMat<T>& m) {
    T x = 0;
    for (const T v : m.d) {
        if (!std::isfinite(v))  // std::max would drop a NaN
            return std::numeric_limits<T>::infinity();
        x = std::max(x, std::abs(v));
    }
    return x;
}

const Vec3 kGyro{{0.05, -0.02, 0.4}};
const Vec3 kAccel{{0.6, 0.3, 9.9}};

/// Move the mean the way an update does; first estimates must not follow.
void shift_mean(St& s, T size) {
    std::vector<T> dx(s.dim());
    for (std::size_t i = 0; i < dx.size(); ++i)
        dx[i] = size * (i % 2 == 0 ? 1.0 : -0.7);
    s.R = s.R * SO3::exp({{dx[0], dx[1], dx[2]}});
    for (std::size_t i = 0; i < 3; ++i) {
        s.p[i] += dx[St::kPos + i];
        s.v[i] += dx[St::kVel + i];
    }
    for (std::size_t c = 0; c < s.clones.size(); ++c) {
        const std::size_t o = s.clone_offset(c);
        s.clones[c].R = s.clones[c].R * SO3::exp({{dx[o], dx[o + 1], dx[o + 2]}});
        for (std::size_t i = 0; i < 3; ++i)
            s.clones[c].p[i] += dx[o + 3 + i];
    }
}

St window(bool fej, std::size_t clones, T shift) {
    St s(0.1);
    s.fej = fej;
    s.v = {{0.5, 0.1, 0.0}};
    const ms::Propagator<T> prop;
    for (std::size_t c = 0; c < clones; ++c) {
        for (int k = 0; k < 20; ++k)
            (void)st::s2_propagation::apply(s, prop, kGyro, kAccel, 0.005);
        if (shift != 0.0)
            shift_mean(s, shift);
        (void)st::s3_augmentation::apply(s, s.timestamp);
    }
    return s;
}

/// |Phi N_k - N_{k+1}| over one step taken after the mean moved by `shift`.
T transition_defect(bool fej, T shift) {
    St s = window(fej, 2, 0.0);
    const auto N0 = basis(s);
    shift_mean(s, shift);
    const ms::Propagator<T> prop;
    const St before = s;
    (void)st::s2_propagation::apply(s, prop, kGyro, kAccel, 0.005);
    const auto F = prop.transition(before, kGyro, kAccel, 0.005).F;
    auto d = ms::mul(F, N0);
    const auto N1 = basis(s);
    for (std::size_t i = 0; i < d.d.size(); ++i)
        d.d[i] -= N1.d[i];
    return max_abs(d);
}

}  // namespace

TEST_CASE("FEJ: the transition carries the unobservable basis across an update", "[sdk][msckf][fej]") {
    // Off, the defect is the size of the update's motion of the mean.
    REQUIRE(transition_defect(false, 0.0) < 1e-9);
    REQUIRE(transition_defect(false, 0.01) > 1e-3);
    REQUIRE(transition_defect(true, 0.0) < 1e-9);
    REQUIRE(transition_defect(true, 0.01) < 1e-9);
}

TEST_CASE("FEJ: without an update the transition is the exact Jacobian's", "[sdk][msckf][fej]") {
    const ms::Propagator<T> prop;
    const auto a = prop.transition(window(false, 1, 0.0), kGyro, kAccel, 0.005).F;
    const auto b = prop.transition(window(true, 1, 0.0), kGyro, kAccel, 0.005).F;
    REQUIRE(a.d.size() == b.d.size());
    for (std::size_t i = 0; i < a.d.size(); ++i)
        REQUIRE(std::abs(a.d[i] - b.d[i]) < 1e-9);
}

TEST_CASE("FEJ: the projected measurement annihilates the first-estimate basis", "[sdk][msckf][fej]") {
    const ms::CameraUpdater<T> up(std::vector<ms::CameraExtrinsics<T>>(1));
    const Vec3 f{{0.4, 0.2, 5.0}};
    for (const bool fej : {false, true}) {
        const St s = window(fej, 5, 0.01);
        std::vector<ms::CameraObservation<T>> obs;
        for (std::size_t c = 0; c < s.clones.size(); ++c) {
            const Vec3 y = s.clones[c].R.inverse() * (f - s.clones[c].p);
            obs.push_back({c, 0, {{y[0] / y[2], y[1] / y[2]}}});
        }
        ms::MeasurementSystem<T> sys;
        REQUIRE(up.measurement_system(s, obs, f, sys));
        const auto H = st::s7_slam_features::split(sys).bottom.H;
        REQUIRE(max_abs(ms::mul(H, basis(s))) < 1e-10);
        // The residual stays at the current mean, where these observations fit.
        for (const T r : sys.r)
            REQUIRE(std::abs(r) < 1e-12);
        if (fej) {
            // The basis that must be annihilated is the first estimates', not the mean's.
            St at_mean = s;
            at_mean.fej = false;
            for (auto& c : at_mean.clones)
                c.has_first = false;
            REQUIRE(max_abs(ms::mul(H, basis(at_mean))) > 1e-4);
        }
    }
}
