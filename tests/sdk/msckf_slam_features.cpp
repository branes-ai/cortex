// S7: long-lived features in the filter state (delayed initialization, update,
// marginalization).

#include <branes/sdk/eval/invariants.hpp>
#include <branes/sdk/msckf.hpp>
#include <branes/sdk/msckf/stages.hpp>

#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

namespace {

namespace ms = branes::sdk::msckf;
namespace st = branes::sdk::msckf::stages;
namespace s7 = st::s7_slam_features;
using T = double;
using Vec3 = ms::CameraUpdater<T>::Vec3;
using Vec2 = ms::CameraUpdater<T>::Vec2;

constexpr T kSigma = 0.005;

template <class Cov>
ms::State<T, Cov> window(std::size_t n) {
    ms::State<T, Cov> s(0.05);
    const ms::Propagator<T> prop;
    for (std::size_t i = 0; i < n; ++i) {
        s.p = Vec3{{0.3 * static_cast<T>(i), 0.0, 0.0}};
        s.v = Vec3{};
        (void)st::s3_augmentation::apply(s, static_cast<double>(i));
        for (int k = 0; k < 10; ++k)
            (void)st::s2_propagation::apply(s, prop, Vec3{{0.01, -0.005, 0.008}}, Vec3{{0.0, 0.0, 9.81}}, 0.01);
    }
    return s;
}

template <class Cov>
Vec2 view(const ms::State<T, Cov>& s, std::size_t c, const Vec3& f) {
    const Vec3 y = s.clones[c].R.inverse() * (f - s.clones[c].p);
    return {{y[0] / y[2], y[1] / y[2]}};
}

template <class Cov>
ms::FeatureTrack<T> track_of(const ms::State<T, Cov>& s, const Vec3& f) {
    ms::FeatureTrack<T> tr;
    for (std::size_t i = 0; i < s.clones.size(); ++i) {
        Vec2 xy = view(s, i, f);
        xy[0] += 0.001 * (i % 2 == 0 ? 1.0 : -1.0);
        tr.observations.push_back({i, 0, xy});
    }
    return tr;
}

ms::CameraUpdater<T> updater() {
    ms::CameraUpdaterOptions<T> o;
    o.normalized_sigma = kSigma;
    return ms::CameraUpdater<T>(std::vector<ms::CameraExtrinsics<T>>(1), o);
}

const Vec3 kFeature{{0.7, 0.3, 4.0}};

}  // namespace

TEMPLATE_TEST_CASE("S7: delayed initialization uses the track's information exactly once",
                   "[sdk][stages][s7]",
                   ms::FullCovariance<T>,
                   ms::SqrtCovariance<T>) {
    // Initializing a landmark and dropping it again must leave what the MSCKF
    // update of the same track leaves: same mean, same covariance.
    auto a = window<TestType>(6);
    auto b = a;
    const auto up = updater();
    const auto tr = track_of(a, kFeature);
    const std::size_t d = a.dim();
    REQUIRE(up.update(a, tr));
    const auto r = s7::initialize(b, up, 42, tr);
    REQUIRE(r.added);
    REQUIRE(r.updated);
    REQUIRE(r.nis.valid);
    REQUIRE(b.dim() == d + 3);
    REQUIRE(b.landmarks.size() == 1);
    REQUIRE(b.landmarks[0].id == 42);

    // The landmark is near the feature, uncertain, and correlated with its views.
    const auto P = b.covariance();
    T cross = 0;
    for (std::size_t i = 0; i < 3; ++i) {
        REQUIRE(P(d + i, d + i) > 0.0);
        REQUIRE(std::abs(b.landmarks[0].p[i] - kFeature[i]) < 4.0 * std::sqrt(P(d + i, d + i)));
        for (std::size_t j = 0; j < d; ++j)
            cross = std::max(cross, std::abs(P(d + i, j)));
    }
    REQUIRE(cross > 1e-5);
    REQUIRE(branes::sdk::eval::inv::check_psd(P, branes::sdk::eval::inv::Stage::S6e_ekf_update).pass);

    REQUIRE(s7::marginalize_unseen(b, [](std::uint64_t) { return false; }) == 1);
    REQUIRE(b.landmarks.empty());
    const auto Pa = a.covariance(), Pb = b.covariance();
    for (std::size_t i = 0; i < Pa.d.size(); ++i)
        REQUIRE(std::abs(Pa.d[i] - Pb.d[i]) < 1e-9);
    for (std::size_t i = 0; i < 3; ++i) {
        REQUIRE(std::abs(a.p[i] - b.p[i]) < 1e-9);
        REQUIRE(std::abs(a.v[i] - b.v[i]) < 1e-9);
    }
}

TEST_CASE("S7: a re-observed landmark reduces the new pose's uncertainty", "[sdk][stages][s7]") {
    auto s = window<ms::FullCovariance<T>>(6);
    const auto up = updater();
    REQUIRE(s7::initialize(s, up, 7, track_of(s, kFeature)).added);
    (void)st::s3_augmentation::apply(s, 6.0);  // goes in before the landmark block
    REQUIRE(s.landmark_offset(0) == s.dim() - 3);
    const std::size_t c = s.clones.size() - 1, off = s.clone_offset(c);
    const auto trace = [&] {
        const auto P = s.covariance();
        T t = 0;
        for (std::size_t i = 0; i < 6; ++i)
            t += P(off + i, off + i);
        return t;
    };
    const T before = trace();
    const std::vector<s7::Observation<T>> obs{{7, 0, view(s, c, s.landmarks[0].p)}, {99, 0, Vec2{}}};
    const auto r = s7::update(s, up, std::span<const s7::Observation<T>>{obs});
    REQUIRE(r.used == 1);  // id 99 is not in the state
    REQUIRE(r.nis.size() == 1);
    REQUIRE(trace() < before);
}

TEST_CASE("S7: a landmark whose track slipped is gated, then dropped", "[sdk][stages][s7]") {
    auto s = window<ms::FullCovariance<T>>(6);
    const auto up = updater();
    REQUIRE(s7::initialize(s, up, 7, track_of(s, kFeature)).added);
    (void)st::s3_augmentation::apply(s, 6.0);
    Vec2 xy = view(s, s.clones.size() - 1, s.landmarks[0].p);
    xy[0] += 1.0;
    const std::vector<s7::Observation<T>> obs{{7, 0, xy}};
    const auto P = s.covariance();
    for (int k = 1; k <= s7::kMaxGated; ++k) {
        REQUIRE(s.landmarks.size() == 1);
        const auto r = s7::update(s, up, std::span<const s7::Observation<T>>{obs});
        REQUIRE(r.used == 0);
        REQUIRE(r.gated == 1);
    }
    REQUIRE(s.landmarks.empty());
    const auto Q = s.covariance();  // the pose block is as it was
    for (std::size_t i = 0; i < s.dim(); ++i)
        for (std::size_t j = 0; j < s.dim(); ++j)
            REQUIRE(P(i, j) == Q(i, j));
}

TEST_CASE("S7: a feature too uncertain for its depth is left to the MSCKF", "[sdk][stages][s7]") {
    auto s = window<ms::FullCovariance<T>>(6);
    const std::size_t d = s.dim();
    const auto P = s.covariance();
    const Vec3 far{{0.7, 0.3, 400.0}};
    REQUIRE_FALSE(s7::initialize(s, updater(), 7, track_of(s, far)).added);
    REQUIRE(s.dim() == d);
    REQUIRE(s.covariance().d == P.d);
}
