// The joint dynamic initialization (issue #628): one maximum-likelihood fit of
// the tracks and the IMU over the init window. Checked on windows whose truth is
// known: it recovers the state, its scale is not biased by track noise where the
// two-step alignment's is, its covariance covers its error, and it declines a
// window that does not determine the velocity.

#include <branes/math/lie/so3.hpp>
#include <branes/sdk/imu_preintegration.hpp>
#include <branes/sdk/msckf/sqrt_covariance.hpp>
#include <branes/sdk/msckf/stages/s1_initialization.hpp>
#include <branes/sdk/sfm/init_window.hpp>
#include <branes/sdk/sfm/joint_init.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

namespace {

namespace bs = branes::sdk;
namespace sfm = branes::sdk::sfm;
namespace ld = branes::math::lie::detail;
using T = double;
using Vec2 = sfm::Vec2<T>;
using Vec3 = sfm::Vec3<T>;
using SO3 = branes::math::lie::SO3<T>;
using Mat3 = sfm::Mat3<T>;

constexpr T kFocal = 460.0;
constexpr T kGyroDensity = 1.7e-4, kAccelDensity = 2.0e-3;

struct Setup {
    T noise_px = 0.0;
    T outliers = 0.0;  ///< share of the tracks that slip by 20 px halfway
    bool imu_noise = false;
    T speed = 1.0;  ///< of the start, m/s; 0 with accel = 0 is a rest
    T accel = 1.0;  ///< scales the acceleration and the turning
    T depth = 1.0;  ///< scales the landmarks' depth
    Vec3 bg{{-0.002, 0.021, 0.078}};
    Vec3 ba{{-0.02, 0.13, 0.07}};
    std::uint64_t seed = 1;
};

struct Window {
    std::vector<sfm::InitFrame<T>> frames;
    Vec3 up_body{};  ///< the truth at the last frame
    Vec3 v_body{};
};

/// One second at 20 Hz images and 200 Hz IMU: a tilted platform that moves,
/// accelerates gently and turns, among landmarks 2 to 8 m away.
Window window(const Setup& s) {
    std::mt19937_64 rng(s.seed);
    std::normal_distribution<T> n01;
    std::uniform_real_distribution<T> u01;
    const Vec3 g{{0.0, 0.0, -9.81}};
    const T h = 0.005;
    SO3 R = SO3::exp(Vec3{{0.2, -0.3, 0.0}});
    Vec3 p{}, v = Vec3{{0.8, 0.5, 0.33}} * s.speed;
    std::vector<Vec3> X;
    for (int i = 0; i < 150; ++i) {
        const T z = s.depth * 2.0 * std::pow(4.0, u01(rng));
        X.push_back(R * Vec3{{(u01(rng) - 0.5) * 1.4 * z, (u01(rng) - 0.5) * 1.0 * z, z}});
    }
    std::vector<char> slips(X.size(), 0);
    for (auto& x : slips)
        x = u01(rng) < s.outliers ? 1 : 0;

    Window w;
    for (int f = 0; f < 20; ++f) {
        sfm::InitFrame<T> frame;
        frame.timestamp = 0.05 * f;
        if (f > 0) {
            bs::ImuPreintegrator<T> pre;
            for (int k = 0; k < 10; ++k) {
                const T t = 0.05 * (f - 1) + h * k;
                const Vec3 rate = Vec3{{0.3 * std::sin(1.5 * t), 0.25 * std::cos(1.2 * t), 0.4}} * s.accel;
                const Vec3 a =
                    Vec3{{0.9 * std::cos(2.0 * t), 0.8 * std::sin(2.5 * t), 0.5 * std::cos(3.0 * t)}} * s.accel;
                Vec3 gyro = rate + s.bg, accel = R.inverse() * (a - g) + s.ba;
                if (s.imu_noise)
                    for (std::size_t i = 0; i < 3; ++i) {
                        gyro[i] += kGyroDensity / std::sqrt(h) * n01(rng);
                        accel[i] += kAccelDensity / std::sqrt(h) * n01(rng);
                    }
                frame.imu.push_back({gyro, accel, h});
                pre.integrate(gyro, accel, h);
                p = p + v * h + a * (0.5 * h * h);
                v = v + a * h;
                R = R * SO3::exp(rate * h);
            }
            frame.dR = pre.delta_rotation();
            frame.dv = pre.delta_velocity();
            frame.dp = pre.delta_position();
            frame.dR_dbg = pre.d_rotation_d_gyro_bias();
            frame.dv_dba = pre.d_velocity_d_accel_bias();
            frame.dp_dba = pre.d_position_d_accel_bias();
            frame.dt = pre.delta_time();
        }
        for (std::size_t m = 0; m < X.size(); ++m) {
            const Vec3 c = R.inverse() * (X[m] - p);
            if (!(c[2] > 0.3))
                continue;
            Vec2 x{{c[0] / c[2], c[1] / c[2]}};
            if (std::abs(x[0]) > 0.8 || std::abs(x[1]) > 0.55)
                continue;
            for (std::size_t i = 0; i < 2; ++i)
                x[i] += s.noise_px / kFocal * n01(rng) + (slips[m] && f >= 10 ? 20.0 / kFocal : 0.0);
            frame.ids.push_back(m);
            frame.obs.push_back(x);
        }
        w.frames.push_back(std::move(frame));
    }
    w.up_body = R.inverse() * Vec3{{0.0, 0.0, 1.0}};
    w.v_body = R.inverse() * v;
    return w;
}

sfm::JointInitOptions<T> options(T px) {
    sfm::JointInitOptions<T> o;
    o.track_sigma = px / kFocal;
    o.gyro_noise_density = kGyroDensity;
    o.accel_noise_density = kAccelDensity;
    return o;
}

sfm::JointInitResult<T> fit(const Window& w, T px) {
    return sfm::joint_init<T>(w.frames, {}, options(px));
}

Vec3 body_velocity(const sfm::JointInitResult<T>& r) {
    return r.R_world_imu.inverse() * r.velocity;
}

T median(std::vector<T> v) {
    REQUIRE_FALSE(v.empty());
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    return v[v.size() / 2];
}

}  // namespace

TEST_CASE("joint init: exact tracks and a biased IMU give the state back", "[sdk][sfm][joint-init]") {
    const auto w = window({});
    const auto r = fit(w, 0.1);
    REQUIRE(r.success);
    REQUIRE(ld::norm(body_velocity(r) - w.v_body) < 0.005);
    REQUIRE(ld::norm(r.R_world_imu.inverse() * Vec3{{0.0, 0.0, 1.0}} - w.up_body) < 0.005);
    // The gyro bias is well determined; EuRoC's 0.08 rad/s is not lost to its prior.
    REQUIRE(ld::norm(r.gyro_bias - Setup{}.bg) < 0.001);
    REQUIRE(r.reduced_chi2 < 0.1);
}

TEST_CASE("joint init: track noise does not shrink the scale, as it does in the two-step alignment",
          "[sdk][sfm][joint-init]") {
    std::vector<T> joint, two_step;
    for (std::uint64_t seed = 1; seed <= 15; ++seed) {
        Setup s;
        s.noise_px = 0.5;
        s.imu_noise = true;
        s.seed = seed;
        const auto w = window(s);
        const T truth = ld::norm(w.v_body);
        const auto r = fit(w, s.noise_px);
        REQUIRE(r.success);
        joint.push_back(ld::norm(body_velocity(r)) / truth);

        const auto win =
            sfm::build_init_window<T>(w.frames, {}, sfm::init_window_options_for_noise<T>(s.noise_px / kFocal));
        if (!win.success)
            continue;
        const auto a = bs::ImuInitializer<T>{}.try_dynamic(win.keyframes);
        if (!a.velocities_world.empty())
            two_step.push_back(ld::norm(a.velocities_world.back()) / truth);
    }
    INFO("median seed speed / true speed: joint " << median(joint) << ", two-step " << median(two_step));
    REQUIRE_THAT(median(joint), Catch::Matchers::WithinAbs(1.0, 0.05));
    REQUIRE(median(two_step) < 0.8);  // why the joint fit exists
}

TEST_CASE("joint init: the covariance covers the tilt and velocity error", "[sdk][sfm][joint-init]") {
    T sum = 0.0;
    int n = 0;
    for (std::uint64_t seed = 1; seed <= 60; ++seed) {
        Setup s;
        s.noise_px = 1.0;
        s.imu_noise = true;
        s.seed = 100 + seed;
        s.speed = 1.0;
        const auto w = window(s);
        auto o = options(1.0);
        o.max_velocity_sigma = 1.0;  // judge every window, not only the ones it would accept
        const auto r = sfm::joint_init<T>(w.frames, {}, o);
        REQUIRE(r.success);
        // Yaw is a gauge, so compare in the body frame: two tilt rows and the velocity.
        const Vec3 u = r.R_world_imu.inverse() * Vec3{{0.0, 0.0, 1.0}}, vb = body_velocity(r);
        Vec3 b1 = ld::cross(u, Vec3{{1.0, 0.0, 0.0}});
        b1 = b1 * (1.0 / ld::norm(b1));
        const Vec3 b2 = ld::cross(u, b1);
        const Mat3 hu = ld::hat(u), hv = ld::hat(vb), Rt = ld::transpose(r.R_world_imu.matrix());
        bs::DynMat<T> J(5, 12), e(5, 1);
        for (std::size_t j = 0; j < 3; ++j) {
            for (std::size_t i = 0; i < 3; ++i) {
                J(0, j) += b1[i] * hu(i, j);
                J(1, j) += b2[i] * hu(i, j);
                J(2 + i, j) = hv(i, j);
                J(2 + i, 3 + j) = Rt(i, j);
            }
            e(2 + j, 0) = w.v_body[j] - vb[j];
        }
        e(0, 0) = ld::dot(b1, w.up_body - u);
        e(1, 0) = ld::dot(b2, w.up_body - u);
        const auto C = bs::msckf::mul(bs::msckf::mul(J, r.covariance), bs::msckf::transpose(J));
        const auto y = bs::spd_solve(C, e);
        for (std::size_t i = 0; i < 5; ++i)
            sum += e(i, 0) * y(i, 0);
        ++n;
    }
    // 5 dof. The planted bias is one fixed draw, under 1 σ of its prior, so the
    // mean sits below 5; well above it the fit would claim more than it knows.
    INFO("mean NEES " << sum / n);
    REQUIRE(sum / n > 2.0);
    REQUIRE(sum / n < 6.5);
}

TEST_CASE("joint init: the covariance covers the bias error with a noisy IMU", "[sdk][sfm][joint-init]") {
    // The fit takes the IMU as exact, so its noise ends up in the biases. With good
    // tracks that is most of their error, and a covariance that counts only the
    // tracks' noise claims far more than it knows (review of #632).
    T gyro = 0.0, accel = 0.0;
    int n = 0;
    for (std::uint64_t seed = 1; seed <= 60; ++seed) {
        Setup s;
        s.noise_px = 0.3;
        s.imu_noise = true;
        s.seed = 500 + seed;
        const auto r = fit(window(s), s.noise_px);
        REQUIRE(r.success);
        const auto nees = [&](std::size_t at, const Vec3& error) {
            bs::DynMat<T> C(3, 3), e(3, 1);
            for (std::size_t i = 0; i < 3; ++i) {
                e(i, 0) = error[i];
                for (std::size_t j = 0; j < 3; ++j)
                    C(i, j) = r.covariance(at + i, at + j);
            }
            const auto y = bs::spd_solve(C, e);
            return e(0, 0) * y(0, 0) + e(1, 0) * y(1, 0) + e(2, 0) * y(2, 0);
        };
        gyro += nees(6, r.gyro_bias - s.bg);
        accel += nees(9, r.accel_bias - s.ba);
        ++n;
    }
    INFO("mean NEES: gyro bias " << gyro / n << ", accel bias " << accel / n << " (3 dof)");
    REQUIRE(gyro / n > 2.0);
    REQUIRE(gyro / n < 4.2);
    REQUIRE(accel / n > 1.0);  // its prior holds it: the planted one is under 1 sigma
    REQUIRE(accel / n < 4.2);
}

TEST_CASE("joint init: the bias covariance grows with the IMU noise", "[sdk][sfm][joint-init]") {
    Setup s;
    s.noise_px = 0.3;
    s.imu_noise = true;
    const auto w = window(s);
    const auto with = [&](T scale) {
        auto o = options(s.noise_px);
        o.gyro_noise_density *= scale;
        o.accel_noise_density *= scale;
        o.max_velocity_sigma = o.max_scale_sigma = 10.0;  // judge the covariance, not the gates
        const auto r = sfm::joint_init<T>(w.frames, {}, o);
        REQUIRE(r.success);
        return r.covariance;
    };
    const auto none = with(0.0), one = with(1.0), two = with(2.0);
    for (std::size_t i = 6; i < 12; ++i) {
        CAPTURE(i);
        REQUIRE(one(i, i) > none(i, i));
        // Linear in the noise's variance, in every entry of the bias rows.
        for (std::size_t j = 0; j < 12; ++j)
            REQUIRE_THAT(two(i, j) - none(i, j), Catch::Matchers::WithinAbs(4.0 * (one(i, j) - none(i, j)), 1e-12));
    }
    REQUIRE(bs::msckf::is_positive_semidefinite(two));
}

TEST_CASE("joint init: slipped tracks are dropped", "[sdk][sfm][joint-init]") {
    Setup s;
    s.noise_px = 0.5;
    s.imu_noise = true;
    s.outliers = 0.08;
    const auto w = window(s);
    const auto r = fit(w, s.noise_px);
    REQUIRE(r.success);
    REQUIRE(r.rejected > 0);
    REQUIRE(ld::norm(body_velocity(r) - w.v_body) < 0.1);
}

TEST_CASE("joint init: a window at rest is declined", "[sdk][sfm][joint-init]") {
    // Which check declines it depends on the noise drawn, and that on the standard
    // library: no parallax, or no convergence, with depths that nothing measures.
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        Setup s;
        s.noise_px = 0.5;
        s.imu_noise = true;
        s.speed = 0.0;
        s.accel = 0.0;
        s.seed = seed;
        const auto r = fit(window(s), s.noise_px);
        CAPTURE(seed, static_cast<int>(r.status));
        REQUIRE_FALSE(r.success);
    }
}

TEST_CASE("joint init: a window at constant velocity is declined", "[sdk][sfm][joint-init]") {
    // Without acceleration nothing measures the scale: twice the speed past a scene
    // twice as deep gives the same images and the same IMU. Here the scene is four
    // times as deep as the fit's first guess, so an accepted speed would be a
    // quarter of the true one.
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        Setup s;
        s.noise_px = 0.5;
        s.imu_noise = true;
        s.speed = 0.8;
        s.accel = 0.0;
        s.depth = 4.0;
        s.seed = seed;
        const auto r = fit(window(s), s.noise_px);
        CAPTURE(seed, static_cast<int>(r.status), r.velocity_sigma, r.scale_sigma);
        REQUIRE_FALSE(r.success);
    }
    // The control: a slow start that does accelerate measures it.
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        Setup s;
        s.noise_px = 0.5;
        s.imu_noise = true;
        s.speed = 0.3;
        s.accel = 0.3;
        s.seed = seed;
        const auto w = window(s);
        const auto r = fit(w, s.noise_px);
        CAPTURE(seed, static_cast<int>(r.status), r.velocity_sigma, r.scale_sigma);
        REQUIRE(r.success);
        REQUIRE(ld::norm(body_velocity(r) - w.v_body) < 0.15);
    }
}

TEST_CASE("joint init: a landmark that cannot be eliminated stops the step", "[sdk][sfm][joint-init]") {
    using P = sfm::detail::JointInitProblem<T>;
    P prob{{}, {}, {}, {}};
    prob.tracks.resize(1);
    typename P::Normal n;
    n.Hp.assign(1, {});
    n.gp.assign(1, Vec3{});
    n.C.assign(1, {});
    for (std::size_t i = 0; i < 12; ++i)
        n.H(i, i) = 2.0;
    n.C[0][2] = 1.0;  // the first state entry is coupled to the landmark's depth
    bs::DynMat<T> A, b;
    std::vector<std::array<T, 9>> Hi;
    // Its direction is known 1e12 times better than its depth: still eliminated.
    n.Hp[0] = {3e12, 0.0, 0.0, 0.0, 3e12, 0.0, 0.0, 0.0, 1.0};
    REQUIRE(prob.reduce(n, 0.0, A, b, Hi));
    REQUIRE_THAT(A(0, 0), Catch::Matchers::WithinAbs(1.0, 1e-12));
    // Singular: left in, it would count as known exactly.
    n.Hp[0] = {1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0};
    REQUIRE_FALSE(prob.reduce(n, 0.0, A, b, Hi));
}

TEST_CASE("joint init: a window that does not determine the velocity is declined", "[sdk][sfm][joint-init]") {
    Setup s;
    s.noise_px = 1.0;
    s.imu_noise = true;
    const auto w = window(s);
    auto o = options(1.0);
    o.max_velocity_sigma = 1e-4;  // tighter than any 1 s window can claim
    const auto r = sfm::joint_init<T>(w.frames, {}, o);
    REQUIRE_FALSE(r.success);
    REQUIRE(r.status == sfm::JointInitStatus::VelocityUncertain);
}

TEST_CASE("joint init: too few frames, or frames without IMU steps, are declined", "[sdk][sfm][joint-init]") {
    auto w = window({});
    REQUIRE(sfm::joint_init<T>(std::span<const sfm::InitFrame<T>>{w.frames.data(), 2}, {}, options(1.0)).status ==
            sfm::JointInitStatus::TooFewFrames);
    w.frames[5].imu.clear();
    REQUIRE_FALSE(fit(w, 1.0).success);
}

TEST_CASE("S1 seeds the filter with the joint fit's own covariance", "[sdk][msckf][joint-init]") {
    Setup s;
    s.noise_px = 0.5;
    s.imu_noise = true;
    const auto r = fit(window(s), s.noise_px);
    REQUIRE(r.success);
    const auto check = [&](auto state) {
        using St = decltype(state);
        bs::InitDiagnostics<T> diag;
        REQUIRE(bs::msckf::stages::s1_initialization::seed_from_joint_fit(state, r, 1.0, {}, diag));
        REQUIRE(diag.method == bs::InitMethod::Dynamic);
        const auto P = state.covariance();
        const std::size_t at[4] = {St::kTheta, St::kVel, St::kBg, St::kBa};
        for (std::size_t a = 0; a < 4; ++a)
            for (std::size_t b = 0; b < 4; ++b)
                for (std::size_t i = 0; i < 3; ++i)
                    for (std::size_t j = 0; j < 3; ++j)
                        REQUIRE_THAT(P(at[a] + i, at[b] + j),
                                     Catch::Matchers::WithinAbs(r.covariance(3 * a + i, 3 * b + j), 1e-10));
        REQUIRE_THAT(P(St::kPos, St::kPos), Catch::Matchers::WithinAbs(0.01, 1e-10));  // the gauge keeps its σ
        REQUIRE(ld::norm(state.v - r.velocity) == 0.0);
    };
    check(bs::msckf::State<T>(0.1));
    check(bs::msckf::State<T, bs::msckf::SqrtCovariance<T>>(0.1));
}
