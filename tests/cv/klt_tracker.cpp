// KLT pyramidal tracker tests (issue #38).
//
// No EuRoC subset is in-repo, so tracking accuracy is validated against a
// synthetic known translation: a richly-textured image A and a copy B
// shifted by a known sub-pixel (dx, dy). The tracker must recover that
// displacement for feature points to sub-pixel accuracy, and report
// Lost on a textureless image and OutOfBounds when a feature leaves the
// frame.

#include <branes/cv/fast.hpp>
#include <branes/cv/image.hpp>
#include <branes/cv/klt.hpp>
#include <branes/cv/pyramid.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace {

namespace cv = branes::cv;

// A richly-textured, non-periodic-enough field with gradients in both
// directions everywhere (so the LK Hessian is well-conditioned).
double pattern(double x, double y) {
    return 128.0 + 60.0 * std::sin(0.21 * x + 0.10 * y) + 50.0 * std::cos(0.13 * x - 0.17 * y) +
           40.0 * std::sin(0.07 * x) * std::cos(0.09 * y);
}

cv::OwnedImage<float> render(int w, int h, double dx, double dy) {
    cv::OwnedImage<float> img(static_cast<std::size_t>(w), static_cast<std::size_t>(h));
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            img(static_cast<std::size_t>(y), static_cast<std::size_t>(x)) = static_cast<float>(pattern(x - dx, y - dy));
    return img;
}

}  // namespace

TEST_CASE("KLT recovers a known sub-pixel translation", "[cv][klt]") {
    constexpr int W = 240, H = 200;
    const double dx = 1.7, dy = -1.1;
    const auto a = render(W, H, 0.0, 0.0);
    const auto b = render(W, H, dx, dy);  // B(x,y) = A(x-dx, y-dy)
    const cv::Pyramid<float> pa(a.view(), 3, 2.0);
    const cv::Pyramid<float> pb(b.view(), 3, 2.0);

    std::vector<cv::KeyPoint> pts = {{60, 60, 0}, {100, 80, 0}, {150, 120, 0}, {90, 150, 0}, {180, 90, 0}};
    const auto tracked = cv::track_klt_pyramidal(pa, pb, pts);

    REQUIRE(tracked.size() == pts.size());
    for (std::size_t i = 0; i < pts.size(); ++i) {
        REQUIRE(tracked[i].status == cv::TrackStatus::Tracked);
        REQUIRE(std::abs((tracked[i].x - pts[i].x) - dx) < 0.3);
        REQUIRE(std::abs((tracked[i].y - pts[i].y) - dy) < 0.3);
    }
}

TEST_CASE("KLT reports Lost on a textureless image", "[cv][klt]") {
    cv::OwnedImage<float> flat(120, 120, 100.0f);
    const cv::Pyramid<float> p(flat.view(), 3, 2.0);
    std::vector<cv::KeyPoint> pts = {{60, 60, 0}};
    const auto tracked = cv::track_klt_pyramidal(p, p, pts);
    REQUIRE(tracked[0].status == cv::TrackStatus::Lost);
}

TEST_CASE("KLT reports OutOfBounds when the window leaves the frame", "[cv][klt]") {
    constexpr int W = 200, H = 200;
    const auto a = render(W, H, 0.0, 0.0);
    const cv::Pyramid<float> p(a.view(), 3, 2.0);
    // A point within hw+1 px of the right edge: its support window leaves
    // a pyramid level, so the result is flagged OutOfBounds.
    std::vector<cv::KeyPoint> pts = {{196, 100, 0}};
    cv::KltParams prm{};
    prm.clip_window = false;
    REQUIRE(cv::track_klt_pyramidal(p, p, pts, prm)[0].status == cv::TrackStatus::OutOfBounds);
    // Clipped, the 8 of 11 columns inside are enough; beside the edge they are not.
    REQUIRE(cv::track_klt_pyramidal(p, p, pts)[0].status == cv::TrackStatus::Tracked);
    pts[0].x = 199;
    REQUIRE(cv::track_klt_pyramidal(p, p, pts)[0].status == cv::TrackStatus::OutOfBounds);
}

TEST_CASE("KLT with a clipped window follows a point through the border band", "[cv][klt]") {
    // At 5 levels and hw = 7 the all-or-nothing rule loses every point within
    // 128 px of the border, which is most of a 240 x 200 image.
    constexpr int W = 240, H = 200;
    const double dx = 1.7, dy = -1.1;
    const auto a = render(W, H, 0.0, 0.0);
    const auto b = render(W, H, dx, dy);
    const cv::Pyramid<float> pa(a.view(), 5, 2.0);
    const cv::Pyramid<float> pb(b.view(), 5, 2.0);
    const std::vector<cv::KeyPoint> pts = {{20, 100, 0}, {120, 20, 0}, {215, 100, 0}, {120, 180, 0}};
    cv::KltParams prm{};
    prm.window_half = 7;
    for (const bool clip : {false, true}) {
        prm.clip_window = clip;
        const auto tracked = cv::track_klt_pyramidal(pa, pb, pts, prm);
        for (std::size_t i = 0; i < pts.size(); ++i) {
            if (!clip) {
                REQUIRE(tracked[i].status == cv::TrackStatus::OutOfBounds);
                continue;
            }
            REQUIRE(tracked[i].status == cv::TrackStatus::Tracked);
            REQUIRE(std::abs((tracked[i].x - pts[i].x) - dx) < 0.3);
            REQUIRE(std::abs((tracked[i].y - pts[i].y) - dy) < 0.3);
        }
    }
}

TEST_CASE("KLT does not take a change of brightness for motion", "[cv][klt]") {
    // Nothing moves, or everything by (1.7, -1.1); the second frame is 20%
    // brighter with an offset of 12, as after a change of exposure.
    constexpr int W = 240, H = 200;
    const auto worst = [](double dx, double dy, bool invariant) {
        const auto a = render(W, H, 0.0, 0.0);
        auto b = render(W, H, dx, dy);
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x)
                b(y, x) = 1.2f * b(y, x) + 12.0f;
        const cv::Pyramid<float> pa(a.view(), 3, 2.0);
        const cv::Pyramid<float> pb(b.view(), 3, 2.0);
        const std::vector<cv::KeyPoint> pts = {{60, 60, 0}, {100, 80, 0}, {150, 120, 0}, {90, 150, 0}, {180, 90, 0}};
        cv::KltParams prm{};
        prm.window_half = 7;
        prm.brightness_invariant = invariant;
        double e = 0.0;
        const auto r = cv::track_klt_pyramidal(pa, pb, pts, prm);
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const double err = r[i].status == cv::TrackStatus::Tracked
                                   ? std::hypot(r[i].x - pts[i].x - dx, r[i].y - pts[i].y - dy)
                                   : 1e3;
            REQUIRE(std::isfinite(err));  // std::max would drop a NaN
            e = std::max(e, err);
        }
        return e;
    };
    for (const auto& [dx, dy] : {std::pair{0.0, 0.0}, std::pair{1.7, -1.1}}) {
        const double with = worst(dx, dy, true), without = worst(dx, dy, false);
        INFO("motion " << dx << ", " << dy << ": error " << with << " px, without " << without << " px");
        CHECK(with < 0.05);
        CHECK(without > 0.5);
    }
}

TEST_CASE("KLT reports Lost on a plain ramp, where motion and brightness look the same", "[cv][klt]") {
    cv::OwnedImage<float> ramp(120, 120);
    for (int y = 0; y < 120; ++y)
        for (int x = 0; x < 120; ++x)
            ramp(y, x) = static_cast<float>(x + 0.5 * y);
    const cv::Pyramid<float> p(ramp.view(), 1, 2.0);
    REQUIRE(cv::track_klt_pyramidal(p, p, {{60, 60, 0}})[0].status == cv::TrackStatus::Lost);
}

TEST_CASE("KLT's gain does not take up a motion", "[cv][klt]") {
    // The template moved by half a pixel, and an offset of 0.25. The two frames'
    // contrasts differ over the window, so a gain fitted from their ratio
    // cancels nearly all of the first step and the tracker stops at 0.01 px.
    cv::OwnedImage<std::uint8_t> a(9, 9), b(9, 9);
    for (int y = 0; y < 9; ++y)
        for (int x = 0; x < 9; ++x) {
            const int u = x - 4, v = y - 4;
            a(y, x) = static_cast<std::uint8_t>(100 + 13 * u + u * u + v * v);
            b(y, x) = static_cast<std::uint8_t>(94 + 12 * u + u * u + v * v);
        }
    const cv::Pyramid<std::uint8_t> pa(a.view(), 1, 2.0), pb(b.view(), 1, 2.0);
    cv::KltParams prm{};
    prm.window_half = 2;
    const auto r = cv::track_klt_pyramidal(pa, pb, {{4, 4, 0}}, prm)[0];
    INFO("tracked to " << r.x << ", " << r.y);
    REQUIRE(r.status == cv::TrackStatus::Tracked);
    REQUIRE(std::abs(r.x - 4.5f) < 0.05f);
    REQUIRE(std::abs(r.y - 4.0f) < 0.05f);
}

TEST_CASE("KLT reports Lost where motion and an offset look the same", "[cv][klt]") {
    // A constant slope along x and texture along y: H is well conditioned, but a
    // shift along x only adds a constant. Without the offset the point tracks.
    // The window's mean is zero, so that the gain alone does not reject it.
    cv::OwnedImage<float> img(120, 120);
    for (int y = 0; y < 120; ++y)
        for (int x = 0; x < 120; ++x)
            img(y, x) = static_cast<float>((x - 60) + 20.0 * std::sin(0.4 * (y - 60)));
    const cv::Pyramid<float> p(img.view(), 1, 2.0);
    cv::KltParams prm{};
    REQUIRE(cv::track_klt_pyramidal(p, p, {{60, 60, 0}}, prm)[0].status == cv::TrackStatus::Lost);
    prm.brightness_invariant = false;
    REQUIRE(cv::track_klt_pyramidal(p, p, {{60, 60, 0}}, prm)[0].status == cv::TrackStatus::Tracked);
}

TEST_CASE("KLT follows a motion through a large gain", "[cv][klt]") {
    // Half a pixel, at the same brightness and at four times the contrast. A
    // limit of 2 on the gain doubled each step, and the point went back and forth.
    for (const int gain : {1, 4}) {
        cv::OwnedImage<float> a(9, 9), b(9, 9);
        for (int y = 0; y < 9; ++y)
            for (int x = 0; x < 9; ++x) {
                const float u = static_cast<float>(x - 4), v = static_cast<float>(y - 4);
                a(y, x) = u * u + v * v;
                b(y, x) = static_cast<float>(gain) * (u * u - u + v * v + 0.25f);
            }
        const cv::Pyramid<float> pa(a.view(), 1, 2.0), pb(b.view(), 1, 2.0);
        cv::KltParams prm{};
        prm.window_half = 2;
        const auto r = cv::track_klt_pyramidal(pa, pb, {{4, 4, 0}}, prm)[0];
        INFO("gain " << gain << ": tracked to " << r.x << ", " << r.y);
        REQUIRE(r.status == cv::TrackStatus::Tracked);
        REQUIRE(std::abs(r.x - 4.5f) < 0.1f);
        REQUIRE(std::abs(r.y - 4.0f) < 0.1f);
    }
}

TEST_CASE("KLT's texture threshold is on what the gain leaves", "[cv][klt]") {
    // Per pixel the window holds 40 without a gain and 5.4 with one.
    cv::OwnedImage<std::uint8_t> a(13, 13);
    for (int y = 0; y < 13; ++y)
        for (int x = 0; x < 13; ++x) {
            const int u = x - 6, v = y - 6;
            a(y, x) = static_cast<std::uint8_t>(100 + 10 * u + u * u + v * v);
        }
    const cv::Pyramid<std::uint8_t> pa(a.view(), 1, 2.0);
    const auto status = [&](double threshold, bool invariant) {
        cv::KltParams prm{};
        prm.window_half = 5;
        prm.min_eigenvalue = threshold;
        prm.brightness_invariant = invariant;
        return cv::track_klt_pyramidal(pa, pa, {{6, 6, 0}}, prm)[0].status;
    };
    REQUIRE(status(10.0, true) == cv::TrackStatus::Lost);
    REQUIRE(status(5.0, true) == cv::TrackStatus::Tracked);
    REQUIRE(status(10.0, false) == cv::TrackStatus::Tracked);
}

TEST_CASE("KLT reports Lost where motion and a gain look the same", "[cv][klt]") {
    // Exponential along x, textured along y: a shift along x is exactly a gain,
    // so the tracker cannot see it. With the same texture and a profile that is
    // not exponential, it can.
    const auto track = [](bool exponential) {
        const auto draw = [&](double dx) {
            cv::OwnedImage<float> img(120, 120);
            for (int y = 0; y < 120; ++y)
                for (int x = 0; x < 120; ++x) {
                    const double u = 0.03 * (x - dx - 60.0);
                    img(y, x) = static_cast<float>(60.0 * (exponential ? std::exp(u) : 1.0 + 0.5 * std::sin(10.0 * u)) *
                                                   (1.0 + 0.5 * std::sin(0.4 * y)));
                }
            return img;
        };
        const auto a = draw(0.0), b = draw(1.0);
        const cv::Pyramid<float> pa(a.view(), 1, 2.0), pb(b.view(), 1, 2.0);
        return cv::track_klt_pyramidal(pa, pb, {{60, 60, 0}})[0];
    };
    REQUIRE(track(true).status == cv::TrackStatus::Lost);
    const auto r = track(false);
    REQUIRE(r.status == cv::TrackStatus::Tracked);
    REQUIRE(std::abs(r.x - 61.0f) < 0.05f);
}

TEST_CASE("KLT with a clipped window reports Lost once the texture has left the image", "[cv][klt]") {
    // The template's only texture is in its right columns. The match is 8 px to
    // the right, where those columns are outside the image; more than half of
    // the window is still inside, but it is flat and holds no position.
    constexpr int W = 60, H = 60;
    cv::OwnedImage<float> a(W, H, 100.0f), b(W, H, 100.0f);
    const auto scene = [](int x, int y) {
        return x < 54 ? 100.0f : 100.0f + 10.0f * static_cast<float>(x - 53) + 5.0f * static_cast<float>(y - 30);
    };
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            a(y, x) = scene(x, y);
            b(y, x) = scene(x - 8, y);
        }
    const cv::Pyramid<float> pa(a.view(), 1, 2.0);
    const cv::Pyramid<float> pb(b.view(), 1, 2.0);
    cv::KltParams prm{};
    prm.window_half = 7;
    const auto r = cv::track_klt_pyramidal(pa, pb, {{50, 30, 0}}, prm);
    CAPTURE(r[0].x, r[0].y);
    REQUIRE(r[0].status == cv::TrackStatus::Lost);
}

TEST_CASE("klt_trackable marks exactly the points the tracker does not reject at the border", "[cv][klt]") {
    // #474: a detector seeds only points klt_trackable accepts, so it must agree
    // with the tracker's own OutOfBounds test on every level.
    constexpr int W = 160, H = 120;
    const auto a = render(W, H, 0.0, 0.0);
    const cv::Pyramid<float> p(a.view(), 3, 2.0);
    cv::KltParams prm{};
    prm.clip_window = false;
    int first = -1, last = -1;
    for (int x = 0; x < W; ++x) {
        std::vector<cv::KeyPoint> pts = {{static_cast<float>(x), 60.0f, 0}};
        const auto tracked = cv::track_klt_pyramidal(p, p, pts, prm);
        const bool trackable = cv::klt_trackable(p, x, 60.0, prm);
        REQUIRE(trackable == (tracked[0].status != cv::TrackStatus::OutOfBounds));
        if (trackable) {
            if (first < 0)
                first = x;
            last = x;
        }
    }
    // The band is (hw + 1) * 2^(levels - 1) = 24 px at the defaults.
    REQUIRE(first == (prm.window_half + 1) * 4);
    REQUIRE(last >= W - 1 - (prm.window_half + 1) * 4 - 4);
    REQUIRE(last <= W - 1 - (prm.window_half + 1) * 4);
}

TEST_CASE("KLT zero displacement is recovered as ~zero flow", "[cv][klt]") {
    constexpr int W = 160, H = 160;
    const auto a = render(W, H, 0.0, 0.0);
    const cv::Pyramid<float> p(a.view(), 3, 2.0);
    std::vector<cv::KeyPoint> pts = {{80, 80, 0}};
    const auto tracked = cv::track_klt_pyramidal(p, p, pts);
    REQUIRE(tracked[0].status == cv::TrackStatus::Tracked);
    REQUIRE(std::abs(tracked[0].x - 80.0) < 0.05);
    REQUIRE(std::abs(tracked[0].y - 80.0) < 0.05);
}
