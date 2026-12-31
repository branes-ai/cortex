// Histogram equalization of the front end's input.

#include <branes/cv/histogram.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstdint>
#include <utility>

namespace cv = branes::cv;

TEST_CASE("equalization removes an exposure change", "[cv][histogram]") {
    cv::OwnedImage<std::uint8_t> a(64, 64), b(64, 64);
    for (std::size_t y = 0; y < 64; ++y)
        for (std::size_t x = 0; x < 64; ++x) {
            const auto v = static_cast<std::uint8_t>((x * 7 + y * 13) % 100);
            a(y, x) = v;
            b(y, x) = static_cast<std::uint8_t>(2 * v + 30);  // gain 2, offset 30
        }
    const auto ea = cv::equalize_histogram(std::as_const(a).view());
    const auto eb = cv::equalize_histogram(std::as_const(b).view());
    int lo = 255, hi = 0;
    for (std::size_t y = 0; y < 64; ++y)
        for (std::size_t x = 0; x < 64; ++x) {
            REQUIRE(ea(y, x) == eb(y, x));
            lo = std::min<int>(lo, ea(y, x));
            hi = std::max<int>(hi, ea(y, x));
        }
    REQUIRE(lo == 0);
    REQUIRE(hi == 255);
}

TEST_CASE("equalization leaves an image of one intensity alone", "[cv][histogram]") {
    cv::OwnedImage<std::uint8_t> a(8, 8, 77);
    const auto e = cv::equalize_histogram(std::as_const(a).view());
    REQUIRE(e(3, 4) == 77);
}

TEST_CASE("equalizeHist is equalize_histogram in the OpenCV call shape", "[cv][histogram]") {
    branes::cv::OwnedImage<std::uint8_t> img(4, 1);
    for (std::size_t x = 0; x < 4; ++x)
        img(0, x) = static_cast<std::uint8_t>(50 + 10 * x);
    const auto want = branes::cv::equalize_histogram(std::as_const(img).view());
    branes::cv::equalizeHist(std::as_const(img).view(), img);  // in place, as OpenCV allows
    REQUIRE(img.width() == 4);
    for (std::size_t x = 0; x < 4; ++x)
        REQUIRE(img(0, x) == want(0, x));
    REQUIRE(img(0, 3) == 255);
}
