// SPDX-License-Identifier: MIT
//
// branes/cv/histogram.hpp — global histogram equalization of an 8-bit image:
// each intensity maps to its rank in the image's cumulative histogram, so the
// output uses the full range whatever the exposure. A front end that compares
// intensities across frames (KLT) or against a fixed contrast (FAST) then sees
// the same scene the same way before and after an exposure change (Gonzalez &
// Woods, "Digital Image Processing", §3.3). Header-only.

#ifndef BRANES_CV_HISTOGRAM_HPP
#define BRANES_CV_HISTOGRAM_HPP

#include <branes/cv/image.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace branes::cv {

/// Equalize `img`. The darkest intensity present maps to 0 and the brightest
/// to 255; an image of one intensity is returned unchanged.
[[nodiscard]] inline OwnedImage<std::uint8_t> equalize_histogram(const Image<const std::uint8_t>& img) {
    std::array<std::size_t, 256> hist{};
    for (std::size_t y = 0; y < img.height(); ++y)
        for (std::size_t x = 0; x < img.width(); ++x)
            ++hist[img(y, x)];
    const std::size_t total = img.width() * img.height();
    std::size_t lowest = 0;  // pixels at the darkest intensity present
    for (const std::size_t h : hist)
        if (h != 0) {
            lowest = h;
            break;
        }
    std::array<std::uint8_t, 256> lut{};
    std::size_t cum = 0;
    for (std::size_t i = 0; i < 256; ++i) {
        cum += hist[i];
        if (total == lowest)
            lut[i] = static_cast<std::uint8_t>(i);
        else if (cum >= lowest)
            lut[i] = static_cast<std::uint8_t>((255 * (cum - lowest) + (total - lowest) / 2) / (total - lowest));
    }
    OwnedImage<std::uint8_t> out(img.width(), img.height());
    for (std::size_t y = 0; y < img.height(); ++y)
        for (std::size_t x = 0; x < img.width(); ++x)
            out(y, x) = lut[img(y, x)];
    return out;
}

/// `equalize_histogram` with OpenCV's name and argument order (ADR 0006).
/// `dst` is replaced; it may own the pixels `src` views.
inline void equalizeHist(const Image<const std::uint8_t>& src, OwnedImage<std::uint8_t>& dst) {
    dst = equalize_histogram(src);
}

}  // namespace branes::cv

#endif  // BRANES_CV_HISTOGRAM_HPP
