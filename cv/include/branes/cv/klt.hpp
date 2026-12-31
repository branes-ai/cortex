// SPDX-License-Identifier: MIT
//
// branes/cv/klt.hpp — sub-pixel pyramidal Lucas–Kanade feature tracker
// (inverse-compositional formulation). Clean-room from Baker & Matthews,
// "Lucas-Kanade 20 Years On" (2004), and the pyramidal LK of Bouguet.
//
// For each input point the template patch and its gradient/Hessian are
// computed once on the *previous* image (the inverse-compositional trick),
// and a translational warp is refined coarse-to-fine across the pyramid
// with bilinear sub-pixel sampling. Header-only, type-generic.

#ifndef BRANES_CV_KLT_HPP
#define BRANES_CV_KLT_HPP

#include <branes/cv/fast.hpp>  // KeyPoint
#include <branes/cv/image.hpp>
#include <branes/cv/pyramid.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace branes::cv {

enum class TrackStatus { Tracked, Lost, OutOfBounds };

/// Result of tracking one point: its position in the next image and why
/// tracking ended.
struct KltResult {
    float x = 0.0f;
    float y = 0.0f;
    TrackStatus status = TrackStatus::Lost;
};

/// Tracker tuning.
struct KltParams {
    int window_half = 5;           ///< half window; full size 2*hw+1
    int max_iters = 30;            ///< LK iterations per pyramid level
    double residual_eps = 0.01;    ///< stop when |update| < this (px)
    double min_eigenvalue = 1e-3;  ///< min per-pixel eigenvalue of H to track
    /// Leave the window pixels that fall outside a level out of the solve,
    /// instead of reporting the point OutOfBounds when any of them does. The
    /// all-or-nothing rule loses every point within (hw + 1)·2^(levels−1) px of
    /// the border: 24 px at 3 levels and hw = 5, but 128 px at 5 levels and
    /// hw = 7, which a fast rotation needs. A coarse level with less than half
    /// the window inside, or without texture, is skipped; only the finest level
    /// decides OutOfBounds and Lost.
    bool clip_window = true;
    /// Let the window's brightness change between the frames, by a gain and an
    /// offset of its own (Jin, Favaro & Soatto, ICCV 2001; Baker, Gross &
    /// Matthews, "Lucas-Kanade 20 Years On: Part 3", 2003). Without it a change
    /// of exposure or shading reads as motion: the solve moves the window along
    /// the gradient until the intensities match, and the error adds up along the
    /// track. `min_eigenvalue` then applies to what is left of H once the offset
    /// and the gain are fitted out, which is less than H itself, and at least 1%
    /// of H without the offset has to be left.
    bool brightness_invariant = true;
};

namespace detail {

/// Bilinear sample of a level (clamped to the border).
template <PixelType T>
[[nodiscard]] double sample_bilinear(const Image<const T>& img, double fx, double fy) {
    const int w = static_cast<int>(img.width());
    const int h = static_cast<int>(img.height());
    if (fx < 0)
        fx = 0;
    if (fy < 0)
        fy = 0;
    if (fx > w - 1)
        fx = w - 1;
    if (fy > h - 1)
        fy = h - 1;
    const int x0 = static_cast<int>(fx);
    const int y0 = static_cast<int>(fy);
    const int x1 = (x0 + 1 < w) ? x0 + 1 : x0;
    const int y1 = (y0 + 1 < h) ? y0 + 1 : y0;
    const double ax = fx - x0;
    const double ay = fy - y0;
    const double v00 = static_cast<double>(img(y0, x0));
    const double v01 = static_cast<double>(img(y0, x1));
    const double v10 = static_cast<double>(img(y1, x0));
    const double v11 = static_cast<double>(img(y1, x1));
    return (v00 * (1 - ax) + v01 * ax) * (1 - ay) + (v10 * (1 - ax) + v11 * ax) * ay;
}

/// Bilinear samples of the (2·r+1)² grid centred on (cx, cy), row-major, border
/// clamped: `sample_bilinear` at each offset, with the weights (one pair for
/// the whole grid) computed once.
template <PixelType T>
void sample_patch(const Image<const T>& img, double cx, double cy, int r, std::vector<double>& out) {
    const int w = static_cast<int>(img.width()), h = static_cast<int>(img.height());
    const int full = 2 * r + 1;
    out.resize(static_cast<std::size_t>(full) * full);
    // Keep the base index in int range for a guess that has run away.
    cx = std::clamp(cx, -1.0e6, 1.0e6);
    cy = std::clamp(cy, -1.0e6, 1.0e6);
    const double bx = std::floor(cx), by = std::floor(cy);
    const double ax = cx - bx, ay = cy - by;
    const int x0 = static_cast<int>(bx) - r, y0 = static_cast<int>(by) - r;
    const double w00 = (1 - ax) * (1 - ay), w01 = ax * (1 - ay), w10 = (1 - ax) * ay, w11 = ax * ay;
    std::size_t k = 0;
    if (x0 >= 0 && y0 >= 0 && x0 + full < w && y0 + full < h) {
        for (int j = 0; j < full; ++j) {
            const T* p = &img(static_cast<std::size_t>(y0 + j), static_cast<std::size_t>(x0));
            const T* q = &img(static_cast<std::size_t>(y0 + j + 1), static_cast<std::size_t>(x0));
            for (int i = 0; i < full; ++i)
                out[k++] = w00 * static_cast<double>(p[i]) + w01 * static_cast<double>(p[i + 1]) +
                           w10 * static_cast<double>(q[i]) + w11 * static_cast<double>(q[i + 1]);
        }
        return;
    }
    const auto at = [&](int y, int x) {
        return static_cast<double>(
            img(static_cast<std::size_t>(std::clamp(y, 0, h - 1)), static_cast<std::size_t>(std::clamp(x, 0, w - 1))));
    };
    for (int j = 0; j < full; ++j)
        for (int i = 0; i < full; ++i)
            out[k++] = w00 * at(y0 + j, x0 + i) + w01 * at(y0 + j, x0 + i + 1) + w10 * at(y0 + j + 1, x0 + i) +
                       w11 * at(y0 + j + 1, x0 + i + 1);
}

/// True if a window of half-size `margin` centered at (cx, cy) lies fully
/// inside a `w`×`h` level (so sampling never falls back on clamped border).
[[nodiscard]] inline bool window_in_bounds(int w, int h, double cx, double cy, double margin) {
    return cx - margin >= 0.0 && cy - margin >= 0.0 && cx + margin <= w - 1.0 && cy + margin <= h - 1.0;
}

/// The template margin the tracker needs at every level: the gradient pass
/// samples sx±1 / sy±1 around a (2·hw+1)² window.
[[nodiscard]] inline double template_margin(const KltParams& params) {
    return params.window_half + 1.0;
}

/// How many of the 2·hw+1 window offsets around `c` stay in [margin, n−1−margin].
[[nodiscard]] inline int axis_coverage(int n, double c, int hw, double margin) {
    int k = 0;
    for (int d = -hw; d <= hw; ++d)
        k += (c + d >= margin && c + d <= n - 1.0 - margin) ? 1 : 0;
    return k;
}

/// The smaller eigenvalue of the symmetric [xx xy; xy yy].
[[nodiscard]] inline double min_eigenvalue(double xx, double xy, double yy) {
    const double trace = xx + yy, det = xx * yy - xy * xy;
    return 0.5 * (trace - std::sqrt(std::max(0.0, trace * trace - 4.0 * det)));
}

/// True if a window at (cx, cy) on a w×h level can be solved: wholly inside
/// (all-or-nothing), or, clipped, with its centre and half its pixels inside.
/// `margin` is what one sample needs around it: 1 for the gradient, 0 without.
[[nodiscard]] inline bool window_usable(int w, int h, double cx, double cy, double margin, const KltParams& params) {
    const int hw = params.window_half;
    if (!params.clip_window)
        return window_in_bounds(w, h, cx, cy, hw + margin);
    if (!window_in_bounds(w, h, cx, cy, margin))
        return false;
    const int full = 2 * hw + 1;
    return 2 * axis_coverage(w, cx, hw, margin) * axis_coverage(h, cy, hw, margin) >= full * full;
}

}  // namespace detail

/// True if `track_klt_pyramidal` can place the template for a point at (x, y)
/// (finest-level pixels) on every level of `pyr` it needs (the
/// finest, with `clip_window`), i.e. it will not report the
/// point OutOfBounds before tracking it. A detector uses this to avoid seeding
/// features in the border band the coarsest level cannot track (#474).
template <PixelType T>
[[nodiscard]] bool klt_trackable(const Pyramid<T>& pyr, double x, double y, const KltParams& params = {}) {
    const int levels = params.clip_window ? std::min(1, pyr.num_levels()) : pyr.num_levels();
    for (int l = 0; l < levels; ++l) {
        const double scale = std::pow(pyr.scale_factor(), l);
        const auto lvl = pyr.level(l);
        if (!detail::window_usable(
                static_cast<int>(lvl.width()), static_cast<int>(lvl.height()), x / scale, y / scale, 1.0, params))
            return false;
    }
    return true;
}

/// Track `points` from the `prev` pyramid into the `next` pyramid.
/// Returns one KltResult per input point, in order.
template <PixelType T>
[[nodiscard]] std::vector<KltResult> track_klt_pyramidal(const Pyramid<T>& prev,
                                                         const Pyramid<T>& next,
                                                         const std::vector<KeyPoint>& points,
                                                         const KltParams& params = {}) {
    const int levels = std::min(prev.num_levels(), next.num_levels());
    const double sf = prev.scale_factor();
    const int hw = params.window_half;
    const int win = (2 * hw + 1) * (2 * hw + 1);

    std::vector<KltResult> results;
    results.reserve(points.size());
    std::vector<double> patch;  // reused across points, levels and iterations

    for (const auto& pt : points) {
        // Guard degenerate (empty) pyramids: nothing to track against.
        if (levels < 1) {
            results.push_back({pt.x, pt.y, TrackStatus::Lost});
            continue;
        }

        double flow_x = 0.0, flow_y = 0.0;  // displacement in finest pixels
        TrackStatus status = TrackStatus::Tracked;

        for (int l = levels - 1; l >= 0 && status == TrackStatus::Tracked; --l) {
            const double scale = std::pow(sf, l);
            const auto tmpl = prev.level(l);
            const auto img = next.level(l);
            const int tw = static_cast<int>(tmpl.width());
            const int th = static_cast<int>(tmpl.height());
            const double cx = pt.x / scale;  // template center at this level
            const double cy = pt.y / scale;
            double gx = flow_x / scale;  // displacement guess at this level
            double gy = flow_y / scale;

            // The template-gradient pass samples sx±1 / sy±1; if too little of
            // the window has that margin, the point is too close to the edge.
            if (!detail::window_usable(tw, th, cx, cy, 1.0, params)) {
                if (params.clip_window && l > 0)
                    continue;  // this level can't refine the guess; a finer one can
                status = TrackStatus::OutOfBounds;
                break;
            }

            // Precompute template intensities, gradients, and Hessian
            // (inverse-compositional: constant across iterations).
            std::vector<double> tval(win), tgx(win), tgy(win);
            std::vector<char> inside(win, 1);
            int used = 0;
            detail::sample_patch(tmpl, cx, cy, hw + 1, patch);  // one ring wider, for the gradients
            const std::size_t pw = static_cast<std::size_t>(2 * hw + 3);
            double hxx = 0, hxy = 0, hyy = 0;
            double sgx = 0, sgy = 0;                   // the gradient's sums
            double sum = 0, sq = 0, tix = 0, tiy = 0;  // the intensity's, and with the gradient
            int idx = 0;
            for (int dy = -hw; dy <= hw; ++dy) {
                for (int dx = -hw; dx <= hw; ++dx, ++idx) {
                    const double sx = cx + dx, sy = cy + dy;
                    if (!detail::window_in_bounds(tw, th, sx, sy, 1.0)) {
                        inside[idx] = 0;
                        continue;
                    }
                    ++used;
                    const std::size_t c =
                        static_cast<std::size_t>(dy + hw + 1) * pw + static_cast<std::size_t>(dx + hw + 1);
                    tval[idx] = patch[c];
                    const double ix = 0.5 * (patch[c + 1] - patch[c - 1]);
                    const double iy = 0.5 * (patch[c + pw] - patch[c - pw]);
                    tgx[idx] = ix;
                    tgy[idx] = iy;
                    sgx += ix;
                    sgy += iy;
                    sum += tval[idx];
                    sq += tval[idx] * tval[idx];
                    tix += tval[idx] * ix;
                    tiy += tval[idx] * iy;
                    hxx += ix * ix;
                    hxy += ix * iy;
                    hyy += iy * iy;
                }
            }
            // With a free offset only the gradient's variation about its mean
            // holds the position: along a plain ramp, moving and brightening look
            // the same. So the texture test is on the centred Hessian.
            const double center = params.brightness_invariant && used > 0 ? 1.0 / used : 0.0;
            const double cxx = hxx - center * sgx * sgx, cxy = hxy - center * sgx * sgy, cyy = hyy - center * sgy * sgy;
            const double det = cxx * cyy - cxy * cxy;
            const double min_eig = detail::min_eigenvalue(cxx, cxy, cyy);
            // Likewise for the gain: where the gradient is proportional to the
            // intensity (an exponential profile), moving and scaling look the
            // same. The threshold is on what is left without the intensity's
            // direction, and at least 1% has to be left.
            double held = min_eig;
            const double spread = sq - center * sum * sum;
            if (params.brightness_invariant && spread > 0.0) {
                const double px = tix - center * sum * sgx, py = tiy - center * sum * sgy;
                held = detail::min_eigenvalue(cxx - px * px / spread, cxy - px * py / spread, cyy - py * py / spread);
            }
            if (det <= 0.0 || held / used < params.min_eigenvalue || held < 0.01 * min_eig) {
                if (params.clip_window && l > 0)
                    continue;
                status = TrackStatus::Lost;
                break;
            }

            const int iw = static_cast<int>(img.width());
            const int ih = static_cast<int>(img.height());
            bool textured = true;
            double gain = 1.0;  // contrast of the image over the template's
            for (int iter = 0; iter < params.max_iters; ++iter) {
                double bx = 0, by = 0;
                // The part of the window inside this image: its Hessian is the
                // template's when nothing is clipped here.
                detail::sample_patch(img, cx + gx, cy + gy, hw, patch);
                double kxx = hxx, kxy = hxy, kyy = hyy;
                int visible = used;
                // Sums over the pixels in use: gradient, template T and image I.
                double n = 0, gsx = 0, gsy = 0, st = 0, stt = 0, si = 0, sit = 0, sit_x = 0, sit_y = 0, stg_x = 0,
                       stg_y = 0;
                idx = 0;
                for (int dy = -hw; dy <= hw; ++dy) {
                    for (int dx = -hw; dx <= hw; ++dx, ++idx) {
                        if (!inside[idx])
                            continue;
                        const double sx = cx + gx + dx, sy = cy + gy + dy;
                        if (params.clip_window && !detail::window_in_bounds(iw, ih, sx, sy, 0.0)) {
                            kxx -= tgx[idx] * tgx[idx];
                            kxy -= tgx[idx] * tgy[idx];
                            kyy -= tgy[idx] * tgy[idx];
                            --visible;
                            continue;
                        }
                        const double iv = patch[idx], tv = tval[idx];
                        if (params.brightness_invariant) {
                            n += 1.0;
                            gsx += tgx[idx];
                            gsy += tgy[idx];
                            st += tv;
                            stt += tv * tv;
                            si += iv;
                            sit += tv * iv;
                            sit_x += tgx[idx] * iv;
                            sit_y += tgy[idx] * iv;
                            stg_x += tgx[idx] * tv;
                            stg_y += tgy[idx] * tv;
                        } else {
                            bx += tgx[idx] * (iv - tv);
                            by += tgy[idx] * (iv - tv);
                        }
                    }
                }
                double wtt = 0, wti = 0, wtx = 0, wty = 0;  // (co)variances with the template
                if (n > 0) {
                    // One least-squares fit of I = gain·(T + ∇T·d) + offset. The offset
                    // drops out on mean-free values, and the gain by taking the
                    // template's direction out of the gradients; what is left gives
                    // gain·d. (A gain fitted by itself takes up part of the motion.)
                    wtt = stt - st * st / n;
                    wti = sit - st * si / n;
                    wtx = stg_x - gsx * st / n;
                    wty = stg_y - gsy * st / n;
                    bx = sit_x - gsx * si / n;
                    by = sit_y - gsy * si / n;
                    kxx -= gsx * gsx / n;
                    kxy -= gsx * gsy / n;
                    kyy -= gsy * gsy / n;
                    if (wtt > 0.0) {
                        bx -= wtx * wti / wtt;
                        by -= wty * wti / wtt;
                        kxx -= wtx * wtx / wtt;
                        kxy -= wtx * wty / wtt;
                        kyy -= wty * wty / wtt;
                    }
                }
                const double kdet = kxx * kyy - kxy * kxy;
                if (params.clip_window && !detail::window_usable(iw, ih, cx + gx, cy + gy, 0.0, params))
                    break;  // reported below: the window left the image
                if (!(kdet > 0.0) ||
                    (visible < used && !(detail::min_eigenvalue(kxx, kxy, kyy) >= params.min_eigenvalue * visible))) {
                    // What is left of the window has too little texture to track on.
                    textured = false;
                    break;
                }
                // Solve H d = b, then inverse-compositional update g -= d.
                double dxk = (kyy * bx - kxy * by) / kdet;
                double dyk = (-kxy * bx + kxx * by) / kdet;
                if (wtt > 0.0) {
                    gain = (wti - wtx * dxk - wty * dyk) / wtt;
                    const double g = std::max(gain, 0.5);  // a small gain must not blow up the step
                    dxk /= g;
                    dyk /= g;
                }
                gx -= dxk;
                gy -= dyk;
                if (std::sqrt(dxk * dxk + dyk * dyk) < params.residual_eps)
                    break;
            }

            // A window without the template's contrast fits any position.
            if (!textured || gain < 0.1) {
                if (l > 0)
                    continue;  // as above: the finer level starts from the last good flow
                status = TrackStatus::Lost;
                break;
            }

            // If (too much of) the support window left this level, the solve ran
            // without support: report OutOfBounds rather than a bogus result.
            if (!detail::window_usable(iw, ih, cx + gx, cy + gy, 0.0, params)) {
                if (params.clip_window && l > 0)
                    continue;
                status = TrackStatus::OutOfBounds;
                break;
            }
            if (status != TrackStatus::Tracked)
                break;

            flow_x = gx * scale;
            flow_y = gy * scale;
        }

        results.push_back({static_cast<float>(pt.x + flow_x), static_cast<float>(pt.y + flow_y), status});
    }
    return results;
}

}  // namespace branes::cv

#endif  // BRANES_CV_KLT_HPP
