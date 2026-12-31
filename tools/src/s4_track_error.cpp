// SPDX-License-Identifier: MIT
//
// s4_track_error — the S4 front end scored against ground truth, with no filter
// in the loop. Runs VioEstimator's own front-end stage on a EuRoC sequence,
// triangulates every track over a clone-window span from the GROUND-TRUTH camera
// poses, and reports the reprojection residual in pixels: the σ the filter's R
// has to describe, and the outlier share its χ² gate has to absorb.
//
//   s4_track_error --dataset MAV0 [--window 11] [--set K=V,...]
//
// Set keys: levels, window_half, fast, features, min_dist, fb, ransac, clip.

#include <branes/cv/image_io.hpp>
#include <branes/sdk/euroc/asl_replay.hpp>
#include <branes/sdk/msckf/stages/s4_frontend.hpp>
#include <branes/tools/euroc_cam0.hpp>
#include <branes/tools/parse_number.hpp>
#include <branes/tools/track_error.hpp>

#include <cstdint>
#include <cstdio>
#include <exception>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

int main(int argc, char** argv) {
    namespace s4 = branes::sdk::msckf::stages::s4_frontend;
    std::string dataset;
    std::size_t window = 11;
    branes::sdk::FrontendParams fe;
    try {
        for (int i = 1; i < argc; i += 2) {
            const std::string k = argv[i];
            if (i + 1 >= argc)
                throw std::invalid_argument(k + " needs a value");
            const std::string v = argv[i + 1];
            if (k == "--dataset")
                dataset = v;
            else if (k == "--window")
                window = static_cast<std::size_t>(branes::tools::to_integer(k, branes::tools::parse_number(k, v), 3));
            else if (k == "--set") {
                std::stringstream ss(v);
                std::string kv;
                while (std::getline(ss, kv, ',')) {
                    const auto eq = kv.find('=');
                    if (eq == std::string::npos)
                        throw std::invalid_argument("--set: '" + kv + "' is not KEY=VALUE");
                    const std::string key = kv.substr(0, eq);
                    const double x = branes::tools::parse_number("--set " + key, kv.substr(eq + 1));
                    if (key == "levels")
                        fe.pyramid_levels = branes::tools::to_integer(key, x, 1, 16);
                    else if (key == "window_half")
                        fe.klt.window_half = branes::tools::to_integer(key, x, 1, 100);
                    else if (key == "fast")
                        fe.fast_threshold = x;
                    else if (key == "features")
                        fe.target_features = static_cast<std::size_t>(branes::tools::to_integer(key, x, 1));
                    else if (key == "min_dist")
                        fe.min_feature_distance = x;
                    else if (key == "fb")
                        fe.fb_max_residual = x;
                    else if (key == "ransac")
                        fe.ransac_threshold_px = x;
                    else if (key == "clip")
                        fe.klt.clip_window = x != 0.0;
                    else if (key == "light")
                        fe.klt.brightness_invariant = x != 0.0;
                    else
                        throw std::invalid_argument("unknown --set key " + key);
                }
            } else
                throw std::invalid_argument("unknown flag " + k);
        }
        const auto images = branes::sdk::euroc::parse_images(dataset);
        const auto gt = branes::sdk::euroc::parse_groundtruth<double>(dataset);
        const auto cam = branes::tools::euroc_cam0<double>();
        branes::tools::TrackErrorMeter meter(
            gt, cam.intrinsics, branes::math::lie::SE3<double>(cam.R_imu_cam, cam.p_imu_cam), window);
        s4::FrontendState st;
        for (const auto& im : images) {
            const auto img = branes::cv::read_png(im.path);
            const auto r = s4::track<double>(st, std::as_const(img).view(), fe, cam.intrinsics);
            meter.add(im.t_s, r.observations);
        }
        const auto s = meter.finish();
        if (s.tracks == 0 && s.failed == 0)
            throw std::runtime_error("no track could be scored: no images inside the ground truth?");
        std::printf(
            "tracks %zu failed %zu obs/track %.1f | track rms px: median %.2f p90 %.2f | rms>3px or failed %.1f%% | "
            "inlier rms %.2f px\n",
            s.tracks,
            s.failed,
            s.mean_length,
            s.median_px,
            s.p90_px,
            100.0 * s.outlier_share,
            s.inlier_rms_px);
    } catch (const std::exception& e) {
        std::cerr << "s4_track_error: " << e.what() << "\n";
        return 2;
    }
    return 0;
}
