// SPDX-License-Identifier: MIT
//
// s7_slam_features — study stage in isolation: SLAM-feature update (scaffold).
//
// Prints the stage contract (pre/post-conditions + native-unit assessments).
// The stage itself is shipped (sdk/msckf/stages/s7_slam_features.hpp) and tested
// by tests/sdk/msckf_slam_features.cpp and tests/sdk/calibration_probe.cpp; this
// tool has no probe of its own yet. See docs/pipeline/canonical-pipeline.md.

#include <branes/tools/vio_stage_contracts.hpp>

int main(int argc, char** argv) {
    const auto pl = branes::tools::pipeline();
    return branes::tools::run_scaffold(argc, argv, branes::tools::kS7, &pl);
}
