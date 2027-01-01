// SPDX-License-Identifier: MIT
//
// branes/sdk/vio_backend.hpp — the VIO backend abstraction.
//
// This is the seam between the visual-inertial *front end* (feature
// tracking, IMU buffering) and the *estimator backend* (MSCKF today,
// sliding-window optimization later). The front end produces
// backend-agnostic measurements — IMU samples and per-frame feature
// observations — and the backend consumes them through this interface
// and exposes the current navigation state. Swapping MSCKF for SW-opt
// must require no front-end change; see #33 (E3) for the topology.
//
// The interface is templated on the scalar so the whole estimator can
// be instantiated in double, float, or a Universal type (the math layer
// is already type-generic). Measurement and state structs are POD-ish
// value types — no ownership, no middleware (no Zenoh/ROS here; that
// lives in daemons/).
//
// Header-only, C++20.

#ifndef BRANES_SDK_VIO_BACKEND_HPP
#define BRANES_SDK_VIO_BACKEND_HPP

#include <branes/math/arithmetic.hpp>
#include <branes/math/lie/se3.hpp>

#include <array>
#include <cstdint>
#include <span>

namespace branes::sdk {

template <class T>
using Vec3 = std::array<T, 3>;

/// Minimal estimator configuration. This is a deliberately small,
/// typed POD seed — the unified YAML→POD config (E6, #69) will replace
/// and extend it. Backends read what they need and ignore the rest.
struct VioConfig {
    double gravity_magnitude = 9.81;      ///< m/s² (world −z is "down")
    double accel_noise_density = 2.0e-3;  ///< continuous-time σ_a
    double gyro_noise_density = 1.6e-4;   ///< continuous-time σ_g
    double accel_bias_random_walk = 3.0e-3;
    double gyro_bias_random_walk = 1.9e-5;
    /// S1 prior σ of the accelerometer bias at the seed, m/s² per axis (#609).
    /// A static window measures tilt and horizontal bias only as one sum, so
    /// the seed's P₀ correlates them (σ_tilt ≈ σ_ba / g) and the filter learns
    /// the bias as the platform rotates. 0.2 puts EuRoC's largest ground-truth
    /// bias (V1_01, 0.55 m/s²) inside 3σ. 0 restores the isotropic P₀
    /// of a static seed; the joint dynamic fit then keeps its own prior (0.2).
    double accel_bias_prior_sigma = 0.2;
    /// Visual measurement σ in normalized image coordinates — the MSCKF camera
    /// update's R. The default is 1 px at EuRoC's focal length (458 px); the
    /// front end's inliers measure 0.3–0.8 px against ground truth. The 4.6 px
    /// used before (0.01) hid the KLT's outliers and cost most of the accuracy.
    /// A camera with another focal length needs 1/f here.
    double camera_noise_normalized = 2.18e-3;
    /// The camera noise is isotropic in pixels, not in the undistorted
    /// coordinates the filter works in: weight each observation by the lens
    /// distortion's Jacobian. Off, features near the edge of a barrel-distorted
    /// image are trusted up to 1.9x (in σ, EuRoC) more than they deserve.
    bool noise_through_distortion = true;
    /// S5 parallax gate: reject a triangulation whose maximum inter-view parallax
    /// is below this many degrees (degenerate depth — see the S5 probe). Off (0):
    /// a gate drops every track of a slow start, so the filter runs on the IMU
    /// alone until the motion is fast, and first-estimates Jacobians do not
    /// survive the correction that follows. At 1° 11 of the 66 matched
    /// consistency-gate runs diverged.
    double min_parallax_deg = 0.0;
    /// S6d χ² gate significance: a feature track is rejected when its
    /// Mahalanobis distance is above the χ²₁₋α quantile for its residual
    /// dimension, so a consistent inlier passes with probability 1 − α (#481).
    /// At 0.05 and an honest R, a state slightly off rejects the good tracks that
    /// would correct it and never recovers (EuRoC V2_03 at 14 and 15 clones);
    /// at 0.01 it converges at every window from 10 to 15.
    double gate_alpha = 0.01;
    /// Use the original fixed gate, γ ≤ 5 per residual dimension, instead of the
    /// χ² quantile. For comparison runs only: it admits most 2σ-biased short
    /// tracks (#481).
    bool gate_per_dof = false;
    /// S10 calibration-uncertainty term: a camera↔IMU **extrinsic-rotation** σ (in
    /// degrees) folded into the visual measurement noise `R`, so the filter stops
    /// treating the calibration as perfectly known (the #212 over-confidence; the
    /// empirical "R×4 restores NEES" — see the S10 probe). Default 0 = disabled;
    /// ~1° (≈ the EuRoC extrinsic uncertainty) reproduces the R×4 variance
    /// inflation. Validate end-to-end before turning on
    /// (docs/pipeline/canonical-pipeline.md §S10).
    double calib_ext_rot_sigma_deg = 0.0;
    /// S10 online extrinsic calibration: estimate the camera↔IMU extrinsics
    /// `T_CI` as filter state (one 6-DoF block per camera) instead of trusting
    /// the configured value, so the filter *corrects* the calibration error
    /// rather than down-weighting vision (issue #332 — the principled fix for the
    /// #212 over-confidence, vs the blunt `calib_ext_rot_sigma_deg` R-term).
    /// Default false. The two priors below seed the block's initial covariance —
    /// how far the filter is allowed to move the calibration from the seed.
    bool estimate_extrinsics = false;
    double calib_ext_rot_prior_deg = 1.0;    ///< extrinsic-rotation prior σ (deg)
    double calib_ext_trans_prior_mm = 10.0;  ///< extrinsic-translation prior σ (mm)
    int num_cameras = 1;                     ///< 1 = mono, 2 = stereo
    int max_clones = 11;                     ///< MSCKF sliding-window length
    /// First-estimates Jacobians: linearize S2 and S6 (and S7) at each state's
    /// first estimate, so the updates give no spurious information along global
    /// yaw and position (State::fej).
    bool first_estimate_jacobians = true;
    /// Clone the frame, use its features, then drop the oldest clone. Off, the
    /// oldest clone and its features are used up before the new frame is
    /// cloned, so the pose reported at a frame lacks what its tracks through
    /// that frame say, and a landmark is initialized a frame late.
    bool update_after_clone = true;
    /// S7: how many long-lived features to keep in the state. A track that
    /// spans the whole clone window and is still seen moves into the state
    /// instead of being spent on one MSCKF update. 0 = pure MSCKF. Needs
    /// `first_estimate_jacobians`: a landmark is updated every frame, so
    /// without them it collects spurious yaw information every frame (the yaw
    /// σ fell to 1% of its value on matched noise). With them off, no landmark
    /// is created, whatever this says.
    int max_slam_landmarks = 50;
    /// Skip the stationary-window static init and bootstrap from the dynamic
    /// visual-inertial alignment instead. For a known moving start (the drone
    /// is already in motion at the first sample) the static check would only
    /// burn samples before timing out; preferring dynamic also lets the
    /// dynamic-init path be exercised on sequences that happen to contain an
    /// early quiet moment. The gravity-only timeout fallback still applies.
    bool prefer_dynamic_init = false;
    /// Dynamic init by one maximum-likelihood fit of the tracks and the IMU
    /// (sfm/joint_init.hpp, #628), which also gives the seed's covariance. Off:
    /// structure from motion first, then a linear alignment with the IMU, whose
    /// scale is biased low by the noise in the SfM poses. Kept for comparison
    /// and for the S1 bench's captures, which record that path's window.
    bool joint_dynamic_init = true;
    /// Feature-track noise (pixels, per image coordinate) that the dynamic
    /// init's SfM window gates its RANSAC on (#500). Converted to normalized
    /// units through camera 0's focal length. Kept apart from
    /// `camera_noise_normalized`, the filter's R, which is in normalized units.
    double init_track_sigma_px = 1.0;
    /// S8: while the IMU and the image both say the platform is at rest, apply
    /// a v = 0 pseudo-measurement each frame, and a gyro-bias one per 0.25 s IMU
    /// window, instead of cloning the frame and updating with its features (#600). At rest a monocular MSCKF has no
    /// parallax to hold the velocity: on EuRoC MH_01 it drifted to 1.6 m/s
    /// over a 22 s rest on the ground.
    bool zero_velocity_update = true;
    double zupt_velocity_sigma = 0.01;  ///< m/s, the v = 0 pseudo-measurement's σ per axis
    /// The image test: the median feature displacement over 5 frames must stay
    /// within this many pixels (camera 0). It is what tells rest from motion at
    /// a constant velocity, which the IMU cannot; a camera whose pixel is a
    /// normalized unit needs it scaled to match.
    double zupt_max_disparity_px = 1.0;
    /// rad/s: σ of the companion gyro-bias pseudo-measurement, the mean rate
    /// over the rest window. It holds the heading still at rest; without it
    /// EuRoC MH_02's rotation RPE is 2.94° rather than 0.95°.
    double zupt_gyro_bias_sigma = 0.001;
};

/// A single inertial sample, in the IMU frame. Timestamps are seconds.
template <math::Scalar T>
struct ImuMeasurement {
    double timestamp_s = 0.0;
    Vec3<T> angular_velocity{};     ///< rad/s (gyroscope)
    Vec3<T> linear_acceleration{};  ///< m/s² (accelerometer, incl. gravity)
};

/// One feature observation from the front end. Backend-agnostic: it
/// carries a tracker-assigned feature id (stable across frames), the
/// camera it was seen in, and the *pixel* coordinates. Whether the
/// backend triangulates, anchors, or null-space-projects the feature is
/// entirely its own concern — the front end never sees that choice.
template <math::Scalar T>
struct FrontendObservation {
    std::uint64_t feature_id = 0;
    std::uint32_t camera_id = 0;
    T u = T{0};  ///< pixel column
    T v = T{0};  ///< pixel row
};

/// Estimated navigation state: the body/IMU pose in the world frame plus
/// world-frame velocity, stamped. `T_world_imu` maps a point in the IMU
/// frame to the world frame.
template <math::Scalar T>
struct NavState {
    double timestamp_s = 0.0;
    math::lie::SE3<T> T_world_imu{};
    Vec3<T> velocity_world{};
};

/// Abstract VIO estimator backend. Implementations consume the
/// front end's IMU and camera streams and maintain the navigation state.
///
/// Lifecycle: `initialize` once, then an interleaved stream of
/// `process_imu` (high rate) and `process_camera` (frame rate);
/// `current_state` is callable at any time after initialization.
template <math::Scalar T>
class VioBackend {
public:
    using Scalar = T;

    VioBackend() = default;
    VioBackend(const VioBackend&) = default;
    VioBackend(VioBackend&&) = default;
    VioBackend& operator=(const VioBackend&) = default;
    VioBackend& operator=(VioBackend&&) = default;
    virtual ~VioBackend() = default;

    /// Configure the backend before any measurement is processed.
    virtual void initialize(const VioConfig& config) = 0;

    /// Ingest one inertial sample (propagation / preintegration input).
    virtual void process_imu(const ImuMeasurement<T>& imu) = 0;

    /// Ingest one camera frame's feature observations at `timestamp_s`.
    /// The span is borrowed for the duration of the call only.
    virtual void process_camera(double timestamp_s, std::span<const FrontendObservation<T>> obs) = 0;

    /// The most recent navigation-state estimate.
    [[nodiscard]] virtual NavState<T> current_state() const = 0;
};

}  // namespace branes::sdk

#endif  // BRANES_SDK_VIO_BACKEND_HPP
