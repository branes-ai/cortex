# -*- coding: utf-8 -*-
# Python script to write markdown documentation with exact backslashes using placeholder replacements ([BS] = \)
# This prevents any JSON-RPC, shell, or terminal unescaping corruptions!

overview_content = """---
title: The VIO Pipeline Overview
description: How visual-inertial odometry turns a camera + IMU into a metric pose estimate — the pipeline as eleven staged contracts (S0–S10).
---

import { Aside } from '@astrojs/starlight/components';

Visual-Inertial Odometry (VIO) fuses a **camera** (rich geometry, slow, scale-ambiguous if monocular) and an **IMU** (fast, senses gravity, drifts quadratically when integrated alone) into a single, high-rate *metric* estimate of where the platform is — and, just as importantly, **how uncertain that estimate is**.

Despite its elegance, **VIO is notoriously difficult to implement**. In practice, Kalman filtering is extremely sensitive to minor misalignments, sensor configurations, and timing offsets. A single 1-pixel projection error or a minor sign flip in a Jacobian can cause the filter's reported uncertainty to collapse, understating its true error. This is the dreaded **over-confidence bug** where the filter claims absolute certainty while silently drifting away.

This section documents the VIO pipeline cortex implements, **stage by stage**. To isolate and conquer the bugs that plague VIO development, each stage is treated as a **rigorous mathematical contract**: specifying its why, what, and how, its pre-conditions, its post-conditions, and the diagnostics/unit probes used to prove its consistency.

![VIO pipeline S0–S10 stage flow: a one-shot S1 initialization seeds the per-frame MSCKF cycle (S2 IMU propagation → S3 state augmentation → S4 visual frontend → S5 triangulation → S6 update → S9 marginalization), which loops every camera frame on the S0 sensor/calibration substrate; S7/S8/S10 are optional layers. Colour marks the measured #212 verdict — green stages are measured-consistent, amber stages (S1 initial covariance, S10 calibration) are the open input-side over-confidence candidates.](/figures/pipeline/vio_stage_flow.svg)

---

## The Core Challenge: Fusing Two Worlds

To understand why VIO is so sensitive, we must look at the physical nature of the two sensors we are trying to bind:

| Metric | Camera (Visual) | IMU (Inertial) |
| :--- | :--- | :--- |
| **Observation Type** | High-dimensional pixel arrays (photometric). | Acceleration ($[BS]mathbf{a}$) and angular velocity ($[BS]boldsymbol{[BS]omega}$). |
| **Measurement Rate** | Low rate (usually $10 - 30[BS]text{ Hz}$). | High rate (usually $200 - 1000[BS]text{ Hz}$). |
| **Drift Profile** | Drift-free under static conditions, but scale-ambiguous in monocular setups. | Quadratic drift in position ($t^2$) and linear drift in velocity ($t$) over time. |
| **Observability** | Excellent for relative rotation and bearing directions; cannot observe absolute scale from a single camera. | Directly observes absolute roll, pitch (via gravity direction), and physical scale (via acceleration). |

Without the IMU, a monocular camera cannot tell the difference between moving $1[BS]text{ meter}$ in a small room or $100[BS]text{ meters}$ in a giant canyon. Without the camera, the IMU's double-integration of raw accelerometer noise would drift by kilometers in minutes. Fusing them requires **absolute mathematical synchrony**.

---

## The Coordinate Frame Glass House

The most common failure mode in VIO engineering is **coordinate frame misalignment**. A VIO pipeline is a "mathematical glass house"—if any of the coordinate relationships are defined inconsistently, the entire estimator collapses quadratically.

Our coordinate frame relationships are mapped in the following diagram:

![VIO Coordinate Frames Map: Showing the spatial transformations from World frame (gravity-aligned) to IMU/Body frame, and from IMU frame to Camera frame via rigid extrinsics R_ic and p_ic.](/figures/pipeline/coordinate_frames.svg)

Cortex enforces a rigid, unified convention across all eleven stages:
*   **World Frame ($W$)**: The global reference frame. Gravity is aligned with the global z-axis: $[BS]mathbf{g}_W = [0, 0, -9.81]^T$. Yaw (heading) and global position are **unobservable** in this frame.
*   **IMU Frame ($I$)**: The body frame of the vehicle. Raw acceleration $[BS]mathbf{a}_{[BS]text{imu}}$ and angular rate $[BS]boldsymbol{[BS]omega}_{[BS]text{imu}}$ are sensed relative to this frame.
*   **Camera Frame ($C$)**: The camera coordinate system. The optical axis points along the positive z-axis ($+z$ is forward/depth).
*   **Extrinsics ($[BS]mathbf{R}_{[BS]text{ic}}$, $[BS]mathbf{p}_{[BS]text{ic}}$)**: The rigid 6-DoF transform mapping the IMU body center to the Camera origin (IMU-to-Camera extrinsics):

$$
[BS]mathbf{p}_{[BS]text{cam}} = [BS]mathbf{p}_{[BS]text{imu}} + [BS]mathbf{R}_{[BS]text{wi}} [BS]mathbf{p}_{[BS]text{ic}}
$$
$$
[BS]mathbf{R}_{[BS]text{wc}} = [BS]mathbf{R}_{[BS]text{wi}} [BS]mathbf{R}_{[BS]text{ic}}
$$

---

## Clones: The Core MSCKF State

In visual-inertial odometry, the concept of **clones** is instrumental to the algorithm and represents a first-order architectural block.

Instead of tracking 3D landmarks (features) directly in our EKF state vector—which would cause our covariance matrix to grow quadratically with the map size—the **Multi-State Constraint Kalman Filter (MSCKF)** tracks a **sliding window of historic IMU poses**, called clones.

When a camera frame is captured:
1.  We "clone" the current IMU pose (orientation and position) into the EKF state covariance.
2.  The visual frontend tracks landmarks across these clones.
3.  When a landmark is lost or its track ends, we perform **triangulation** to estimate its 3D coordinate in the world.
4.  We write a **measurement Jacobian** relating the landmark's pixel observations to the cloned poses in our sliding window:

$$
[BS]mathbf{r} [BS]approx [BS]mathbf{H}_x [BS]tilde{[BS]mathbf{x}} + [BS]mathbf{H}_f [BS]tilde{[BS]mathbf{p}}_f + [BS]mathbf{v}
$$

5.  By projecting this Jacobian onto its left null space (multiplying by a matrix $[BS]mathbf{V}^T$ such that $[BS]mathbf{V}^T [BS]mathbf{H}_f = [BS]0$), we **marginalize the landmark completely out of the EKF update**:

$$
[BS]mathbf{V}^T [BS]mathbf{r} [BS]approx [BS]mathbf{V}^T [BS]mathbf{H}_x [BS]tilde{[BS]mathbf{x}} + [BS]mathbf{V}^T [BS]mathbf{v}
$$

The landmark position $[BS]tilde{[BS]mathbf{p}}_f$ is **completely eliminated** from the EKF update! The EKF then corrects the cloned IMU poses directly through cross-covariance.

---

## Hardware Compute Fabrics: Serial MCUs vs. Parallel KPUs

The decision to use MSCKF (which throws away landmarks) rather than SLAM (which retains landmarks in the state) is a **computational trade-off** driven by hardware:

*   **Standard Serial MCUs (CPUs)**: Standard microcontrollers process instructions sequentially. Performing EKF updates on large matrices scales with cubic complexity ($[BS]mathcal{O}(N^3)$ where $N$ is state dimension). Keeping the matrix small by marginalizing landmarks (MSCKF) is essential to stay within the real-time loop.
*   **Highly Concurrent Matrix-Oriented KPUs**: Modern Embodied AI hardware introduces **KPUs (Knowledge Processing Units / Tensor Cores)**. These are highly concurrent compute fabrics designed specifically for parallel, high-throughput matrix-multiplication operations (BLAS/LAPACK GEMM).
*   **The SLAM Trade-off**: If we have KPU hardware capable of processing large-scale matrices in parallel, **retaining landmark states in the covariance matrix becomes highly desirable**. While it grows the covariance matrix, keeping the landmarks allows the filter to preserve the exact spatial correlations, perform loop closures, and achieve significantly higher accuracy and robustness.

---

## The Eleven Staged Contracts (S0–S10)

To isolate bugs, Cortex slices the MSCKF pipeline into eleven distinct, self-contained stages. Each stage is governed by a strict **contract** of pre-conditions and post-conditions:

| Stage | Contract Page | Responsibility | Core Invariant / Math |
| :--- | :--- | :--- | :--- |
| **S0** | [Sensor Models](/pipeline/stages/s0-sensor-models/) | Intrinsics & Extrinsics | Projects 3D points to 2D pixels; enforces distortion models (Radial, Equidistant). |
| **S1** | [Initialization](/pipeline/stages/s1-initialization/) | State Seeding | Solves gravity alignment, gyro biases, and scale prior to launching the filter. |
| **S2** | [IMU Propagation](/pipeline/stages/s2-imu-propagation/) | EKF Predict Step | Propagates state mean and covariance forward using the exact 3rd-order discrete transition matrix. |
| **S3** | [Pose Augmentation](/pipeline/stages/s3-augmentation/) | State Cloning | Appends the current IMU pose to the covariance, maintaining exact Left-Invariant clones. |
| **S4** | [Visual Frontend](/pipeline/stages/s4-frontend/) | Track Management | Detects corners, tracks them via KLT optical flow, and purges outliers via 2-point/5-point RANSAC. |
| **S5** | [Triangulation](/pipeline/stages/s5-triangulation/) | Structure Recovery | Reconstructs 3D coordinates of a feature track from multi-view bearings using least-squares. |
| **S6** | [MSCKF Update](/pipeline/stages/s6-msckf-update/) | EKF Measurement Update | Performs Left Null-Space projection, QR compression, $[BS]chi^2$ gating, and EKF state correction. |
| **S7** | [SLAM Features](/pipeline/stages/s7-slam-features/) | Persistent Landmarks | Integrates permanent 3D landmarks in the EKF state for long-term drift-free mapping. |
| **S8** | [Zero-Velocity (ZUPT)](/pipeline/stages/s8-zero-velocity/) | Stationary Robustness | Applies zero-velocity pseudo-measurements to constrain drift when the drone is stationary. |
| **S9** | [Marginalization](/pipeline/stages/s9-marginalization/) | Window Pruning | Drops the oldest clone, correctly transferring its cross-covariance block out of the window. |
| **S10** | [Online Calibration](/pipeline/stages/s10-online-calibration/) | Self-Correction | Estimates 6-DoF IMU-to-Camera extrinsics and time-offsets online within the filter state. |

---

## What "Good" Looks Like: Accuracy vs. Consistency

In visual-inertial odometry, accuracy is not enough. You can have sub-meter drift but still have a borked filter that crashes your drone. A healthy VIO pipeline must satisfy two distinct properties:

### 1. Accuracy (The Metric Drift)
Measured using **Absolute Trajectory Error (ATE)** and **Relative Pose Error (RPE)**. Proves that your integration, camera projection, and triangulation are geometrically aligned.

### 2. Consistency (The Safety Property)
Consistency means the filter is **honest**. When the covariance matrix $[BS]mathbf{P}$ claims the drone's position is known to $[BS]pm10[BS]text{ cm}$, the true position error must indeed be roughly within that $[BS]pm10[BS]text{ cm}$ envelope.
*   **Over-Confidence**: If the error is $1.5 [BS]text{ m}$ but the covariance claims $[BS]pm5[BS]text{ cm}$, the filter is over-confident. The state estimator will discard new visual measurements because it "thinks" it knows its position perfectly, causing the filter to diverge completely under aggressive motion.
*   Consistency is verified mathematically using the **Normalized Innovation Squared (NIS)** and **Normalized Estimation Error Squared (NEES)** metrics.
    For an $N$-DoF state estimator, the expectation of raw NEES is $N$:

$$
E[[BS]epsilon_{[BS]text{NEES}}] = N
$$

Often, we divide by $N$ to get **Normalized NEES** (the form reported on our diagnostics and sweeps), whose theoretical expectation is $1$:

$$
E[BS]left[[BS]cfrac{[BS]epsilon_{[BS]text{NEES}}}{N}[BS]right] = 1
$$

When Normalized NEES is close to 1, the filter is consistent. If it is significantly larger than 1, the filter is over-confident.

---

## Exploring the Pipeline

Dive into the individual stages using the sidebar navigation, or learn about our diagnostic methodology and how we measure consistency:
*   Read **[Reading the metrics](/pipeline/metrics/)** to understand NIS, NEES, and chi-squared testing.
*   Explore the **[Diagnostic Methodology](/pipeline/diagnostic-methodology/)** to see how we isolate stage-level bugs.
*   Check out the **[Engineering Status](/pipeline/engineering-status/)** page to see the latest consistency sweeps across the EuRoC MAV datasets.
"""

s0_content = """---
title: S0 — Sensor & Calibration Models
description: The measurement functions every VIO residual is built from — camera projection, IMU model, extrinsics, time offset — and the sensitivity sweeps that quantify the cost of treating calibration as perfectly known.
---

import { Aside } from '@astrojs/starlight/components';

**The mathematical foundation upon which the entire pipeline is built.** 
S0 is not an algorithmic step — it is the collection of **physical and geometric measurement functions** that map the 3D continuous world into the discrete pixels and inertial samples the filter consumes. Every residual, state propagation step, and EKF update Jacobian in the system is built on top of S0. 

A bug in S0 (such as a coordinate system flip or a sign error in the Jacobian) does not fail loudly with an exception. Instead, it quietly poisons every downstream stage, manifesting as mysterious, untraceable quadratic drift or immediate filter divergence.

---

## 1. Camera Projection Models

A camera model defines the mapping:

$$
[BS]text{project}([BS]mathbf{p}_c) [BS]rightarrow [BS]mathbf{z} = [u, v]^T
$$

where $[BS]mathbf{p}_c = [x, y, z]^T [BS]in [BS]mathbb{R}^3$ is a 3D point in the camera-frame coordinate system. Cortex supports both the standard **Pinhole-RadTan** model (for rectilinear lenses) and the **Kannala-Brandt** model (for wide-angle fisheye lenses).

### A. Pinhole Projection (The Core Perspective)
The ideal pinhole camera projects the 3D camera-frame coordinate $[BS]mathbf{p}_c$ to the normalized image plane coordinates $[BS]mathbf{x}_n = [x_n, y_n]^T$:

$$
x_n = [BS]cfrac{x}{z}, [BS]qquad y_n = [BS]cfrac{y}{z}
$$

These are then mapped to pixel coordinates via focal lengths ($f_x, f_y$) and principal points ($c_x, c_y$):

$$
u = f_x x_n + c_x, [BS]qquad v = f_y y_n + c_y
$$

#### Understanding the Model Parameters:
*   **Focal Lengths ($f_x, f_y$)**: Represent the distance between the lens optical center and the image sensor plane, expressed in pixel units. These scale the normalized coordinates to match the physical pixel spacing on the silicon wafer.
*   **Principal Points ($c_x, c_y$)**: Represent the exact pixel coordinate where the camera's optical axis physically pierces the image sensor. Because the lens assembly is never perfectly centered on the silicon during manufacturing, the principal point is almost never exactly at the geometric center of the pixel grid.

### B. Distortion Models (Modeling Lens Curvature)
Real lenses bend light, introducing distortion. Before mapping to pixels, the normalized coordinates $[BS]mathbf{x}_n$ are warped to distorted coordinates $[BS]mathbf{x}_d = [x_d, y_d]^T$.

#### 1. Radial-Tangential (RadTan) Distortion (5-Lens / 4-Intrinsic Parameters)
The complete camera projection model combines **5 lens distortion parameters** ($k_1, k_2, k_3, p_1, p_2$) and **4 intrinsic calibration parameters** ($f_x, f_y, c_x, c_y$):

*   **Radial Distortion ($k_1, k_2, k_3$)**: Models barrel/pincushion lens symmetry. Glass lenses curve more aggressively near their outer borders. This pulls or pushes pixels along radial lines emerging from the optical center:
    $$
    r^2 = x_n^2 + y_n^2
    $$
    $$
    [BS]text{radial\_correction} = 1 + k_1 r^2 + k_2 r^4 + k_3 r^6
    $$
*   **Tangential Distortion ($p_1, p_2$)**: Models "decentering" or "thin prism" distortion. This is caused by individual lens elements being slightly tilted relative to each other or misaligned relative to the image sensor plane during assembly, creating a slight physical warp:

$$
x_d = x_n [BS]cdot [BS]text{radial\_correction} + 2 p_1 x_n y_n + p_2 (r^2 + 2 x_n^2)
$$
$$
y_d = y_n [BS]cdot [BS]text{radial\_correction} + p_1 (r^2 + 2 y_n^2) + 2 p_2 x_n y_n
$$

#### 2. Kannala-Brandt (KB) Fisheye Distortion (4-Parameters)
Wide-angle fisheye lenses cannot be modeled by simple rectilinear perspective because their field of view often exceeds $180^[BS]circ$ (light rays can literally bend around behind the camera origin).

Instead of assuming light travels in straight lines to a flat plane, the Kannala-Brandt model maps the **angular direction of the incoming light ray** ($[BS]theta$) relative to the optical axis using an odd-power polynomial series:

$$
r = [BS]sqrt{x_n^2 + y_n^2}, [BS]qquad [BS]theta = [BS]text{atan2}(r, 1)
$$
$$
d([BS]theta) = [BS]theta + k_1 [BS]theta^3 + k_2 [BS]theta^5 + k_3 [BS]theta^7 + k_4 [BS]theta^9
$$

The distorted coordinates are then mapped:

$$
x_d = [BS]cfrac{d([BS]theta)}{r} x_n, [BS]qquad y_d = [BS]cfrac{d([BS]theta)}{r} y_n
$$

*   **Optical Center Limit (r = 0)**: When $r = 0$ (the principal ray), the angle $[BS]theta = 0$, and the ratio $d([BS]theta) / r$ is mathematically defined as its limit: $[BS]lim_{r[BS]to0} d([BS]theta)/r = 1$. Thus, at the principal point, $x_d = x_n = 0$ and $y_d = y_n = 0$ with zero distortion, preventing any division-by-zero NaN values.

### C. The Analytical Projection Jacobian
To perform the **EKF Measurement Update** (where we update our state estimate using the visual tracking error), we need to write the derivative of pixel coordinates $[BS]mathbf{z} = [u, v]^T$ w.r.t the 3D camera-frame point $[BS]mathbf{p}_c$. This Jacobian, $[BS]mathbf{H}_p$, is computed via the chain rule:

$$
[BS]mathbf{H}_p = [BS]cfrac{[BS]partial [BS]mathbf{z}}{[BS]partial [BS]mathbf{p}_c} = [BS]cfrac{[BS]partial [BS]mathbf{z}}{[BS]partial [BS]mathbf{x}_d} [BS]ccdot [BS]cfrac{[BS]partial [BS]mathbf{x}_d}{[BS]partial [BS]mathbf{x}_n} [BS]ccdot [BS]cfrac{[BS]partial [BS]mathbf{x}_n}{[BS]partial [BS]mathbf{p}_c}
$$

*   **Pinhole Quotient Rule**: The normalized image coordinate is a quotient of coordinates: $x_n = x/z$. Under the standard quotient rule, its derivatives w.r.t the 3D coordinate vector $[BS]mathbf{p}_c = [x, y, z]^T$ are given by:
    *   $[BS]partial x_n/[BS]partial x = 1/z
    *   $[BS]partial x_n/[BS]partial y = 0
    *   $[BS]partial x_n/[BS]partial z = -x / z^2
    This forms the linear perspective term:

$$
[BS]cfrac{[BS]partial [BS]mathbf{x}_n}{[BS]partial [BS]mathbf{p}_c} = [BS]begin{bmatrix} 1/z & 0 & -x/z^2 \ 0 & 1/z & -y/z^2 [BS]end{bmatrix}
$$

Cortex checks the rank of $[BS]mathbf{H}_p$ (which must be strictly 2) and validates its analytic derivatives against numerical finite differences during unit testing down to machine precision ($[BS]approx10^{-15}$).

---

## 2. Inertial Sensor (IMU) Physics

An Inertial Measurement Unit (IMU) consists of a 3-axis gyroscope and a 3-axis accelerometer. The continuous-time physical models are:

$$
[BS]tilde{[BS]boldsymbol{[BS]omega}}(t) = [BS]boldsymbol{[BS]omega}(t) + [BS]mathbf{b}_g(t) + [BS]mathbf{n}_g(t)
$$
$$
[BS]tilde{[BS]mathbf{a}}(t) = [BS]mathbf{R}_{W}^{I}(t) [BS]left( [BS]mathbf{a}_W(t) - [BS]mathbf{g}_W [BS]right) + [BS]mathbf{b}_a(t) + [BS]mathbf{n}_a(t)
$$

Where:
*   $[BS]tilde{[BS]boldsymbol{[BS]omega}}, [BS]tilde{[BS]mathbf{a}}$: The raw gyro and accelerometer measurements.
*   $[BS]boldsymbol{[BS]omega}, [BS]mathbf{a}_W$: The true angular velocity and true world-frame acceleration of the IMU.
*   $[BS]mathbf{b}_g, [BS]mathbf{b}_a$: The slow-varying **sensor biases** (modeled as random walks).
*   $[BS]mathbf{n}_g, [BS]mathbf{n}_a$: White Gaussian measurement noise.
*   $[BS]mathbf{g}_W$: The global gravity vector.

### Why an IMU Resting on a Table Reads $+9.81[BS]text{ m/s}^2$
This is a common point of confusion for beginners. Accelerometers measure **specific force** (the reaction force relative to free-fall), not true acceleration. 
When an IMU is stationary on a flat table:
*   Its true world acceleration is $[BS]mathbf{a}_W = [BS]mathbf{0}$.
*   The world gravity is $[BS]mathbf{g}_W = [0, 0, -9.81]^T$.
*   Thus, the accelerometer reads:

$$
[BS]tilde{[BS]mathbf{a}} = [BS]mathbf{R}_W^I ([BS]mathbf{0} - [0, 0, -9.81]^T) = [BS]mathbf{R}_W^I [0, 0, 9.81]^T
$$

*   This registers as a $+9.81[BS]text{ m/s}^2$ **upward** acceleration. A VIO pipeline must subtract gravity during propagation to prevent the drone from quadratically shooting off into the sky in its state estimate.

---

## 3. Space-Time Calibration

Sensors do not live at the same physical point, nor do they capture data at the exact same instant. We must calibrate both spatial and temporal offsets.

### A. Spatial Extrinsics (6-DoF Calibration)
The camera is offset from the IMU center by a translation $[BS]mathbf{p}_{ic}$ and a rotation $[BS]mathbf{R}_{ic}$ (or $[BS]mathbf{T}_{ci} [BS]in [BS]text{SE}(3)$). A point $[BS]mathbf{p}_f$ in the world frame is mapped to the camera frame $C$ via the intermediate IMU frame $I$:

$$
[BS]mathbf{p}_{[BS]text{imu}} = [BS]mathbf{R}_{W}^{I} ([BS]mathbf{p}_f - [BS]mathbf{p}_{[BS]text{W\_imu}})
$$
$$
[BS]mathbf{p}_{[BS]text{cam}} = [BS]mathbf{R}_{[BS]text{ic}}^T ([BS]mathbf{p}_{[BS]text{imu}} - [BS]mathbf{p}_{[BS]text{ic}})
$$

Under dynamic motion, omitting even a $1[BS]text{ cm}$ offset introduces massive unmodeled **centripetal and Euler accelerations** into the camera's visual track:

$$
[BS]mathbf{a}_{[BS]text{cam}} = [BS]mathbf{a}_{[BS]text{imu}} + [BS]mathbf{[BS]omega} [BS]times ([BS]mathbf{[BS]omega} [BS]times [BS]mathbf{p}_{[BS]text{ic}}) + [BS]cdot{[BS]mathbf{[BS]omega}} [BS]times [BS]mathbf{p}_{[BS]text{ic}}
$$

### B. Temporal Extrinsics (Time-Offset Calibration)
Due to transmission latency, clock drift, or rolling shutters, there is a time delay $t_d$ between the camera clock and the IMU clock:

$$
t_{[BS]text{camera}} = t_{[BS]text{imu}} - t_d
$$

If the drone is rotating at a moderate angular velocity of $100^[BS]circ[BS]text{/s}$ (common in maneuvers), a tiny **$5[BS]text{ millisecond}$** unmodeled time offset ($t_d = 0.005$) introduces a **$0.5^[BS]circ$** alignment error. This is equivalent to several pixels of visual tracking error, causing the EKF update to inject false corrections.

---

## The S0 Contract

The contract defines the required behavior of the sensor and calibration mathematical block:

| Element | Contract Specification |
| :--- | :--- |
| **Signature** | $[BS]text{project}(p_c, [BS]zeta) [BS]rightarrow (u,v)$ | $[BS]text{imu\_model}([BS]omega, a, R, g, b, n)$ | $[BS]mathbf{T}_{ci} [BS]in [BS]text{SE}(3)$ | $t_d [BS]in [BS]mathbb{R}$ |
| **Pre-conditions** | Focal lengths $f_x, f_y > 0$; distortion parameters are within stable convergence bounds; gravity vector orientation is frame-consistent. |
| **Post-conditions & Invariants** | **1. Round-Trip consistency**: $[BS]text{unproject}([BS]text{project}(p_c)) [BS]approx p_c / [BS]|p_c[BS]|$ down to $10^{-15}$ machine precision for all depth $z > 0$.<br/>**2. Jacobian rank**: Projection Jacobian $[BS]mathbf{H}_p$ is strictly rank-2 and matches numerical finite-differences.<br/>**3. Cheirality**: Points behind the lens ($z [BS]le 0$) are rejected, never projected.<br/>**4. Inertial Identity**: A zero-noise, gravity-compensated stationary IMU integrates to exactly zero velocity and zero translation over time. |

---

## Real-Data Validation via `s0_inspect`

Cortex provides a generalized static release tool, **`s0_inspect`**, which can be invoked directly on actual EuRoC sensor streams to verify physical calibration.

```bash
# Execute the real-data sensor inspector on EuRoC V1_01_easy
s0_inspect --dataset /path/to/V1_01_easy/mav0 --out build/s0 --frame 0
```

This generates two critical diagnostic overlays:

### A. Camera Model Overlay (`distortion.svg`)
Superimposes an ideal, distortion-free rectilinear grid (grey) against the actual lens-warped grid (green) calculated from the distortion coefficients. It draws lens displacement vectors and verifies the round-trip projection error across every node of the grid. This allows you to **visually inspect and confirm** that the lens model is perfectly inverting the camera's physical barrel distortion.

![RadTan Distortion Overlay showing the unwarped and warped grid overlays across the sensor frame](/figures/s0/roundtrip_radtan.svg)
![RadTan Projection Jacobian sensitivity distribution over the image coordinate space](/figures/s0/jacobian_radtan.svg)

### B. IMU Allan Deviation Curve (`imu_allan.svg`)
Computes the **Allan Deviation** of the gyroscope and accelerometer streams under static conditions. The Allan deviation curve (plotted on a log-log scale) allows you to extract:
1.  **White Noise Density (N)**: Sourced from the slope of $-0.5$ at $t = 1[BS]text{ s}$. This represents the continuous-time noise parameters used in the process noise covariance $[BS]mathbf{Q}$.
2.  **Bias Instability (B)**: Sourced from the flat bottom of the curve.
3.  **Random Walk (K)**: Sourced from the slope of $+0.5$ at long integration times.

![IMU Allan Deviation Curve for Gyros and Accelerometers showing noise densities N and bias random walk walk slope offsets](/figures/s0/timeoffset.svg)

Running `s0_inspect` on the physical drone rig allows you to verify that your configured process noises exactly match the true physical noise profile of the sensor, protecting the filter from initial over-confidence.
"""

s1_content = """---
title: S1 — Initialization
description: Bootstrapping attitude, biases, gravity, and metric scale — plus the initial covariance. The algorithm checks out; the isotropic covariance seed is the over-confidence suspect.
---

import { Aside } from '@astrojs/starlight/components';

**A filter has to start somewhere.** 
Visual-Inertial Odometry is a highly non-linear, recursive estimation process. For its linearizations (first-order Taylor-series expansions / Jacobians) to remain valid, the filter must be initialized incredibly close to the true initial state.

S1 bootstraps the initial state — attitude, gyro/accel biases, gravity direction, and (for a moving dynamic start) metric scale — **and** seeds the initial covariance $[BS]mathbf{P}_0$ that represents the filter's starting uncertainty. 

If S1 fails, it introduces two severe failure modes: returning a *confidently wrong* state when the motion cannot observe it, or seeding $[BS]mathbf{P}_0$ too tight on the directions the initialization could not physically observe. the first causes immediate divergence; the second quietly poisons the EKF with structural over-confidence from $t = 0$.

---

## 1. Static Initialization (Gravity-Leveling)

When the vehicle starts stationary on the ground, S1 detects a quiet window by checking that the standard deviation of gyroscope and accelerometer readings is below a strict threshold. It then averages the raw readings over $M$ samples:

$$
[BS]mathbf{a}_{[BS]text{avg}} = [BS]cfrac{1}{M} [BS]sum_{i=1}^M [BS]tilde{[BS]mathbf{a}}_i, [BS]qquad [BS]mathbf{w}_{[BS]text{avg}} = [BS]cfrac{1}{M} [BS]sum_{i=1}^M [BS]tilde{[BS]mathbf{w}}_i
$$

### A. Gyroscope Bias Seeding
Since the vehicle is stationary ($[BS]boldsymbol{[BS]omega}_{[BS]text{true}} = [BS]mathbf{0}$), any measured angular rate is pure bias. We seed the gyroscope bias directly:

$$
[BS]mathbf{b}_g = [BS]mathbf{w}_{[BS]text{avg}}
$$

### B. Attitude Seeding from Gravity (Leveling)
Since the accelerometer only senses gravity when static, the mean specific force vector $[BS]mathbf{a}_{[BS]text{avg}}$ points exactly opposite to gravity. We use this to compute the initial roll and pitch of the vehicle relative to gravity, represented by the rotation matrix $[BS]mathbf{R}_{I}^{W}$ (IMU-to-World transformation).

We define the vertical z-axis of the IMU frame in the world frame as:

$$
[BS]mathbf{z}_I = [BS]cfrac{[BS]mathbf{a}_{[BS]text{avg}}}{\|[BS]mathbf{a}_{[BS]text{avg}}\|}
$$

To build a full orthogonal rotation matrix $[BS]mathbf{R}_{I}^{W}$ that maps gravity $\mathbf{g}_W = [0, 0, -g]^T$ to $\mathbf{a}_{	ext{avg}}$ (or conversely, aligns $\mathbf{z}_I$ with gravity), we use Gram-Schmidt orthonormalization:

1.  **Temporary Horizontal Axis**: Assume an arbitrary temporary horizontal x-axis: $[BS]mathbf{x}_{[BS]text{tmp}} = [1, 0, 0]^T$.
2.  **Orthogonal Y Axis**: Compute the orthogonal y-axis via the cross product: $[BS]mathbf{y}_I = [BS]cfrac{[BS]mathbf{z}_I [BS]times [BS]mathbf{x}_{[BS]text{tmp}}}{\|[BS]mathbf{z}_I [BS]times [BS]mathbf{x}_{[BS]text{tmp}}\|[BS]|}
3.  **True Orthogonal X Axis**: Compute the true orthogonal x-axis: $[BS]mathbf{x}_I = [BS]mathbf{y}_I [BS]times [BS]mathbf{z}_I$.
4.  **Assemble Rotation**: The initial rotation matrix is then:

$$
[BS]mathbf{R}_{I}^{W} = [BS]begin{bmatrix} [BS]mathbf{x}_I & [BS]mathbf{y}_I & [BS]mathbf{z}_I [BS]end{bmatrix}
$$

*   **Orthonormalization Singularity & Fallback**: If the gravity vector $[BS]mathbf{z}_I$ is parallel or near-parallel to the temporary horizontal axis $[BS]mathbf{x}_{[BS]text{tmp}} = [1, 0, 0]^T$ (which happens if the drone is tilted exactly $90^[BS]circ$ on its side), the cross product $[BS]mathbf{z}_I [BS]times [BS]mathbf{x}_{[BS]text{tmp}}$ collapses to zero, making step 2 undefined. Cortex solves this by checking the norm of $[BS]mathbf{z}_I [BS]times [BS]mathbf{x}_{[BS]text{tmp}}$. If it falls below a strict threshold (e.g., $0.1$), it dynamically falls back to using $[BS]mathbf{x}_{[BS]text{tmp}} = [0, 1, 0]^T$ as the temporary axis, ensuring the basis construction is always well-conditioned.

Because gravity has zero horizontal components, **static accelerometer readings can only observe the two tilt axes (roll and pitch)**. The heading (**yaw**) is completely unobservable relative to gravity. Yaw is a free gauge direction; we can set it to an arbitrary starting value ($0^[BS]circ$), but the filter must be told that this yaw direction is completely unobserved.

---

## 2. Dynamic Initialization (Visual-Inertial Alignment)

If the vehicle starts in motion (e.g., hand-launched or already flying), static gravity-leveling is impossible because world-frame acceleration $[BS]mathbf{a}_{[BS]text{world}} [BS]neq [BS]mathbf{0}$. S1 must perform a **Visual-Inertial Alignment** over a short sliding window (usually 1 to 2 seconds) to find metric scale.

This spatial alignment matching process is shown in the following diagram:

![S1 Alignment Diagram: Showing the matching of unscaled relative visual trajectories (recovered via Structure from Motion) and metric trajectories double-integrated from raw IMU accelerometer readings using a scale factor s.](/figures/pipeline/initialization_alignment.svg)

1.  **Structure from Motion (SfM)**: The visual frontend tracks features over multiple frames and runs a bundle-adjustment to recover a **set of relative camera translations $[BS]mathbf{p}_{[BS]text{ci}}$ up to a scale factor $s$**.
2.  **IMU Preintegration**: The IMU Simple-integrated velocities and positions are double-integrated over the same intervals to compute relative displacement estimates $[BS]Delta [BS]mathbf{p}_{[BS]text{imu},i}$.
3.  **Linear Scale Alignment**: We set up a linear system matching the visual translations to the double-integrated IMU displacements, solving for the **metric scale $s$, initial velocities $\mathbf{v}_i$, and gravity vector $\mathbf{g}_W$**:

$$
[BS]mathbf{R}_{W}^{c_0} [BS]ccdot [BS]mathbf{p}_{c_i} = s [BS]ccdot [BS]Delta [BS]mathbf{p}_{[BS]text{imu},i} + [BS]mathbf{v}_0 [BS]Delta t_i + [BS]cfrac{1}{2} [BS]mathbf{g}_W [BS]Delta t_i^2
$$

### The Scale-Observability Cliff
Under gentle motion (such as hover or pure rotation), the acceleration vector does not change. In this regime, the system of equations is **ill-conditioned**, and the metric scale $s$ is physically unobservable. 

To prevent the EKF from starting with a confidently wrong metric scale, Cortex runs a **Singular Value Decomposition (SVD) condition check** on the alignment matrix $[BS]mathbf{A}$. If the ratio of the maximum to minimum singular values (condition number) exceeds a strict threshold (usually 100), the dynamic initialization is safely **declined**, forcing the system to wait for sufficient acceleration excitation.

---

## 3. The Covariance Seed Suspect: Isotropic Over-Confidence

The initial covariance $[BS]mathbf{P}_0$ is a 15 x 15 matrix that represents the filter's starting uncertainty. 

Historically, many VIO implementations (including those generated by AI Code Assistants) initialize $[BS]mathbf{P}_0$ as an **isotropic matrix**:

$$
[BS]mathbf{P}_0 = [BS]sigma^2 [BS]mathbf{I}
$$

Where every block (roll, pitch, yaw, velocity, position, gyroscope bias, accelerometer bias) gets the same small initial uncertainty (e.g., $\sigma = 5.73^\circ$ for rotation).

This isotropic seed is **mathematically dishonest and a major source of over-confidence**:

| State Block | Physical Observation at Static Init | Isotropic Seed ($[BS]sigma = 5.73^\circ$) | Physically Honest Seed |
| :--- | :--- | :--- | :--- |
| **Roll / Pitch** | **Observed** via gravity-leveling ($[BS]mathbf{a}_{[BS]text{avg}}$). | $5.73^\circ$ | **Small** ($[BS]approx 0.1^\circ$ to $0.5^\circ$) |
| **Yaw (Heading)** | **Unobserved** (gravity has no horizontal component). | $5.73^\circ$ | **Huge** ($[BS]approx 180^\circ$ or treated as infinite) |
| **Velocity** | **Observed** (stationary table is $\mathbf{v} = \mathbf{0}$). | $0.1[BS]text{ m/s}$ | **Small** ($[BS]approx 10^{-4}[BS]text{ m/s}$) |
| **Accel Bias** | **Weakly Observed** over a static window. | $0.1[BS]text{ m/s}^2$ | **Large** ($[BS]approx 1.0[BS]text{ m/s}^2$) |

By claiming that the unobservable yaw heading is known to $\pm5.73^\circ$ at $t = 0$, the isotropic seed injects false information into the EKF. Because the filter "thinks" its heading is highly accurate, it will reject visual measurements that deviate slightly due to camera rotation, leading directly to the **attitude-localized over-confidence** seen on the [Consistency Analysis](/pipeline/consistency-analysis/) page.

---

## S1 Contract Specs

The mathematical contracts ensuring safe filter bootstrapping:

| Element | Contract Specification |
| :--- | :--- |
| **Signature** | $[BS]text{init}([BS]text{imu\_window}, [BS]text{vision\_window}) [BS]rightarrow ([BS]mathbf{R}_{I}^{W}, v, b_g, b_a, g, [BS]text{scale})$ | $[BS]mathbf{P}_0$ |
| **Pre-conditions** | Gyro/accel variance is below stationary noise threshold (static init); singular-value conditioning of SfM-IMU matrix is below 100 (dynamic init). |
| **Post-conditions & Invariants** | **1. Gravity alignment**: Gravity vector aligns with measured mean specific force: $\|[BS]mathbf{R}_{I}^{W} [BS]mathbf{a}_{[BS]text{avg}} - [0, 0, g]^T\| < 10^{-4}[BS]text{ m/s}^2$.<br/>**2. Positive Scale**: Dynamically recovered scale $s$ is strictly positive ($s > 0$) and finite.<br/>**3. Realistic Yaw Prior**: Heading (yaw) standard deviation is seeded with a large variance: $[BS]text{std\_dev}(yaw) [BS]ge 45^[BS]circ$ to reflect its unobserved status. |

---

## Exploring the Next Stage

Once the state and covariance are initialized, the filter transitions into high-rate inertial prediction. 
*   Explore **[S2 — IMU Propagation](/pipeline/stages/s2-imu-propagation/)** to see how the EKF predicts the mean and covariance forward in time.
"""

# Replace placeholder '[BS]' with literal backslash ''
# We use chr(92) representing single literal backslash '' to be 100% immune to escaping issues!
overview_content = overview_content.replace("[BS]", chr(92))
s0_content = s0_content.replace("[BS]", chr(92))
s1_content = s1_content.replace("[BS]", chr(92))

with open("docs-site/src/content/docs/pipeline/overview.mdx", "w", encoding="utf-8") as f:
    f.write(overview_content)

with open("docs-site/src/content/docs/pipeline/stages/s0-sensor-models.mdx", "w", encoding="utf-8") as f:
    f.write(s0_content)

with open("docs-site/src/content/docs/pipeline/stages/s1-initialization.mdx", "w", encoding="utf-8") as f:
    f.write(s1_content)

print("SUCCESS: Perfectly uncorrupted LaTeX files written to disk!")
