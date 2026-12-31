# Sensor calibration DFM

Visual-Inertial Odometry (VIO) is notoriously sensitive to calibration. Because VIO tight coupling integrates high-frequency IMU acceleration and angular velocity measurements ($\sim200\text{–}1000\text{ Hz}$) with lower-frequency camera frames ($\sim30\text{ Hz}$), even tiny errors can lead to catastrophic drift.

For instance, a $1^\circ$ error in extrinsic rotation between the camera and the IMU, or an incorrect lens distortion coefficient, will cause the state estimator to project gravity incorrectly into the visual frame. This introduces fake accelerations, causing the quadratic error propagation of the IMU double-integration to quickly blow up the trajectory.

To scale the production of 1,000+ robots without bottlenecking manufacturing or leaving a fragile system for the application vendor, the robotics industry uses a **multi-tiered calibration strategy** that transitions from automated factory setups to continuous online self-calibration.

---

## 1. Factory Floor Tier: Automated Calibration Cells

Neither the manual user nor the application vendor can be trusted with baseline calibration. Instead, manufacturers build automated, high-throughput calibration stations on the assembly line.

* **Intrinsic Calibration (Done Once):** Lens distortion, focal length, principal point ($f_x, f_y, c_x, c_y$), and IMU biases/scale factors are calculated using highly controlled environments. For cameras, robots are placed in front of automated screens displaying moving, specialized checkerboards or ChArUco boards.
* **Extrinsic Calibration (Baseline):** The rigid body transformation ($T_{imu}^{cam} \in SE(3)$) is roughly established by the CAD model, but manufacturing tolerances introduce variances. To lock this down, the robot is placed in an automated rig (often a multi-axis turntable or manipulated by an industrial robotic arm) inside an active calibration cage equipped with an external metrology system (like Vicon or OptiTrack laser trackers).

The robot is run through an automated excitation trajectory—spinning and tilting across all axes—to fully excite the IMU's accelerometers and gyroscopes while matching visual features. A closed-form solver computes the baseline intrinsics and extrinsics in a matter of minutes per unit, flashing the parameters directly to the robot's non-volatile memory before packaging.

---

## 2. Algorithmic Tier: Online State Estimation & Joint Filtering

Factory calibration represents a single point in time. In the real world, robots experience thermal expansion, structural vibrations, shocks (e.g., a drone landing hard), and component aging. The baseline factory calibration *will* drift.

To solve this, modern VIO pipelines do not treat extrinsic calibration parameters as static constants. Instead, they format them as **hidden states** within the estimation backend to achieve **online self-calibration**.

### Continuous-Time Optimization

In optimization-based VIO frameworks that calibrate online (VINS-Mono, for example, when configured to), the transformation matrix parameters ($R_{c}^{i}, p_{c}^{i}$) and the IMU time-offset ($\Delta t$) can be added directly to the state vector alongside the robot's position, velocity, and attitude:

$$\mathcal{X} = [x_k, v_k, R_k, b_a, b_g, \dots, R_{c}^{i}, p_{c}^{i}, \Delta t]$$

During the sliding-window Bundle Adjustment (BA), the solver actively minimizes both the visual reprojection errors and the IMU pre-integration errors simultaneously. If the camera physically sags by $0.5\text{ mm}$ due to heat, a solver with the extrinsics in its state can follow the change at runtime, as far as the motion makes them observable. Not every framework does this: ORB-SLAM3, for example, takes the camera-IMU extrinsics from the calibration file and keeps them fixed.

---

## 3. Deployment Tier: Targetless Auto-Calibration

When a sensor module must be completely replaced in the field, or if the robot has suffered a major physical jolt, running a factory-grade calibration is impossible. Industry relies on **targetless (or natural-scene) auto-calibration**.

As the robot moves naturally through its environment, the software searches for geometric invariants—such as dominant ground planes, structural perpendicular lines (Plücker coordinates), and semantic objects. By correlating the visual trajectory of natural features with the raw kinematics of wheel odometry or IMU acceleration over a short initialization phase (usually a few specific maneuvers like a figure-8 or gentle panning), the system re-converges onto highly accurate extrinsic parameters without ever needing a checkerboard.

---

## Summary of the Lifecycle Workflow

| Phase | Who Does It? | Method | Goal |
| --- | --- | --- | --- |
| **Manufacturing** | Silicon/Module Vendor | Automated test chambers, wafer-level trimming. | Factory sensor intrinsics (IMU scale factors, thermal compensation maps). |
| **Assembly** | Robot OEM | Automated robotic calibration cells, ChArUco target arrays, external motion captures. | Rigorous baseline extrinsics ($T_{sensor\_A}^{sensor\_B}$) and lens distortion profiles. |
| **Operation** | Robot Compute Engine | Joint-state estimators (EKF/Graph-SLAM Bundle Adjustment). | Micro-adjustments for thermal drift, vibration degradation, and temporal offsets ($dt$) in real time. |
| **Field Maintenance** | End User / Field App | Targetless auto-calibration routine during boot/initialization. | Macro-recovery if a sensor pod is swapped or physically impacted. |

By moving the heavy lifting to automated factory scripts and implementing algorithms that treat calibration as a fluid, real-time tracking problem rather than a static property, scaling to thousands of deployed units becomes highly manageable.

What specific edge case or deployment environment is causing you concern regarding calibration drift?