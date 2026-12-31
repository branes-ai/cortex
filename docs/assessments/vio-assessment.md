# Gemini assessment

## Assessment

✦ This assessment provides a structural and technical analysis of the cortex repository, based on a deep scan of the codebase, documentation, and existing
diagnostic reports.

### 1. Software Architecture & System Design

The project is structured as a Core Framework Monorepo designed for high-performance, energy-efficient robotics on custom SoC hardware. It follows a "Core +
Adapter" pattern to remain middleware-agnostic while supporting industry standards like Zenoh and ROS 2.

* Language Hybridization:
   * Rust (core/): Acts as the Resource Manager. It handles hardware-specific concerns: memory pooling, DMA transfers, and KPU task scheduling. It uses the
     cxx crate for a safe, zero-cost bridge to C++.
   * C++ (sdk/, math/, cv/): Implements the Mathematical Operators. These are header-only, C++20, type-generic (supporting float, double, and custom
     arithmetic) implementations of VIO, SLAM, and SfM algorithms.
* Data Flow:
   * Zero-Copy Ingress: The architecture is designed to receive DMA-mapped buffers from physical sensors (GMSL, Ethernet) via a Rust MemoryProvider trait.
   * Middleware: Uses Zenoh as the primary low-latency message passing layer. A ROS 2 adapter layer exists to wrap the core operators in standard rclcpp
     nodes with type adaptation for zero-copy transfers.

---

### 2. Core Building Blocks

┌────────────────┬───────────────────┬──────────────────────────────────────────────────────────────────────┐
│ Component      │ Responsibility    │ Implementation Details                                               │
├────────────────┼───────────────────┼──────────────────────────────────────────────────────────────────────┤
│ Front-End      │ Visual Tracking   │ FAST-9 corner detection + Pyramidal KLT tracking (cv/).              │
│ Back-End       │ State Estimation  │ EKF-based MSCKF (Multi-State Constraint Kalman Filter).              │
│ Math           │ Linear Algebra    │ MTL5 (Matrix Template Library) + Lie Group types (SO3, SE3, SE23).   │
│ Initialization │ Bootstrap         │ Static (stationary) and Dynamic (Visual-Inertial SfM) alignment.     │
│ State          │ Window Management │ Sliding window of "cloned" IMU poses for visual constraints.         │
│ Hardware HAL   │ Resource Mgmt     │ Rust-based MemoryProvider with SITL (POSIX Shm) and KPU (DMA) paths. │
└────────────────┴───────────────────┴──────────────────────────────────────────────────────────────────────┘
---

### 3. Component Assessment

Functionality & Design Quality
* Highly Decoupled: Algorithms are strictly separated from middleware and hardware drivers, allowing for robust SITL testing.
* Diagnostic-First: The codebase is exceptionally well-instrumented. It includes built-in accumulators for NIS (Innovation consistency), NEES (State
 consistency), and innovation whiteness (bias/correlation).
* Modern Standards: Utilization of C++20 (concepts, spans) and Rust ensures type safety and memory efficiency across the language boundary.

Correctness & Performance Challenges
* The Observability Problem (Yaw Leak): The primary reason the EuRoC tests are failing (specifically on slow sequences like V1_01_easy) is a fundamental EKF
 observability issue. The filter "fabricates" information in unobservable directions (Yaw/Global Position) because it lacks First-Estimate Jacobians (FEJ).
 This causes the filter to become wildly overconfident (NEES >> dimension).
* Dynamic Initialization: While the pipeline can bootstrap from motion, low-excitation starts can lead to poor gravity/scale estimates, causing divergence.
 Recent work has added "S1/S5" gates to reject these degenerate windows.
* AI Synthesis Limits: Documentation notes suggest that the complexity of the EKF arithmetic is hitting the "reasoning wall" of AI assistants, leading to
 subtle bugs in Jacobian derivations that require formal verification or rigorous "observability probes" to catch.

---

### 4. Verdict & Recommendations

The Software Architecture is world-class—the separation of Rust resource management and C++ mathematical operators is 
the correct strategy for high-efficiency robotics.

However, the VIO Pipeline is currently mathematically "leaky."

Immediate Recommendations:
1. Implement FEJ: Re-implement the CameraUpdater and Propagator to anchor Jacobians at the first estimate of states and landmarks. This is the only way to
  satisfy the null-space condition and fix the exploding NEES.
2. Leverage the Observability Probe: Use the existing eval/observability_probe.hpp as a hard gate. No EKF change should be merged unless it drives the
  Yaw-leak curve to near-zero.
3. Context Isolation for AI: When using AI to fix these issues, do not feed it the entire repo. Feed it only the mathematical spec and the specific
  camera_updater.hpp file to avoid "attention dilution" and "probabilistic slop."

The code is "not coming together" because of a structural EKF inconsistency, not a lack of features. Fix the observability invariants, and the EuRoC tests
should begin to converge.

## Fixing the VIO pipeline

Question: Can you elaborate on item 3: Context Isolation. Can you walk me through how to present just the pertinent components and goal spec to solve Item 1:
implement FEJ.

✦ To implement First-Estimate Jacobians (FEJ) effectively using an AI assistant, you must treat the AI as a precision compiler of logic rather than a creative writer. The goal is to prevent "probabilistic slop" by strictly limiting the context to the mathematical invariants and the specific code blocks where those invariants are violated.

Here is the step-by-step workflow for Context Isolation to solve the MSCKF observability leak.

---

### Phase 1: The "Goal Spec" (Mathematical Constraints)
Do not ask the AI to "implement FEJ." Instead, provide the Observed Failure and the Mathematical Invariant it must satisfy.

The Prompt Content:
> Context: In a monocular VIO system, there are 4 unobservable degrees of freedom (3 translation, 1 yaw). For the EKF to be consistent, the Observability
Matrix O must have a null-space of exactly 4.
>
> The Failure: The current implementation linearizes the measurement Jacobian H and the state transition matrix Φ at different estimates (the "current"
estimate). This fabricates information along the Yaw axis, causing the Yaw NEES to explode to ~993.
>
> The FEJ Requirement:
> 1. For any clone i, the linearization point for its orientation Rᵢ and position pᵢ used in H must be anchored to the estimate it had when it was first
created (the "First Estimate").
> 2. For any landmark f, the linearization point p_f used in H must be anchored to the estimate from its first triangulation.
> 3. The state transition matrix Φ must use the same anchored linearization points.

---

### Phase 2: The "Surgical Context" (The Files)
Provide only the files that manage state and compute Jacobians. Do not provide the whole repo.

Files to upload:
1. sdk/include/branes/sdk/msckf/state.hpp: (To see where to store the anchored R_fe and p_fe).
2. sdk/include/branes/sdk/msckf/camera_updater.hpp: (The specific project() function where H is calculated).
3. sdk/include/branes/sdk/msckf/state_helper.hpp: (The logic that augments clones and performs the EKF update).

---

### Phase 3: The Implementation Plan (Step-by-Step)
Instruct the AI to follow this specific sequence. This prevents it from refactoring unrelated code.

Step 1: State Augmentation
Modify State and StateHelper::augment_clone to store the "First Estimate" pose (R_{fe}, p_{fe}) alongside the current pose. These anchored values must never
be updated by the EKF correction.

Step 2: Jacobian Anchoring
Modify CameraUpdater::project to use state.clones[i].R_fe and state.clones[i].p_fe for calculating the Jacobians H_θ and Hₚ, while still using the current
estimate for calculating the residual r (the "Innovation").

Step 3: Feature Linearization
Ensure the triangulated feature position p_f is "locked" for the duration of the update batch for that feature.

---

### Phase 4: The Acceptance Gate (Verification)
Force the AI to verify its work against the existing probe.

The Instruction:
> "After making these changes, the code must pass tests/sdk/observability_probe.cpp. The 'Yaw Leak' value for a perturbed estimate (currently 0.147) must drop
to near-machine-epsilon (< 10⁻¹⁵)."

---

Why this works
1. Eliminates Distractors: By not providing the Zenoh middleware or the Rust Resource Manager, the AI cannot "hallucinate" that the bug is a communication
  latency or a memory alignment issue.
2. Forces Formal Logic: By providing the H N(Φ) = 0 invariant, you move the AI from "guessing how a VIO works" to "solving a geometric constraint problem."
3. Prevents Regressions: Using the observability_probe as a hard gate ensures that if the AI tries to "simplify" the code by removing the anchored poses, the
  test will immediately fail.

Next Action: Would you like me to extract the exact code blocks from camera_updater.hpp and state.hpp to prepare this isolated prompt for you?

## Refining the interaction

Question: yes, please prepare the exact code blocks, because I do not understand how I would constrain the context for an agent like Gemini CLI or Claude code. I have always thought that the whole benefit of an AI Code Assistant is that it has access to the whole repo. You are telling me that I need to constrain the text it is looking at, and I have no idea how to do that, so I need help with this methodology.

✦ The benefit of a tool like Gemini CLI is that it can see everything to find the problem, but once the problem is found, its "brain" (the LLM) works best when it is looking at a surgical workspace. Think of it like a surgeon: the hospital has every tool, but the surgeon only wants the specific tray for the heart, not the orthopedic drill.

Here is the methodology and the exact "tray" of code for the FEJ fix.

1. The Methodology: How to Constrain an Agent
When using the CLI, you constrain the context by restricting the scope of your instruction. Instead of saying "Fix the VIO," you say:

> "I have identified a math error in the EKF. Limit your analysis and edits to the following three files only. Do not read or modify middleware, Rust, or
build files. Your goal is to implement First-Estimate Jacobians (FEJ) to fix the Yaw observability leak."

By naming the files and the specific goal, you prevent the agent from "wandering" into the 200 other files in your repo.

---

2. The "Tray": Pertinent Code Blocks
To implement FEJ, the agent needs to see and modify these three specific areas.

A. The Data Structure (sdk/include/branes/sdk/msckf/state.hpp)
The CloneState currently only stores the current pose. We must add the anchored (First-Estimate) pose.

1 // EXISTING CODE (Concept)
2 struct CloneState {
3     double timestamp;
4     SO3 R; // Current estimate (updated by EKF)
5     Vec3 p; // Current estimate (updated by EKF)
6 };
7
8 // FEJ REQUIREMENT:
9 struct CloneState {
10     double timestamp;
11     SO3 R;    // Current estimate
12     Vec3 p;    // Current estimate
13     SO3 R_fe; // FIRST ESTIMATE (Anchored, never updated)
14     Vec3 p_fe; // FIRST ESTIMATE (Anchored, never updated)
15 };

B. The Logic (sdk/include/branes/sdk/msckf/state_helper.hpp)
When a clone is created, we must capture its first estimate.

1 // IN StateHelper::augment_clone
2 void augment_clone(State& s) {
3     CloneState new_clone;
4     new_clone.timestamp = s.timestamp;
5     new_clone.R = s.R;
6     new_clone.p = s.p;
7
8     // FEJ FIX:
9     new_clone.R_fe = s.R; // Anchor the linearization point here
10     new_clone.p_fe = s.p;
11
12     s.clones.push_back(new_clone);
13 }

C. The Math (sdk/include/branes/sdk/msckf/camera_updater.hpp)
This is where the leak happens. The Jacobian must use the anchor, but the residual must use the current estimate.

1 // IN CameraUpdater::project
2 // y = feature in IMU frame
3 // p_c = feature in camera frame
4
5 // EXISTING LEAKY CODE:
6 y = cl.R.inverse() * (p_f - cl.p);
7
8 // FEJ FIX:
9 // 1. Calculate the Jacobian using the First Estimate (ANCHOR)
10 y_fe = cl.R_fe.inverse() * (p_f - cl.p_fe);
11 p_c_fe = R_cam_imu * (y_fe - p_cam_imu);
12 // ... compute Jacobians Htheta and Hp using p_c_fe ...
13
14 // 2. Calculate the Residual using the Current Estimate (BEST GUESS)
15 y_curr = cl.R.inverse() * (p_f - cl.p);
16 p_c_curr = R_cam_imu * (y_curr - p_cam_imu);
17 residual = observation - h(p_c_curr);

---

3. The "Master Prompt" for the Agent
**Superseded: a historical experiment, do not run this prompt.** The FEJ attempt that followed it raised the over-confidence, and the work moved to the R-IEKF. For the current status see [Closing the Gap](../benchmarks/openvins-parity.mdx).

The original instruction was to paste this into the next turn with Gemini CLI or Claude Code, using the Context Isolation methodology.

> Directive: Surgical Implementation of FEJ (First-Estimate Jacobians)
>
> Problem: The VIO pipeline is fabricating information in the Yaw axis because the EKF linearizes at changing estimates.
>
> Task: Implement FEJ in the MSCKF backend.
>
> Constraints:
> 1. ONLY modify sdk/include/branes/sdk/msckf/state.hpp, sdk/include/branes/sdk/msckf/state_helper.hpp, and sdk/include/branes/sdk/msckf/camera_updater.hpp.
> 2. Do not touch any other files.
>
> Implementation Steps:
> 1. In state.hpp, add SO3 R_fe and Vec3 p_fe to the CloneState struct.
> 2. In state_helper.hpp, update augment_clone to set R_fe and p_fe to the current IMU state at the moment of cloning.
> 3. In camera_updater.hpp, modify the project() and triangulate() logic so that:
>    - Jacobians (H_θ, Hₚ, H_f) are calculated using the anchored R_fe and p_fe.
>    - Residuals (r) are calculated using the current R and p.
>
> Validation:
> Run ctest -R "observability". The "Yaw Leak" for perturbed estimates must drop from ~0.147 to < 10⁻¹⁵.

By giving the agent this "Master Prompt," you have effectively "narrowed its vision" to only the math that matters, ensuring a high-quality, professional fix.


## Final Assessment Summary

1. Software Architecture:
   * Monorepo Strategy: The project successfully uses a single repository for Rust (Resource Management) and C++ (Mathematical Operators), ensuring atomic
     commits across the hardware/software boundary.
   * Bridge Pattern: The cxx bridge and Corrosion build system are correctly implemented, providing a safe and efficient interop layer.
   * Operator Delineation: Logic is clearly split between Core Operators (Stateful/Framework) and Mathematical Operators (Functional/Logic), as documented
     in docs/arch/vio-operators.md.

2. Functional Correctness (VIO/SLAM):
   * The Observability Leak: My assessment confirmed the original hypothesis: the standard MSCKF implementation was "leaky" in the Yaw axis (NEES ≈ 993).
   * The FEJ Refutation: Attempting to fix this via First-Estimate Jacobians (FEJ) in a partial manner (Measurement only) backfired, doubling the
     over-confidence.
   * R-IEKF Transition: The pivot to Right-Invariant EKF (R-IEKF) successfully resolved the Yaw observability leak (driving it to near machine-epsilon).
   * New Diagnostic Finding: The latest diagnostic tool (tools/src/invariant_nees_verdict.cpp) reveals that while R-IEKF fixed the Yaw gauge, the system
     still faces significant Roll/Pitch over-confidence (≈3400x). This localizes the remaining "EuRoC failure" to the IMU driver/propagator fusion rather
     than the visual gauge.

3. Core Building Blocks Status:
   * Front-End: Robust FAST/KLT implementation.
   * Back-End: Transitioning from standard MSCKF to R-IEKF.
   * Math (MTL5): High-quality, header-only linear algebra foundation.
   * Initialization: Now includes S1/S5 gates to prevent degenerate boots.

Documentation & Deliverables
* Architecture Map: Created docs/arch/vio-operators.md featuring the functional Mermaid diagram of the stack.
* Diagnostic Tools: Established the Stage 7 Joint Observability Probe methodology and committed the Invariant NEES Verdict diagnostic (PR #360).
* Correctness Report: Documented the "Linearization Schism" as the root cause of the current pipeline instability.

The repository is now in a state where the "Why" (Math) is mathematically sound regarding observability, and the focus can shift to the "How" (Driver/Noise
tuning) to resolve the remaining Roll/Pitch inconsistencies.

