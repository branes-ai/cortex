# VIO Architecture: Core & Mathematical Operators

This document defines the clear delineation between the framework's resource management (Core) and the algorithmic logic (Math).

## Functional Diagram

```mermaid
graph TD
    subgraph "Hardware Layer (Rust/SoC)"
        RM[Resource Manager]
        MP[Memory Provider]
        DMA[DMA Controller]
    end

    subgraph "Core Operators (Framework/Management)"
        EST[VioEstimator]
        FE[Visual Front-End]
        BE[MSCKF Backend]
        ST[State Manager / Clones]
    end

    subgraph "Mathematical Operators (MTL5/Logic)"
        PROP[Propagator: Phi Jacobian]
        TRI[Triangulator: GN Refinement]
        UP[CameraUpdater: H Jacobian]
        EKF[EKF Update: Joseph/QR]
        LIE[Lie Groups: SO3/SE3/SE23]
    end

    %% Data Flow
    DMA -->|Zero-Copy Pointers| MP
    MP -->|Memory Context| RM
    RM -->|cxx Bridge| EST
    EST --> FE
    EST --> BE
    FE -->|Tracks| BE
    BE -->|Mean/Cov| ST
    
    %% Mathematical Invocation
    BE -->|Jacobians| PROP
    BE -->|Jacobians| UP
    BE -->|Geometry| TRI
    BE -->|Update| EKF
    UP & PROP & TRI & EKF --> LIE
```

## Operator Assessment

### 1. Core Operators (Stateful)
*   **Resource Manager**: Owns the lifecycle. It ensures the C++ operators have access to DMA-safe memory.
*   **Front-End**: A non-linear operator that transforms raw pixel streams into spatio-temporal tracks.
*   **Back-End**: The "Orchestrator." It manages the sliding window and decides when to trigger the mathematical update.

### 2. Mathematical Operators (Functional)
*   **The Transformation Operator ($\Phi$ / $H$)**: These are the "Leaky" operators. In a standard EKF, they are state-dependent, which causes the observed failures.
*   **The Invariant Operator (R-IEKF)**: The proposed architectural move. Instead of forcing FEJ (bookkeeping), R-IEKF transforms the state into a world-centric frame where $\Phi$ and $H$ are **state-independent** for the gauge directions.

## The FEJ vs. R-IEKF Decision
The failure of FEJ (#212) demonstrates that the system is too sensitive to the "Linearization Schism." 

**Decision**: Abandon the FEJ branch. Move the architectural goal to **Right-Invariant EKF (R-IEKF)**. In R-IEKF, the mathematical operators for $\Phi$ and $H$ satisfy the null-space invariants by construction, without requiring the complex bookkeeping of First-Estimates.
