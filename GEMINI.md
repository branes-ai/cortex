# Project: cortex

## Project Overview

`cortex` is a Core Embodied AI Framework for perception, designed to clearly delineate responsibilities between its Rust hardware abstraction layer, C++ math libraries, algorithms, and middleware.

**Key Components:**
*   **`core/`**: Implements the Rust-based Resource Manager, handling Hardware Abstraction Layer (HAL), memory management, and KPU synchronization. It uses a `cxx` bridge for seamless interoperability with C++ components.
*   **`math/`**: Contains header-only C++ implementations for MTL5 Non-Linear Least Squares (NLS) solvers and various data types.
*   **`sdk/`**: Provides C++ Spatial Operators for functionalities such as Visual-Inertial Odometry (VIO), Simultaneous Localization and Mapping (SLAM), and 3D Scene Graph (3DSG).
*   **`daemons/`**: Houses C++ Zenoh Wrappers, forming the application surface for various daemons, including `vio_daemon.cpp` for Zenoh pub/sub, YAML parsing, and SDK invocation.
*   **`config/`**: Stores unified YAML configuration schemas for the project.

**Technologies Used:**
Rust, C++, CMake, Zenoh, MTL5, `cxx` (for Rust-C++ interop), Catch2 (for C++ testing), Cargo (for Rust package management).

## Building and Running

The project utilizes CMake with presets for streamlined building across different environments. Rust components are managed by Cargo and integrated into the CMake build via Corrosion.

### General Build Process (Linux SITL Example)

To configure, build, and test the project for the Software-in-the-Loop (SITL) environment on Linux:

1.  **Configure:**
    ```bash
    cmake --preset sitl-debug
    ```
2.  **Build:**
    ```bash
    cmake --build --preset sitl-debug
    ```
3.  **Run C++ Unit Tests:**
    ```bash
    ctest --preset sitl-debug
    ```

### Rust-Specific Commands (from `core/` directory)

When working within the `core/` directory, the following Cargo commands are relevant:

*   **Format Check:**
    ```bash
    cargo fmt --all -- --check
    ```
*   **Linting:**
    ```bash
    cargo clippy --all-targets --all-features -- -D warnings
    ```
*   **Generate Coverage Data:**
    ```bash
    cargo llvm-cov --workspace --all-features --no-report
    ```
*   **Coverage Summary:**
    ```bash
    cargo llvm-cov report --summary-only
    ```
*   **Enforce Coverage Gate (>= 85% line coverage):**
    ```bash
    cargo llvm-cov report --fail-under-lines 85
    ```

### C/C++ Formatting Check

To check C/C++ source files for `clang-format` compliance:

```bash
git ls-files '*.cpp' '*.hpp' '*.h' '*.cc' '*.cxx' '*.hxx' | xargs clang-format --dry-run --Werror
```

## Development Conventions

*   **Code Formatting:**
    *   C/C++ code adheres to `.clang-format` specifications.
    *   Rust code is formatted using `rustfmt`, with the toolchain pinned by `rust-toolchain.toml`.
*   **Linting:**
    *   Rust code is linted using `clippy` with all warnings treated as errors.
*   **Commit Messages:**
    *   Commit messages follow conventions defined in `commitlint.config.cjs`.
*   **Testing:**
    *   C++ unit tests are executed via `ctest` (likely using Catch2).
    *   Rust tests are run using `cargo test` (implicitly by `cargo llvm-cov`).
*   **C++ Standard:** The project enforces C++20 (`CMAKE_CXX_STANDARD 20`).
*   **MSVC Specifics:** When building with MSVC, the project uses the conformant preprocessor (`/Zc:preprocessor`) and treats source files as UTF-8 (`/utf-8`). It also consistently uses the dynamic release CRT (`/MD`) across all configurations to ensure compatibility with the Rust staticlib.
