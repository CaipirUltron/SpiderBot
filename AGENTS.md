# AGENTS.md - Coding Style & Architecture Rules

## 0. Context & Collaboration Workflow

* **Documentation First:** Read `docs/SPECS.md` first for project-specific architecture and domain goals. This file (`AGENTS.md`) defines strict, universal implementation rules for C++ and Python.

* **Interactive Design & Clarification Before Code:** Never jump straight into code generation or make unilateral architectural assumptions. Always drill the user with targeted design questions, architectural trade-offs, and edge-case clarifications first. The user actively participates in the code design through structured, back-and-forth technical discussions before any implementation begins.

## 1. Architecture & Extreme DRY

* **Zero Duplication (Strict DRY):** Never duplicate logic.

* **Composition & Stateless Utilities over Inheritance:** If unrelated classes share similar logic, extract it into a standalone stateless function in a dedicated utility module (e.g., `src/utils/`) rather than duplicating methods or forcing deep inheritance trees.

* **Physical Structure Mirrors Logical Architecture (Examples):**
  Organize folders to reflect the project's logic. *For example*, a project might be structured as:

  * `src/core/`: Domain classes, engines, systems, and primary state.

  * `src/utils/`: Stateless helper functions and shared algorithms.

  * `src/types/`: Shared data structures, DTOs, and type aliases.

  * `tests/`: Unit and integration tests mirroring the `src/` structure.

## 2. Data Structures & Signatures

* **Readable Signatures via Type Aliasing & DTOs:** Never put verbose nested types (e.g., nested `std::unordered_map` or `dict`) directly in function signatures.

* **C++:** Use `using` aliases or lightweight `struct` Data Transfer Objects (DTOs) for complex inputs/outputs.

* **Python:** Enforce **strict type hinting** on all function signatures. Use `@dataclass` or `TypeAlias` instead of passing raw dictionaries (`dict[str, Any]`).

* **KISS Principle for Primitives:** Do not wrap simple primitives (`int`, `float`, `std::string`, simple `std::vector`) in custom types unless it significantly improves signature clarity.

## 3. Naming Conventions

* **Classes, Structs & Type Aliases (`PascalCase`):** Uppercase start, no underscores (e.g., `GameManager`, `RenderingSystem`).

* **Functions & Methods (`camelCase`):** Lowercase start, no underscores (e.g., `updateState()`, `computeBounds()`).

* **Variables (`snake_case`):** Lowercase with underscores.

  * **C++ Private Members:** Prefix with `m_` (e.g., `m_sample_time`).

  * **Python Private Members:** Prefix with `_` (e.g., `self._sample_time`).

* **Two-Word Limit:** Keep variable names to a maximum of **two words** (excluding `m_` or `_`).

* **Mandatory Abbreviations:** Always use `min` and `max` (never `minimum`/`maximum`). Use standard concise abbreviations (`cfg`, `dt`, `idx`, `freq`, `val`, `ptr`) to respect the two-word limit.

## 4. C++ Interface vs. Implementation

* **Strict `.hpp` / `.cpp` Split:** Keep `.hpp` files strictly as clean, scannable API views. Put all non-trivial method implementations in `.cpp` files.

* **Exceptions:** Only inline trivial empty virtual hooks, default destructors, one-line getters/setters, or templates in `.hpp` files:

  ```cpp
  class System {
  public:
      virtual ~System() = default;
      virtual void configure(const YAML::Node& cfg) {} // from config/systems/<name>.yaml
      virtual void init(Scene&) {}
      virtual void update(Scene&, float dt) {}         // logic phase
  };
  ```

## 5. Memory Safety & Error Handling

* **Strict RAII & No Raw Pointers (C++):** Never use raw owning pointers (`new`/`delete`). Use `std::unique_ptr` for single ownership, `std::shared_ptr` only when shared ownership is strictly required, and pass by reference (`T&` or `const T&`) whenever nullability is not needed. Avoid dangling pointers at all costs.

* **Zero Silent Failures:** Never swallow exceptions (e.g., empty `catch` or `except: pass`) or ignore invalid states silently.

* **Tiered Error Handling:**

  * **Fatal / Unrecoverable Errors:** Throw exceptions (`std::runtime_error` in C++, specific exceptions in Python) or fail fast when core invariants or required resources are missing.

  * **Recoverable / Non-Critical Issues:** Log a clear warning/error message and apply a safe fallback (e.g., missing optional config fields in `YAML::Node` or non-fatal runtime glitches).

## 6. Self-Documenting Code & Comments

* **What vs. How:** Function names and signatures must be self-documenting regarding *what* they do. Do not write verbose docstrings or comments stating the obvious.

* **Header Comments:** Keep `.hpp` comments limited to ultra-brief, inline architectural notes (as shown in the `System` example above).

* **Implementation Comments:** In `.cpp` / `.py` implementations, only add a short comment at the top of a function body (or above a specific complex block) to explain *how* or *why* an intricate algorithm works. Omit comments entirely on simple functions.

## 7. Build Systems & Dependencies

* **C++ (`CMake`):** Use modern target-based CMake (`target_include_directories`, `target_link_libraries`, `target_compile_features`). Avoid global `include_directories()` or `link_libraries()`. Keep `CMakeLists.txt` modular and updated whenever files are added to the source tree.

* **Python (`pyproject.toml`):** Manage all metadata, dependencies, and tool configurations strictly via `pyproject.toml` (PEP 621 standard). Never generate legacy `setup.py` or loose `requirements.txt` files unless explicitly requested.

## 8. Testing Standards

* **Framework Standard:** Use **GoogleTest (`GTest`)** or **Catch2** (integrated via CTest/CMake) for C++, and **`pytest`** for Python.

* **Test What Matters:** Prioritize unit testing stateless utility functions and core state transitions. Because shared logic should live in stateless utilities, testing those files gives maximum coverage with minimal boilerplate.

* **Structure & Naming:** Place all tests in a top-level `tests/` directory (`tests/test_<module>.py` or `tests/test_<module>.cpp`). Test functions should clearly state the scenario being verified.

* **Self-Contained & Deterministic:** Tests must run fast, require no manual setup, and use lightweight dummy DTOs/fixtures rather than heavy external assets.

## 9. ROS2 Architecture & Best Practices

* **Decouple Core from ROS (Adapter Pattern):** ROS2 nodes MUST act only as communication wrappers. All complex math, algorithms, or business logic must be pure C++/Python classes (in `core/` or `utils/` style folders) that know absolutely nothing about ROS.

* **Non-Blocking Callbacks:** Keep subscriber and timer callbacks extremely lightweight. Offload heavy computation to separate threads, Action Servers, or use `rclcpp::executors::MultiThreadedExecutor` with `rclcpp::CallbackGroup`.

* **Explicit QoS Profiles:** Do not rely on default QoS blindly. Use `rclcpp::SensorDataQoS()` for high-frequency/lossy sensor streams (LiDAR, cameras) and reliable QoS for critical state/commands.

* **ROS Naming Standards:** Even though C++ classes are `PascalCase`, all ROS-facing concepts (node names, topics, services, parameters, and package names) MUST be strictly `snake_case` to comply with the ROS2 ecosystem. Node and executable names should omit redundant `_node` suffixes (e.g., `wind_estimator`, `mavlink_bridge`, `simulate_wind`).

* **Coordinate Frames (REP-103 & REP-105):**
  * **REP-103 (Axis & Unit Conventions):** All quantities use SI units (`m`, `m/s`, `rad`, `rad/s`, `s`) and right-handed Cartesian frames. World/inertial frames use **ENU** (`+X` East, `+Y` North, `+Z` Up). Vehicle body frames (`base_link`) use **FLU** (`+X` Forward, `+Y` Left, `+Z` Up).
  * **REP-105 (Mobile Platform Frame Hierarchy):** Standard frame chain is `earth` $\rightarrow$ `map` $\rightarrow$ `odom` $\rightarrow$ `base_link`, where `map` (globally referenced, may jump) and `odom` (locally smooth/continuous, preferred for velocity/wind estimation) are **ENU**, and `base_link` is **FLU**. Sensor frames (`<sensor>_link`, e.g., `imu_link`) are rigidly attached to `base_link`.
  * **Boundary Conversion Rule:** All ROS 2 topics in world or body frames MUST use **ENU / FLU** (`odom`/`map`/`base_link`). Non-ROS hardware/autopilot frames (e.g., PX4 **NED/FRD**) MUST be converted to ENU/FLU at the bridge boundary, and every topic's `header.frame_id`, `child_frame_id`, and per-field frame MUST be documented in `src/px4_bringup/config/ros_topics.yaml`.

* **Memory Integration:** Use `std::shared_ptr` to manage the lifecycle of ROS2 nodes and publishers/subscribers (`rclcpp::Node::make_shared`), seamlessly integrating with the general RAII rules.

## 10. Clean Console & Logging Hygiene

* **Zero Terminal Pollution & Repetitive Spam:** Never spam the terminal with repetitive, redundant, or rapid log messages that flood the screen or scroll the console unprompted.

* **Single-Line In-Place Updates:** Any high-frequency or real-time progress indicators, status monitors, or live metric displays MUST update cleanly in-place on a single line (using carriage return `\r` and line-clear `\033[K` where supported) rather than emitting continuous newlines. Rate-limit updates to a reasonable refresh rate (e.g., $\le$ 5–10 Hz).

* **Quiet Idle/Inactive States:** When a process, loop, or background task is idle, waiting, paused, or not producing new informative output, keep the console completely silent. Never spam periodic "waiting", "idle", heartbeat, or pause log lines.

* **Discrete Milestones Only:** Reserve new lines strictly for significant state transitions, critical milestones, warnings, errors, explicit user action prompts, or final completion summaries.
