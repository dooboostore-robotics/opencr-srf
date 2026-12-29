# Contributing to opencr-srf

Thank you for helping out! opencr-srf is the ROBOTIS OpenCR 1.0 board driver for srf, together with the board firmware. It is part of the srf family of repositories
(a ROS 2–style C++20 robotics framework that needs no ROS) published by the
[dooboostore-robotics](https://github.com/dooboostore-robotics) organization.

The srf repositories are developed together in
[srf-examples](https://github.com/dooboostore-robotics/srf-examples), where each one is a git submodule under `libs/`.
You can work in this repository on its own, or inside that workspace:

```bash
git clone --recurse-submodules https://github.com/dooboostore-robotics/srf-examples.git
cd srf-examples/libs/opencr-srf
```

Please read and follow our [Code of Conduct](CODE_OF_CONDUCT.md).

## Getting the code

This repository needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine::srf_engine`) and
[srf-control](https://github.com/dooboostore-robotics/srf-control) (`srf_control::srf_control`).
CMake looks for them next to this checkout; pass `-DSRF_ENGINE_DIR=` · `-DSRF_CONTROL_DIR=/path/to/srf-control`
to use another location.

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-control.git
git clone https://github.com/dooboostore-robotics/opencr-srf.git
cd opencr-srf
```

## Building and running the tests

Requirements: CMake ≥ 3.25, a C++20 compiler (GCC 12+ / Clang 15+), Ninja (optional), zlib and zstd (for srf-engine), Linux or macOS (POSIX serial).

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
ctest --test-dir build --output-on-failure
```

The tests are `opencr_srf_tests`: line protocol parse/format, `OpenCrHardware` over a pseudo-terminal, `OpenCrNode` and
`TorqueNode`. They need no board. With srf-viz's terminal library and `-DOPENCR_SRF_VIZ_BUILD_TESTS=ON`,
`opencr_srf_viz_tests` checks the terminal screen.

Tests use srf-engine's small test framework (`tests/test_framework.hpp` in srf-engine): write a test with
`SRF_TEST(name) { ... }` and check with `CHECK(...)`, `CHECK_EQ(...)`, `CHECK_NEAR(...)` and friends. Tests are
registered with CTest, so `ctest --test-dir build` runs them all.

## Working with hardware

The unit tests run without hardware. If your change touches the serial link, the control or IMU node, or the firmware,
also test it on a real board and say so in the PR (board, robot, firmware commit, what you ran).

- The firmware in [`firmware/`](firmware/) must match the driver: a change to the line protocol needs both sides in
  the same PR. See [`firmware/README.md`](firmware/README.md) for building and uploading it.
- [`udev/99-opencr.rules`](udev/) gives the board a stable device name and permissions on Linux.
- Be careful with motion: test with the wheels off the ground and the arm clear of obstacles.

## Coding style

- C++20. Builds must stay free of warnings with `-Wall -Wextra -Wpedantic`.
- Formatting follows [`.clang-format`](.clang-format) (Google-based, 2-space indent, 120 columns). Format only the
  lines you change — for example with `git clang-format` — and do not reformat whole files in a feature PR.
- [`.editorconfig`](.editorconfig) sets UTF-8, LF line endings and indentation for editors that support it.
- Write comments, documentation, commit messages and PR descriptions in English.
- Keep it simple: prefer the C++ standard library, and do not add a new dependency without discussing it in an
  issue first.

## Commits and pull requests

- Keep pull requests small and focused: one change per PR. Open an issue first for larger changes, so the design
  can be agreed before the code is written.
- Add or update tests for every logic change, and make sure the build and all tests pass locally.
- Update the documentation ([`README.md`](README.md)) and [`CHANGELOG.md`](CHANGELOG.md) (under `[Unreleased]`) in the
  same PR when behavior, options or public API change.
- Write commit subjects in the imperative mood, about 72 characters at most. A `type(scope):` prefix such as
  `feat(net):` or `fix(tf):` is common in this project's history.
- If a change also needs changes in other srf repositories, link the related PRs to each other.
- Fill in the pull request template: what changed, how you tested it, and the checklist.

## Reporting bugs and requesting features

Use [GitHub issues](https://github.com/dooboostore-robotics/opencr-srf/issues/new/choose). For a bug, include the steps to
reproduce, what you expected and what happened, your OS, compiler and CMake versions, the commit you built, and the
relevant log output. Search the existing issues first.

Please do **not** report security vulnerabilities in public issues — see [SECURITY.md](SECURITY.md).

## Documentation

[`README.md`](README.md) — layers, interfaces, topics and parameters; [`firmware/README.md`](firmware/README.md) for the firmware.
[`docs/architecture.md`](docs/architecture.md) — parts, threads, the way of a command, reconnecting, torque states.
[`docs/messages.md`](docs/messages.md) — the serial lines and the `buzzer` service.

## License

By contributing, you agree that your contributions are licensed under the [MIT License](LICENSE) of this repository.
