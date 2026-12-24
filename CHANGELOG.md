# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]
- Added MIT `LICENSE` and `CHANGELOG.md`.
- Added C++17 `DiscretePID` unit tests (`cpp/test_pid.cpp`) covering step response, anti-windup clamping, and actuator saturation.
- Added GitHub Actions CI workflow (`.github/workflows/ci.yml`) to build and run C++17 tests on push and pull requests.

## [0.1.0] - 2026-12-17
- Initial release with MATLAB electromechanical plant model, ZN-PID / PIDF / LQI controller synthesis, nonlinear disturbance simulation, frequency-domain stability analysis, Simulink model, and 100 Hz C++17 `DiscretePID` implementation.
