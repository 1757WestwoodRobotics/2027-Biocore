# 2027-BioCore

Team 1757 generic swerve drivetrain + fixed-camera vision reference base targeting WPILib `2027.0.0a8+`, SystemCore, and PyKit 2027.

[Chief Delphi](https://www.chiefdelphi.com/t/frc-1757-wolverines-2022-2023-build-thread/416564) | [The Blue Alliance](https://www.thebluealliance.com/team/1757) | [Website](https://whsrobotics.org)

## Installation

### Python & `uv`

- Requires **Python 3.12+** (required by `wpilib 2027.0.0a8+`).
- Install [uv](https://docs.astral.sh/uv/getting-started/installation/).
- Sync dependencies (currently references local `../PyKit` alongside this repo):

```sh
uv sync
```

## Running

To simulate the robot:

```sh
uv run -- robotpy --main src sim
```

To replay a nanosecond `.wpilog` file in simulation, set `LOG_PATH`:

```sh
LOG_PATH=/path/to/log/file.wpilog uv run -- robotpy --main src sim
```

To run the unit and lifecycle test suite:

```sh
uv run -- pytest -v
```

To deploy to SystemCore / hardware:

```sh
uv run -- robotpy --main src deploy
```

### Pre-Commit Checks

```sh
uv run -- black --check src
uv run -- pylint $(find src -name '*.py' -not -path '*/.*')
uv run -- mypy src
uv run -- pytest -v
```

## Pending 2027 Library Migrations

Several upstream FRC Python libraries do not yet have `2027` releases compatible with `wpilib 2027.0.0a8`. Once full 2027 releases ship, complete the following migrations:

1. **`robotpy-pykit` (PyPI release):**
   - In `pyproject.toml`, remove `[tool.uv.sources]` (`robotpy-pykit = { path = "../PyKit", editable = true }`) and pin the published 2027 `robotpy-pykit` version in both `pyproject.toml` and `src/pyproject.toml`.
   - Remove the `../PyKit/src` entry from `[tool.mypy] mypy_path` if no longer needed locally.
2. **`robotpy-pathplannerlib`:**
   - Uncomment `robotpy-pathplannerlib` in `pyproject.toml` and `src/pyproject.toml`.
   - Remove the `try/except ImportError` fallbacks and stub classes in `src/constants/trajectory.py`, `src/subsystems/drive/drivesubsystem.py`, `src/robot.py`, and `src/robotcontainer.py`.
   - Update `src/deploy/pathplanner/` autos/paths for the 2027 robot geometry and any new subsystem `NamedCommands`.
3. **`photonlibpy` (optional if switching from Limelights to PhotonVision):**
   - Uncomment `photonlibpy` in `pyproject.toml` and `src/pyproject.toml`.
   - Remove the `try/except ImportError` guards in `src/subsystems/vision/visioniophoton.py` and `src/subsystems/vision/visioniophotonsim.py`, and instantiate `VisionSubsystemIOPhotonVision` / `VisionSubsystemIOPhotonSim` in `src/robotcontainer.py` if using PhotonVision cameras instead of `VisionSubsystemIOLimelight` / `VisionSubsystemIOSim`.
4. **`robotpy-apriltag` (`AprilTagFieldLayout`):**
   - Once `AprilTagFieldLayout` returns in `robotpy-apriltag`, `src/constants/vision.py` will automatically prefer it over `_AprilTagFieldLayoutDict` — you can delete `_AprilTagFieldLayoutDict` and update `kApriltagFieldLayout` to load your 2027 field JSON in `src/deploy/apriltags/`.
5. **`robotpy-pykit-watch` & `pyfrc`:**
   - Once `PyKitWatch` migrates to `robotpy_cli.2027` / `robotpy_sim.2027` (without conflicting `robotpy-cli~=2024.0` pins from `pyfrc`), uncomment `robotpy-pykit-watch` in `pyproject.toml` to restore `LOG_PATH=... uv run -- robotpy --main src watch`.
   - Keep `pytest` lifecycle tests in `src/tests/pyfrc_test.py` (or re-evaluate `pyfrc` once its `robotpy-cli` pin matches `2027`).
