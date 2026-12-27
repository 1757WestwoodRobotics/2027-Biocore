# 2027-BioCore

Team 1757 generic swerve drivetrain + fixed-camera vision reference base targeting WPILib `2027.1.0b1`, SystemCore, and PyKit 2027.

[Chief Delphi](https://www.chiefdelphi.com/t/frc-1757-wolverines-2022-2023-build-thread/416564) | [The Blue Alliance](https://www.thebluealliance.com/team/1757) | [Website](https://whsrobotics.org)

## Installation

### Python & `uv`

- Requires **Python 3.12+** (required by `wpilib 2027.0.0a8+`).
- Install [uv](https://docs.astral.sh/uv/getting-started/installation/).
- Sync dependencies:

```sh
uv sync
```

## Running

To simulate the robot:

```sh
uv run sim
```

To simulate headless (no GUI):

```sh
uv run sim-nogui
```

To simulate headless with the Driver Station socket extension:

```sh
uv run sim-nogui-ds
```

To replay a nanosecond `.wpilog` file in simulation, set `LOG_PATH`:

```sh
LOG_PATH=/path/to/log/file.wpilog uv run sim
```

To run replay watch:

```sh
LOG_PATH=/path/to/log/file.wpilog uv run watch
```

To run the unit and lifecycle test suite:

```sh
uv run -- pytest -v
```

To deploy to SystemCore / hardware:

```sh
uv run deploy
```

### Pre-Commit Checks

```sh
uv run format-check
uv run lint
uv run typecheck
uv run test
```

To auto-format code with `black`:

```sh
uv run format
```

## Pending 2027 Library Migrations

Several upstream FRC Python libraries do not yet have `2027` releases compatible with `wpilib 2027.1.0b1`. Once full 2027 releases ship, complete the following migrations:

2. **`robotpy-pathplannerlib`:**
   - Uncomment `robotpy-pathplannerlib` in `pyproject.toml` and `src/pyproject.toml`.
   - Remove the `try/except ImportError` fallbacks and stub classes in `src/constants/trajectory.py`, `src/subsystems/drive/drivesubsystem.py`, `src/robot.py`, and `src/opmodes/auto.py`.
   - Update `src/deploy/pathplanner/` autos/paths for the 2027 robot geometry and any new subsystem `NamedCommands`.
3. **`photonlibpy` (optional if switching from Limelights to PhotonVision):**
   - Uncomment `photonlibpy` in `pyproject.toml` and `src/pyproject.toml`.
   - Remove the `try/except ImportError` guards in `src/subsystems/vision/visioniophoton.py` and `src/subsystems/vision/visioniophotonsim.py`, and instantiate `VisionSubsystemIOPhotonVision` / `VisionSubsystemIOPhotonSim` in `src/robotcontainer.py` if using PhotonVision cameras instead of `VisionSubsystemIOLimelight` / `VisionSubsystemIOSim`.
