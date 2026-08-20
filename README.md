# FRC 9427 — 2026 Offseason Research

Robot code for FRC Team 9427's 2026 offseason. The focus is a custom swerve stack: kinematics, traction limiting, heading behavior, evade, and odometry, written as a `TimedRobot` loop rather than Command-based.

This drive has been field-tested and runs well. Several details, especially gains, still need more tuning.

We are grateful to the FRC community for publishing so much of this work. The algorithms here are not Team 9427's alone. Where we can point to a specific source, we do; the rest is common practice across many open-source codebases.

## Swerve algorithms

| Algorithm | What it does | Inspired by |
| --- | --- | --- |
| Field-oriented drive | Converts field-frame chassis velocity into robot frame |  |
| Signed-square joysticks | Squares stick magnitude while keeping sign |  |
| Inverse kinematics + center of rotation | Solves module speed and angle from chassis `vx`, `vy`, and `ω`, including a moving center of rotation |  |
| Desaturation | Scales all module speeds together if any wheel would exceed max speed |  |
| Module optimize | Reverses wheel direction instead of rotating more than 90° |  |
| Cosine compensation | Scales drive speed by `\|cos(steer error)\|` while the module is still turning | 1690 |
| Traction / acceleration limiting | Limits chassis acceleration from friction, remaining forward budget, and front / side / skid caps | 9427 |
| Heading-aligned velocity limiting | Rotates the previous limited velocity with gyro heading so accel limits stay consistent while spinning |  |
| Normal compensation | Adds a lateral correction while translating and rotating (currently `k = 0`) | 2056 |
| Heading hold | Holds heading with a delayed P controller when the driver is translating but not rotating | 2056 |
| Evade | Moves the center of rotation onto a module chosen along the current velocity | 1323 |
| Near-zero hold | Holds module angle and zeros wheel speed when the chassis or that module is nearly stopped | 2056 |
| Arc odometry | Integrates each module along a circular arc instead of a straight line | 1690 |
| Module-average pose + rigid-body refit | Averages the four module field poses, then refits them to a rigid chassis | 1690 |

## GC and allocation

RoboRIO Java has a small heap and a 20 ms loop, so this project tries to keep garbage collection off the critical path.

- Serial GC, with a fixed 64 MB heap (`-Xms64M` / `-Xmx64M`)
- `-XX:+AlwaysPreTouch` so the heap is committed at startup instead of on first use
- `-XX:+PerfDisableSharedMem` to avoid extra Linux perf shared-memory overhead
- `System.gc()` in `robotInit` and `disabledInit`, when a pause is acceptable
- LiveWindow telemetry disabled to cut NetworkTables traffic and extra objects
- Hot-path math reuses `Vector2f` instances and primitive arrays instead of allocating each cycle
- Phoenix control requests are reused fields, not created every loop
- Java string concat is forced inline at compile time (`-XDstringConcat=inline`)

## Stack

- WPILib 2026, Java 17, `TimedRobot`
- CTRE Phoenix 6 (TalonFX, CANcoder, Pigeon 2)
- JOML for 2D vector math
- PS5 driver controls
- JUnit tests for kinematics, module targeting, and odometry helpers

## Build

Open this project in WPILib VS Code, or from the project root:

```bash
./gradlew build
./gradlew test
```

Deploy to the RoboRIO with the WPILib deploy task.

## License

This repository is under the [MIT License](LICENSE). WPILib portions also follow [WPILib-License.md](WPILib-License.md).
