# Luna 44 · Mobile robot control through two sharp turns

[![Desktop checks](https://github.com/DoubelKiller/luna-mobile-robot/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DoubelKiller/luna-mobile-robot/actions/workflows/ci.yml) · [Control code](firmware/) · [Floor data](analysis/floor_tests.csv) · [Run the checks](#reproduce-the-comparison)

Can Luna 44 take two sharp turns faster if it keeps moving? I compared stopping to pivot with following a rounded path. In **one floor run per strategy**, rolling corners reduced driving time from **10.79 to 9.20 s**. The trade-off was **1.2 mm more peak deviation** from the track marking in sampled odometry.

**My role.** I identified motor dynamics from voltage steps, wrote both planners and the wheel-speed and turn-rate PI controllers in C++, and tuned and tested them on Luna 44. I extended the [DTU base firmware](firmware/NOTICE.txt) on a Teensy 4.1. The [excerpts](firmware/README.md) retain the [DTU 34765 Group 13 label](firmware/feedback.inc#L1-L2).

[Engineering portfolio](https://github.com/DoubelKiller) · [Ask a technical question in a public GitHub issue](https://github.com/DoubelKiller/DoubelKiller/issues/new)

## Watch the first corner

![Luna stops to pivot on the left and follows a rounded path on the right.](assets/corner-comparison.gif)

Each side shows three frames spaced 0.60 s apart, starting independently. The clips illustrate the manoeuvres. I cannot match them to specific data logs.

## What changed on the floor?

| Full route, 27 November 2026 | Stop and turn | Rolling corners | Change |
| --- | ---: | ---: | ---: |
| Driving time | 10.79 s | 9.20 s | −1.59 s (−14.7%) |
| Peak sampled distance to marking | 19.3 mm | 20.5 mm | +1.2 mm |
| Final position error | 4.4 mm | 3.4 mm | −1.0 mm |
| Final heading error | 0.69° | 0.13° | −0.56° |

The 1.2 mm difference comes from the two table entries. The report’s conclusion describes it as about 2 mm. The two stop-and-turn manoeuvres took 1.75 s together. Rounding the corners shortened the planned route by only 0.77%. The [speed traces](assets/motion.png) show where the rolling run saved time.

**Why measure two distances?** At the rolling run’s widest miss, the planned path itself was 20.5 mm from the marking. At that instant the robot’s cross-track error relative to the rounded path was 2.8 mm. The [entry and exit geometry](assets/transitions.png) shows why the robot can track its reference closely and still miss the tape.

## How the controller works

```mermaid
flowchart TD
    P["Pivot or rolling planner"] -->|Turn rate| T["Turn-rate PI and feedforward · 100 Hz"]
    T --> M["Wheel reference mixer"]
    P -->|Forward speed| M
    M --> W["Left and right wheel PI · 2 kHz"]
    W -->|Voltage limited to ±8 V| R["Drive motors and chassis"]
    R -->|Encoders| W
    R -->|Gyro| T
    R -->|Estimated pose| P
```

- [Pivot](firmware/pivot.inc) commands zero forward speed, follows a quintic heading profile and waits for motion to settle.
- [Rolling guidance](firmware/rolling.inc) searches nearby segments of a 677-point path. Curvature sets the nominal turn rate. Heading and lateral errors correct it.
- [Wheel control](firmware/feedback.inc) blocks integral action that would worsen saturation and lets the integrator unwind. I reduced the model-based wheel gain from about 0.084 to 0.021 on the floor, retaining an integral time of about 108 ms. [Design plots](assets/frequency.png)

## Reproduce the comparison

From the repository root, use Make, a C++17 compiler and Python 3 with its standard library.

```sh
make check
```

| Check | Expected result |
| --- | --- |
| [C++ harness](firmware/check.cpp) | Recovery from both voltage limits, tracking timeout and recovery, 101 ideal pivot samples, 677 reference nodes and 67,601 interpolated poses. Peak sampled **planned** offset ≈21.40 mm. |
| [Run comparison](analysis/compare_runs.py) | 14.7% time saving. Both reported final poses meet the 30 mm and 0.05 rad limits. |
| [Design calculations](analysis/design_checks.py) | Initial wheel PI gain ≈0.084, phase margin ≈60°, marked route ≈5.434 m, rolling reference ≈5.392 m. |

**What happens when tracking drifts?** The [tracking guard](firmware/guidance.inc#L139-L153) allows a brief excursion beyond 0.12 m of cross-track error or 1 rad of heading error. The desktop test checks that recovery resets the timer and that a sustained excursion triggers the tracking fault after 0.40 s. It uses a synthetic clock and tests both signs of each error.

For the comparison alone, run `python3 analysis/compare_runs.py`. The [Makefile](Makefile) lists all build and test commands.

## What the evidence supports

- **Measurements.** The [CSV](analysis/floor_tests.csv) transcribes Table 7 and supporting details from the DTU 34765 final report dated 9 December 2026. Timing includes pivots and settling, excludes gyro calibration and the final coast. Position came from wheel travel and gyro heading at 50 ms logging intervals. These two observations cannot establish repeatability or absolute accuracy.
- **Configuration.** The measured stop-and-turn run used 4 mm of return-lane trim. The submitted sketch specifies 8 mm. The rolling planner’s separate 100 mm trim applies along each adjoining segment.
- **Reproduction.** The harness supplies synthetic inputs to selected controller routines. It exercises the distance trigger with the alternate endpoint check disabled. The repository has no raw logs, editable Simulink models or board drivers. The checks cannot replay a physical trial or produce a flashable build.
