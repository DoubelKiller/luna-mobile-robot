# Luna 44 · Mobile robot control

[![Automated checks](https://github.com/DoubelKiller/luna-mobile-robot/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DoubelKiller/luna-mobile-robot/actions/workflows/ci.yml) · [Engineering portfolio](https://github.com/DoubelKiller)

**Eduard Lych · DTU 34765 Digital Control · December 2026**  
Teensy 4.1 · C++ · System identification · Digital PI control · MATLAB / Simulink

I programmed Luna 44 to take the same course two ways. With rolling corners it finished in **9.20 s**. With a stop and pivot at each junction it took **10.79 s**. Across these two runs, the rolling strategy saved **1.59 s (14.7%)** and increased the largest sampled deviation from the marking by **1.2 mm**, according to onboard odometry.

[Control code](firmware/) · [Test summary](analysis/floor_tests.csv) · [Run the checks](#reproduce-the-comparison)

## Watch the first corner

![Three views of the first corner. Left, Luna pivots over the junction. Right, it turns while moving onto the arc.](assets/corner-comparison.gif)

*Watch the axle relative to the black tape. Each side shows three frames taken 0.60 s apart, timed from its own first frame. The final pair pauses before the loop repeats. These recordings illustrate the motion. I cannot match them to particular measurement logs.*

<details>
<summary>View the six stills separately</summary>

| Strategy | 0.00 s | 0.60 s | 1.20 s |
| --- | --- | --- | --- |
| Stop and turn | [Approach](assets/stop-1.jpg) | [Pivot](assets/stop-2.jpg) | [Arc entry](assets/stop-3.jpg) |
| Rolling corners | [Approach](assets/rolling-1.jpg) | [Turn](assets/rolling-2.jpg) | [Arc entry](assets/rolling-3.jpg) |

[Enlarge the entry view](assets/hero.jpg)

</details>

**Left · [Stop and turn](firmware/pivot.inc).** Brake, settle, rotate with zero commanded forward speed, then accelerate. A fifth-order heading profile starts and ends with zero angular speed and acceleration. The wheels must settle before the robot can leave the pivot.

**Right · [Rolling corners](firmware/rolling.inc).** Replace the final 100 mm of the straight and first 100 mm of the arc with a smooth curve. The curve matches position, direction and curvature at both ends. The same construction handles the exit. In the reported run, the minimum forward speeds through the two transitions were **0.146 and 0.158 m/s**.

![Entry and exit detail with original marking dashed and planned transition in blue](assets/transitions.png)

*The 100 mm trim is measured along each segment. It determines where the transition begins and ends. Lateral deviation is a separate measurement.*

## What changed on the floor?

The [test summary](analysis/floor_tests.csv) contains **one full run per strategy**, transcribed from my final report. Timing includes junction stops, turns and settling. It excludes gyro calibration and the final coast.

| Full route · 27 November 2026 | Stop and turn | Rolling corners | Rolling − stop |
| --- | ---: | ---: | ---: |
| Driving time | 10.79 s | **9.20 s** | −1.59 s |
| Peak sampled distance to marking | **19.3 mm** | 20.5 mm | +1.2 mm |
| Final position error | 4.4 mm | **3.4 mm** | −1.0 mm |
| Final heading error | 0.69° | **0.13°** | −0.56° |

Position comes from wheel travel and integrated gyro heading, sampled for logging every 50 ms. The two runs cannot establish repeatability or independent ground-truth accuracy.

**Return-lane trim.** The measured stop-and-turn run used **4 mm** of lateral trim on the return lane. The submitted sketch specifies **8 mm**. The stop-and-turn results above belong to the 4 mm setting. The separate 100 mm corner trim specifies how much of each adjoining segment the rolling planner replaces.

![Measured forward speed and gyro turn rate with two near-zero speed intervals on the blue run](assets/motion.png)

**Where the time went.** The solid blue speed trace drops to nearly zero twice. The two junction manoeuvres took 1.75 s in total. The dashed trace stays above zero through both turns. A [calculation from the submitted path table](analysis/design_checks.py) gives 5.392 m for the rolling reference versus 5.434 m for the marking. Rounding shortened the geometry by only **0.77%**, while recorded driving time fell **14.7%**. The main advantage was keeping the robot moving.

![Odometry traces over the original route with a magnified view of both junctions](assets/trajectories.png)

**Why the widest miss occurred at entry.** The largest rolling deviation was 20.5 mm from the original marking. At that sample, the reference point itself was 20.5 mm from the marking and the robot’s cross-track error relative to that rounded reference was only **2.8 mm**. These distances use different curves. Most of the visible offset was planned.

## From motor measurements to firmware

I independently designed, implemented and tested both motion strategies. I estimated the motor dynamics from voltage steps, wrote the motion-control firmware for the Teensy 4.1 and tuned the wheel-speed and turn-rate PI controllers on the robot.

| <img src="assets/luna-44.jpg" alt="Luna 44 with its exposed electronics, two drive wheels and a rear caster" width="305"> | <img src="assets/track.jpg" alt="Luna at the sharp junction between the entry lane and the circular track" width="465"> |
| --- | --- |
| **The platform.** Two DC motors, wheel encoders, a gyroscope and a Teensy 4.1. | **The constraint.** Each straight meets the loop at an angle. At the join, the required heading changes by about 72°. |

Three 6 V pulses gave the resistance and inductance. A voltage step from 3 to 6 V on the right motor supplied current and speed measurements for the remaining model parameters. The model reproduced a speed change of 353.3 rad/s, with an RMS error of 6.7 rad/s on that same step. This checks the fit on the identification data.

![Simulink differential-drive model with two wheel controllers and a pose calculation](assets/drive-model.png)

| [Wheel-loop design](assets/frequency.png) | [Heading and turn-rate model](assets/heading-model.png) |
| --- | --- |
| <img src="assets/frequency.png" width="390" alt="Loaded motor frequency response at the design crossover of 27.9 radians per second"> | <img src="assets/heading-model.png" width="390" alt="Simulink heading loop surrounding the turn-rate controller and robot"> |
| On the floor I reduced the wheel PI gains from 0.084 and 0.778 to about 0.021 and 0.195, keeping the integral time near 108 ms. | When the gyro response converged slowly, I shortened the turn-rate integral time from 0.4 to 0.2 s. |

- **2 kHz · [Wheel control](firmware/feedback.inc).** Each wheel has its own PI loop. When a command reaches ±8 V, the controller blocks integration in the direction that would push the voltage farther beyond the limit. It can still unwind.
- **100 Hz · [Guidance](firmware/guidance.inc).** The rolling planner searches nearby segments of a [677-point reference](firmware/rolling_100_quick.h). A local search prevents the reference from jumping to the neighbouring lane. Speed times curvature gives the nominal turn rate. Heading and lateral feedback correct the remaining error.
- **On the arc · [Speed limit](firmware/arc_control.h).** Near the middle of the arc the cap can rise from 0.95 to 1.05 m/s. Sustained radial error or disagreement between the encoder and gyro turn rates can lower the ceiling for the rest of the run.

| <img src="assets/finish.jpg" width="320" alt="Luna at the end of the return lane beside the stop marker"> | **The final stop**<br><br>The stopping conditions had to hold for 0.15 s. After a 0.20 s coast, the firmware checked position and heading against 30 mm and 0.05 rad. Both reported runs passed using the onboard pose estimate. |
| --- | --- |

## Reproduce the comparison

Use Python 3, Make and a C++17 compiler. Run `make check` at the repository root to reproduce the [automated checks](.github/workflows/ci.yml), or run the commands below individually.

```sh
python3 analysis/compare_runs.py
python3 analysis/design_checks.py
c++ -std=c++17 -O2 -Wall -Wextra -pedantic firmware/check.cpp -o /tmp/luna44-check
/tmp/luna44-check
```

[The Python comparison](analysis/compare_runs.py) reads the [two reported results](analysis/floor_tests.csv). The [C++ harness](firmware/check.cpp) exercises selected original control routines with synthetic inputs, including 101 pivot samples and 67,601 poses on the interpolated reference. [Firmware notes](firmware/) explain the tests and source line ranges.

**Reproduction limits.** The desktop checks verify control logic and the arithmetic behind the comparison. The project archive contained two sketches, a report and four recordings. Without raw logs or editable Simulink models, the floor runs cannot be replayed. The firmware excerpts omit the hardware drivers.

**Sources.** DTU 34765, *Digital Control · Final Project Report*, 9 December 2026. Figures 1, 2, 4 and 6–9 show the hardware, models and trials. Tables 1–7 give the design and results. The stills come from floor tests recorded on 27 November 2026. The CSV, desktop checks and geometric comparison were prepared for this portfolio.
