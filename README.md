# Luna 44 · Mobile robot control

[![Automated checks](https://github.com/DoubelKiller/luna-mobile-robot/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DoubelKiller/luna-mobile-robot/actions/workflows/ci.yml) · [Engineering portfolio](https://github.com/DoubelKiller)

**Eduard Lych · DTU 34765 Digital Control · December 2026**  
Teensy 4.1 · C++ · System identification · Digital PI control · MATLAB / Simulink

Can a robot turn a sharp corner faster without losing its stopping accuracy? I programmed two ways for Luna 44 to drive the same marked course. In the two runs I compared, rounding the corners saved **1.59 s**. The robot strayed **1.2 mm farther** from the original line at its worst sampled point and finished **1.0 mm closer** to the target, according to its odometry.

[Control code](firmware/) · [Floor-test data](analysis/floor_tests.csv) · [Run the checks](#reproduce-the-comparison)

| <img src="assets/luna-44.jpg" alt="Luna 44 with its exposed electronics, two drive wheels and a rear caster" width="305"> | <img src="assets/track.jpg" alt="Luna at the sharp junction between the entry lane and the circular track" width="465"> |
| --- | --- |
| **The platform.** Two DC motors, wheel encoders, a gyroscope and a Teensy 4.1. | **The constraint.** Each straight meets the loop at an angle. At the join, the required heading changes by about 72°. |

**I independently designed, implemented and tested both motion strategies for Luna 44.** I estimated the motor dynamics from voltage-step measurements, wrote the motion-control firmware for the Teensy 4.1 and tuned the wheel-speed and turn-rate PI controllers on the robot. I ran the floor tests, analysed the logs and plotted both trajectories to compare time and accuracy.

## Watch the first corner

The frames in each row are 0.60 s apart. [Enlarge the entry view](assets/hero.jpg). Watch where the axle sits relative to the corner in the black tape.

| Approach | Change of heading | Entry to the arc |
| --- | --- | --- |
| <img src="assets/stop-1.jpg" width="265" alt="Luna approaches the join along the straight"> | <img src="assets/stop-2.jpg" width="265" alt="The axle remains over the join as the body starts to turn"> | <img src="assets/stop-3.jpg" width="265" alt="Luna aligned with the arc after pivoting"> |
| <img src="assets/rolling-1.jpg" width="265" alt="Luna approaching the rolling transition"> | <img src="assets/rolling-2.jpg" width="265" alt="Luna begins rotating before the tape corner"> | <img src="assets/rolling-3.jpg" width="265" alt="Luna already moving onto the arc while turning"> |

**Top row · [Stop and turn](firmware/pivot.inc).** Brake, settle, rotate with zero commanded forward speed, then accelerate. A fifth-order heading profile starts and ends with zero angular speed and acceleration. The wheels must settle before the robot can leave the pivot.

**Bottom row · [Rolling corners](firmware/rolling.inc).** Replace the final 100 mm of the straight and first 100 mm of the arc with a smooth curve. The curve matches position, direction and curvature at both ends. The same construction handles the exit. In the reported run, the minimum forward speeds through the two transitions were **0.146 and 0.158 m/s**.

The stills illustrate the two behaviours. The video files have no confirmed link to individual log records. The measurements below come from the final report.

![Entry and exit detail with original marking dashed and planned transition in blue](assets/transitions.png)

*The 100 mm trim is measured along each segment. It determines where the transition begins and ends. Lateral deviation is a separate measurement.*

## What changed on the floor?

| Full route · 27 November 2026 | Stop and turn | Rolling corners | Rolling − stop |
| --- | ---: | ---: | ---: |
| Driving time | 10.79 s | **9.20 s** | −1.59 s |
| Peak sampled distance to marking | **19.3 mm** | 20.5 mm | +1.2 mm |
| Final position error | 4.4 mm | **3.4 mm** | −1.0 mm |
| Final heading error | 0.69° | **0.13°** | −0.56° |

One complete run per strategy. Timing includes junction stops, turns and settling. It excludes gyro calibration and the final coast. Position comes from wheel travel and integrated gyro heading, sampled for logging every 50 ms. The two runs cannot establish repeatability or independent ground-truth accuracy.

![Measured forward speed and gyro turn rate with two near-zero speed intervals on the blue run](assets/motion.png)

**Where the time went.** The solid blue speed trace drops to nearly zero twice. The two junction manoeuvres took 1.75 s in total. The dashed trace stays above zero through both turns. A [calculation from the submitted path table](analysis/design_checks.py) gives 5.392 m for the rolling reference versus 5.434 m for the marking. Rounding shortened the geometry by only **0.77%**, while recorded driving time fell **14.7%**. The main advantage was keeping the robot moving.

![Odometry traces over the original route with a magnified view of both junctions](assets/trajectories.png)

**Why the widest miss occurred at entry.** The largest rolling deviation was 20.5 mm from the original marking. At that sample, the reference point itself was 20.5 mm from the marking and the robot’s cross-track error relative to that rounded reference was only **2.8 mm**. These distances use different curves. Most of the visible offset was planned.

## From motor measurements to firmware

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

**Reproduction limits.** The measured stop-and-turn trial used 4 mm of return-lane trim. The submitted sketch uses 8 mm. The archive contained two sketches, a report and four recordings. Raw logs and editable Simulink models were absent. The excerpts support desktop testing and omit the hardware drivers.

**Sources.** DTU 34765, *Digital Control · Final Project Report*, 9 December 2026. Figures 1, 2, 4 and 6–9 show the hardware, models and trials. Tables 1–7 give the design and results. The stills come from floor tests recorded on 27 November 2026. The CSV, desktop checks and geometric comparison were prepared for this portfolio.
