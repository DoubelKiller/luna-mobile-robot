# Luna 44 · Inside the two planners

**Eduard Lych · DTU 34765 Digital Control · December 2026**

How can the reference path miss the original floor marking by about 2 cm while the robot follows its reference closely? The rolling planner deliberately rounds each corner. The two distances answer different questions.

## Read the control code

I wrote both motion planners and the wheel-speed and turn-rate control code for the Teensy 4.1. I tuned the controllers on Luna 44 and used the recorded speed and heading to check how each planner handled the corners. Both sketches extend the DTU base firmware. Its [MIT licence notice](NOTICE.txt) is included here.

| Source | What to look for |
| --- | --- |
| [Wheel and turn-rate PI](feedback.inc) | The wheel controllers update every 0.5 ms. The turn-rate loop updates every 20 wheel cycles. Integration stops in a direction that would push the output farther into saturation. |
| [Shared guidance](guidance.inc) | Geometry, steering limits and the braking cap allow for 0.12 s of drive response before deceleration. |
| [Stop and turn](pivot.inc) | A quintic heading profile starts and ends with zero angular speed and acceleration. A separate check waits for low measured motion before leaving the pivot. |
| [Rolling corners](rolling.inc) | The planner projects the current pose onto nearby segments. Limiting the search to this neighbourhood keeps the reference from jumping between parallel lanes. Steering combines curvature feedforward, heading correction and lateral correction. |
| [R2 settings](settings.h) and [trajectory](rolling_100_quick.h) | The 100 mm trim applies along both adjoining segments at each junction. The 677 reference points store position, heading, curvature and planned speed over 5.39217 m. |
| [Arc speed control](arc_control.h) | Policy 4 allows the nominal 0.95 m/s arc cap to rise to 1.05 m/s near the middle. Persistent radial error or disagreement between yaw-rate estimates lowers the ceiling for the remainder of the run. |

## Run the desktop checks

From this directory, compile the [new test harness](check.cpp) with a C++17 compiler.

```sh
c++ -std=c++17 -O2 -Wall -Wextra -pedantic check.cpp -o /tmp/luna44-check
/tmp/luna44-check
```

The test compiles the original controller functions. It supplies ideal poses and a synthetic clock, stubs phase bookkeeping and leaves the alternate endpoint capture disabled so that the distance trigger is exercised. It also checks pivot readiness and the effect of brief and sustained disturbances on the arc speed cap.

**Recovering from ±8 V saturation.** The wheel PI test builds up an integral term and drives the command to the voltage limit. It then reverses the speed error. The first reversed sample cancels the previous one in the trapezoidal average. On the next sample the integral must start unwinding even while the output stays clipped. The test checks that the command subsequently comes off the limit and both saturation flags clear. It exercises both polarities.

| Calculation | Result |
| --- | --- |
| Entry pivot, 101 fractions of the planned motion | 0.63564 s planned duration |
| Maximum distance from the marking at the 677 stored R2 nodes | 19.57 mm |
| Maximum sampled distance with 100 subdivisions per segment, 67,601 poses | 21.40 mm |

The nearest part of the original marking can switch from the straight to the circle between two table nodes. The distance can therefore peak between them. The 21.40 mm figure describes the sampled **planned geometry**. In the actual rolling trial, the report gives **20.5 mm** peak deviation from the marking using 50 ms odometry samples. The cross-track error relative to the rounded path at that instant was **2.8 mm**.

## Tracking fault regression

The [desktop harness](check.cpp) drives [trackingOK](guidance.inc#L139-L153) with synthetic cross-track and heading errors of both signs. The limits themselves are accepted. A 0.39 s excursion must still be tolerated. Returning inside the limits clears the timer. A second excursion lasting 0.41 s must trigger `OutcomeTracking`. The two samples bracket the 0.40 s delay. This checks the fault decision only. No motor output or hardware stop is exercised.

## What the archive covers

The four `.inc` files preserve selected lines from the two `basebot_9.ino` sketches. Comments above each section give the original line numbers. The shared PI implementation appears in lines 649–746 of the stop sketch and 716–813 of the rolling sketch. The two rolling headers containing the arc controller and reference table are unchanged. The settings file contains only the active R2 definitions.

The stop sketch uses an 8 mm return-lane trim. The floor trial analysed in the report used 4 mm. The introductory comment in that sketch mentions a 0.95 m/s arc cap, while the active declaration at line 78 is 1.05 m/s. The separate rolling build starts from the table cap and adjusts it online.

The desktop checks run without board drivers, motor outputs or physical sensor readings. They do not reconstruct the recorded floor trials or produce a flashable Teensy build.
