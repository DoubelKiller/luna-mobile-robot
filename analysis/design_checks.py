"""Recalculate the motor fit, PI starting point and two reference lengths.

Sources: DTU 34765 Group 13 report, Tables 2–4 and equations 7, 14–18 and 27,
plus the submitted R2 header. The checks use no sensor log or hardware.
"""
import cmath
from math import asin, degrees, hypot, isclose, pi
from pathlib import Path
import re


def motor_model():
    # SI units, driven shaft side. Eq. 7 is motor angular speed / applied voltage.
    resistance, inductance = 4.573, 0.003110
    torque, back_emf = 0.00806018, 0.00806018
    drag, inertia = 7.590e-7, 5.58284e-6
    a = inertia * inductance
    b = inertia * resistance + drag * inductance
    c = drag * resistance + torque * back_emf
    # Inertia and delay do not affect DC gain.
    step = (6 - 3) * torque / c
    assert isclose(step, 353.3, abs_tol=0.1)
    print(f"Steady speed change for a 3 V increment: {step:.2f} rad/s")

    # Second-order Pade delay used during design, distinct from the 0.5 ms wheel period.
    omega, integral_ratio = 27.9, 3.0
    s = 1j * omega
    z = 0.010 * s
    delay = (1 - z / 2 + z**2 / 12) / (1 + z / 2 + z**2 / 12)
    plant = torque * delay / (a * s**2 + b * s + c)
    ti = integral_ratio / omega
    pi_factor = 1 + 1 / (ti * s)
    kp = 1 / abs(plant * pi_factor)
    pm = 180 + degrees(cmath.phase(plant * pi_factor))
    assert isclose(kp, 0.084, abs_tol=0.001) and abs(pm - 60) < 0.3
    print(f"Design near {omega} rad/s: Kp = {kp:.4f}, Ti = {ti:.4f} s, phase margin = {pm:.2f} deg")
    print("The 3–6 V step was also used for identification. This is a fit check.")


def route():
    # Inputs here are the printed measurements. The R2 header stores its own copy.
    entry, exit_length, radius, gap = 1.08, 1.58, 0.49, 0.30
    alpha = asin(gap / (2 * radius))
    marking = entry + exit_length + radius * (2 * pi - 2 * alpha)
    header = Path(__file__).resolve().parents[1] / "firmware" / "rolling_100_quick.h"
    text = header.read_text(encoding="utf-8")
    points = [tuple(map(float, re.findall(r"(-?\d+\.\d+)f", line)))
              for line in text.splitlines() if line.strip().startswith("{")]
    assert len(points) == 677 and all(len(row) == 6 for row in points)
    length = points[-1][0]
    chords = sum(hypot(q[1]-p[1], q[2]-p[2]) for p, q in zip(points, points[1:]))
    assert abs(chords - length) < 0.001
    assert isclose(points[-1][1], entry-exit_length, abs_tol=1e-6)
    assert isclose(points[-1][2], gap, abs_tol=1e-6)
    print(f"Clockwise turn at a nominal junction: {90 - degrees(alpha):.2f} deg")
    print(f"Original marking: {marking:.5f} m. R2 reference: {length:.5f} m.")
    print(f"Geometric difference: {(marking-length)*1000:.1f} mm ({100*(1-length/marking):.2f}%).")
    print("These are planned lengths. Corrections, trim and slip affect real travel.")


if __name__ == "__main__":
    motor_model()
    route()
