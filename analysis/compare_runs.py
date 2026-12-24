"""Reproduce the Luna 44 floor-test comparison with standard Python 3.

Source: DTU 34765 Digital Control, final project report dated 9 December 2026.
The companion CSV transcribes the two completed full-route tests dated
27 November 2026. Blank fields mean unavailable or inapplicable, never zero.

* Table 7 (printed p. 20) supplies the four performance metrics.
* Sections 6.1–6.3 (pp. 18–20) give the phase, trims, blend speeds, duration
  of both junction manoeuvres combined, and distances at the rolling peak.
* Sections 5.2–5.4 (pp. 17–18) document timing, trims and final tolerances.

There is one observation per strategy. These are summaries from odometry.
They cannot establish repeatability or recover peaks between 50 ms samples.
"""

import csv
from decimal import Decimal
from math import radians
from pathlib import Path

DATA = Path(__file__).with_name("floor_tests.csv")
STOP, ROLL = "Stop and turn", "Rolling corners"

# Eq. 32 measures the greatest sampled distance to the nearest point of the
# original marking. The final two rows compare the last pose with a single
# target, using distance and the magnitude of the wrapped angle respectively.
METRICS = (
    ("driving_s", "Driving time (s)"),
    ("max_sampled_marking_distance_mm", "Peak sampled distance to marking (mm)"),
    ("final_position_error_mm", "Final position error (mm)"),
    ("final_heading_error_deg", "Final heading error (deg)"),
)
TEXT_FIELDS = {"test_date", "strategy", "peak_section"}


def read_runs(path=DATA):
    """Load one row per strategy, preserving the precision of the printed table."""
    runs = {}
    with Path(path).open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            if None in row or None in row.values():
                raise ValueError("Column count differs from the CSV header")
            name = row["strategy"]
            if name in runs:
                raise ValueError(f"Duplicate strategy: {name}")
            for key, raw in row.items():
                if key in TEXT_FIELDS:
                    continue
                value = Decimal(raw) if raw else None
                if value is not None and (not value.is_finite() or value < 0):
                    raise ValueError(f"Invalid {key} for {name}")
                row[key] = value
            if any(row[key] is None for key, _ in METRICS) or not row["driving_s"]:
                raise ValueError(f"Missing metric or zero duration for {name}")
            runs[name] = row
    if set(runs) != {STOP, ROLL}:
        raise ValueError("Expected one completed test per strategy")
    return runs[STOP], runs[ROLL]


def meets_final_tolerances(run):
    """Apply the reported limits to the final pose only. Heading is stored in degrees."""
    return (run["final_position_error_mm"] <= 30
            and radians(float(run["final_heading_error_deg"])) <= 0.05)


def comparison(stop, rolling):
    """Return signed changes from the stop-and-turn baseline and time saved in percent."""
    change = {key: rolling[key] - stop[key] for key, _ in METRICS}
    saved_pct = -100 * change["driving_s"] / stop["driving_s"]
    return change, saved_pct


def main():
    stop, rolling = read_runs()
    change, saved_pct = comparison(stop, rolling)

    # Check the transcribed figures against the report's stated totals in §6.3.
    assert stop["test_date"] == rolling["test_date"] == "2026-11-27"
    assert -change["driving_s"] == Decimal("1.59")
    assert round(saved_pct, 1) == Decimal("14.7")
    assert 0 < stop["junction_stops_pivots_settling_s"] < stop["driving_s"]
    assert min(rolling["min_entry_blend_m_s"], rolling["min_exit_blend_m_s"]) > 0
    assert stop["return_lateral_trim_mm"] == 4 and rolling["corner_trim_mm"] == 100

    print(f"Luna 44  /  {stop['test_date']}  /  one floor test per strategy\n")
    print(f"{'Metric':39} {STOP:>14} {ROLL:>16} {'Rolling − stop':>16}")
    for key, label in METRICS:
        print(f"{label:39} {stop[key]:>14} {rolling[key]:>16} {change[key]:>+16}")
    passed = sum(map(meets_final_tolerances, (stop, rolling)))
    print(f"\nTime saved relative to stop and turn    {saved_pct:.1f}%")
    print(f"Final poses within 30 mm and 0.05 rad  {passed}/2")
    print(f"Two junction manoeuvres combined       {stop['junction_stops_pivots_settling_s']} s")
    print(f"Peak sections                          {stop['peak_section']} / {rolling['peak_section']}")
    print(f"Minimum blend speeds (entry / exit)    {rolling['min_entry_blend_m_s']} / "
          f"{rolling['min_exit_blend_m_s']} m/s")

    # The two distances have different reference curves. Do not subtract them.
    print(f"\nAt the rolling peak, the planned point was "
          f"{rolling['reference_to_marking_at_peak_mm']} mm from the marking.")
    print(f"Cross-track error to the rounded path at that sample was "
          f"{rolling['cross_track_to_rounded_path_at_peak_mm']} mm.")
    print("Odometry sampled every 50 ms. The two trials do not measure repeatability.")
    print("Driving includes pivots and settling, excludes calibration and the final coast.")
    print("The tested return trim was 4 mm. The submitted stop-and-turn sketch uses 8 mm.")
    print("Table 7 gives a 1.2 mm peak difference. The conclusion says about 2 mm.")


if __name__ == "__main__":
    main()
