"""Compare the built C model and its chosen curves with the original Python model."""
import csv
from pathlib import Path
import subprocess
import sys

here = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(here.parent / "simulation"))
from factory_line import BASELINE, RECIPES, evaluate
from baseline import MotionProfile, MAX_ACCEL_M_S2, MAX_SPEED_M_S

from project_paths import RESULTS_PATH

recipe = RECIPES[0]
exe = here / "build" / "planner_demo"


def run(limit, profile=None):
    args = [str(exe), str(limit)]
    if profile:
        args.extend(map(str, (profile.rise_s, profile.cruise_s, profile.fall_s)))
    output = subprocess.check_output(args, text=True)
    return list(map(float, output.splitlines()[-1].split(",")))


def cross_check(result, limit):
    profile = MotionProfile(BASELINE.distance_m, *result[:3])
    reference = evaluate(profile, recipe, recipe.maximum_fill_rate_ml_s, 0.001)
    critical = min(limit / 1000, recipe.cup.excursion_limit_m)
    feasible = (reference.excursion_m <= critical and profile.peak_speed <= MAX_SPEED_M_S
                and profile.peak_acceleration <= MAX_ACCEL_M_S2)
    expected = [reference.move_s, profile.peak_speed, profile.peak_acceleration,
                1000 * reference.excursion_m, reference.settle_s, reference.cycle_s]
    tolerance = [2e-6, 2e-6, 1e-5, 0.01, 0.005, 0.005]
    for c, python, allowed in zip(result[3:9], expected, tolerance):
        assert abs(c - python) <= allowed, (c, python, allowed)
    assert bool(result[9]) == feasible, (limit, result, expected)
    return reference


with RESULTS_PATH.open(encoding="utf-8", newline="") as stream:
    row = next(r for r in csv.DictReader(stream)
               if r["recipe"] == "Low damping" and r["strategy"] == "Recipe-specific PSO")
dedicated = MotionProfile(BASELINE.distance_m,
                          *(float(row[key]) for key in ("rise_s", "cruise_s", "fall_s")))
for label, profile in (("Conventional", BASELINE), ("Original PSO", dedicated)):
    for limit in (12.32, 8.0):
        result = run(limit, profile)
        cross_check(result, limit)
        print(f"{label:12} {limit:5.2f} mm: {result[6]:.4f} mm peak, "
              f"{'feasible' if result[9] else 'infeasible'}")

for limit in (12.32, 8.0):
    result = run(limit)
    reference = cross_check(result, limit)
    assert result[9], result
    print(f"C search     {limit:5.2f} mm: {reference.move_s:.4f} s move, "
          f"{1000 * reference.excursion_m:.4f} mm peak, {reference.throughput:.3f} cups/min")

too_tight = subprocess.run([str(exe), "0.0001"], capture_output=True, text=True)
assert too_tight.returncode == 1 and "No feasible profile found" in too_tight.stdout
print("C/Python agreement and no-feasible-profile path verified.")
