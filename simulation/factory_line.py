"""Simulate a single-lane indexed fill-and-seal line for two beverage recipes."""

import argparse
import csv
from dataclasses import dataclass, replace
from math import pi
from typing import Optional

from baseline import Cup, MotionProfile, simulate
from optimize import SEEDS, motion_violation, particle_swarm
from project_paths import RESULTS_PATH, SIMULATION_ASSETS


PITCH_M = 0.160
FILL_VOLUME_ML = 300.0
FILL_OVERHEAD_S = 0.12
SEAL_S = 0.55
CUP = replace(Cup(), liquid_depth_m=FILL_VOLUME_ML * 1e-6 / (pi * Cup().radius_m**2))
BASELINE = MotionProfile(PITCH_M, 0.45, 0.10, 0.45)
FAST_REFERENCE = MotionProfile(PITCH_M, 0.35, 0.0, 0.35)
BOUNDS = ((0.20, 0.90), (0.0, 0.85), (0.20, 0.90))
PARTICLES = 24
UPDATES = 42
# Use a coarser time step during the search and recheck each seed's winner.
SEARCH_STEP_S = 0.002
RESULT_STEP_S = 0.001


@dataclass(frozen=True)
class Recipe:
    name: str
    damping_ratio: float
    maximum_fill_rate_ml_s: float

    @property
    def cup(self):
        return replace(CUP, damping_ratio=self.damping_ratio)


RECIPES = (Recipe("Low damping", 0.030, 420), Recipe("High damping", 0.180, 260))
COMMON_FILL_RATE = min(recipe.maximum_fill_rate_ml_s for recipe in RECIPES)


@dataclass(frozen=True)
class Cycle:
    move_s: float
    fill_s: float
    settle_s: float
    seal_s: float
    excursion_m: float

    @property
    def seal_branch_s(self):
        return self.settle_s + self.seal_s

    @property
    def dwell_s(self):
        # Filling and settling plus sealing run in parallel during each stop.
        return max(self.fill_s, self.seal_branch_s)

    @property
    def cycle_s(self):
        return self.move_s + self.dwell_s

    @property
    def throughput(self):
        return 60 / self.cycle_s

    @property
    def dwell_limit(self):
        if abs(self.fill_s - self.seal_branch_s) <= 0.001:
            return "Both"
        return "Filling" if self.fill_s > self.seal_branch_s else "Settling + sealing"


def evaluate(profile, recipe, fill_rate_ml_s, step_s):
    liquid = simulate(profile, recipe.cup, step_s)
    return Cycle(
        move_s=liquid.arrival_s,
        fill_s=FILL_OVERHEAD_S + FILL_VOLUME_ML / fill_rate_ml_s,
        settle_s=liquid.wait_s,
        seal_s=SEAL_S,
        excursion_m=liquid.peak_excursion_m,
    )


def rank(profile, recipes, step_s):
    """Return (constraint flag, cycle time or measured excess) for PSO."""
    # Tuple ordering ranks every feasible profile ahead of infeasible ones.
    excess = motion_violation(profile)
    if excess > 1e-12:
        return 1, excess

    cycles = [
        evaluate(profile, recipe, recipe.maximum_fill_rate_ml_s, step_s)
        for recipe in recipes
    ]
    excess = max(
        cycle.excursion_m / recipe.cup.excursion_limit_m - 1
        for recipe, cycle in zip(recipes, cycles)
    )
    if excess > 0:
        return 1, excess

    # Equal numbers of cups from each recipe for the shared-profile benchmark.
    return 0, sum(cycle.cycle_s for cycle in cycles) / len(cycles)


def optimize_profile(recipes, *, verbose=False):
    # Each particle stores the acceleration, cruise and deceleration durations.
    def objective(point):
        return rank(MotionProfile(PITCH_M, *point), recipes, SEARCH_STEP_S)

    if verbose:
        recipe_names = ", ".join(recipe.name for recipe in recipes)
        print(f"\nPSO search: {recipe_names}")
    candidates = []
    for seed in SEEDS:
        point, _ = particle_swarm(
            BOUNDS, None, objective, seed, particle_count=PARTICLES, iterations=UPDATES,
        )
        profile = MotionProfile(PITCH_M, *point)
        score = rank(profile, recipes, RESULT_STEP_S)
        candidates.append((score, profile, seed))
        if verbose:
            status = (
                f"cycle {score[1]:.6f} s"
                if score[0] == 0 else f"relative constraint excess {score[1]:.5g}"
            )
            print(f"  seed {seed:2d} | move {profile.arrival_s:.4f} s | {status}", flush=True)

    score, profile, seed = min(candidates, key=lambda item: item[0])
    if score[0] != 0:
        raise RuntimeError("None of the PSO runs produced a feasible transfer profile.")
    return profile, seed


@dataclass(frozen=True)
class Result:
    strategy: str
    recipe: Recipe
    profile: MotionProfile
    fill_rate_ml_s: float
    cycle: Cycle
    search_seed: Optional[int] = None

    @property
    def feasible(self):
        return (
            motion_violation(self.profile) <= 1e-12
            and self.fill_rate_ml_s <= self.recipe.maximum_fill_rate_ml_s
            and self.cycle.excursion_m <= self.recipe.cup.excursion_limit_m
        )


def compare(shared, dedicated):
    results = []
    for recipe, own, other in zip(RECIPES, dedicated, reversed(dedicated)):
        # The filling-only case keeps the reference motion but uses the recipe's fill rate.
        for strategy, (profile, seed), fill_rate in (
            ("Shared preset", (BASELINE, None), COMMON_FILL_RATE),
            ("Recipe filling only", (BASELINE, None), recipe.maximum_fill_rate_ml_s),
            ("Shared PSO profile", shared, recipe.maximum_fill_rate_ml_s),
            ("Recipe-specific PSO", own, recipe.maximum_fill_rate_ml_s),
            ("Fast index check", (FAST_REFERENCE, None), recipe.maximum_fill_rate_ml_s),
            ("Other recipe's PSO", other, recipe.maximum_fill_rate_ml_s),
        ):
            cycle = evaluate(profile, recipe, fill_rate, RESULT_STEP_S)
            results.append(Result(strategy, recipe, profile, fill_rate, cycle, seed))
    return results


def save_results(path, results):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow((
            "recipe", "strategy", "damping_ratio", "fill_rate_ml_s", "rise_s", "cruise_s",
            "fall_s", "peak_speed_m_s", "peak_acceleration_m_s2", "index_s", "fill_s",
            "settle_s", "seal_s", "dwell_s", "cycle_s", "cups_min", "dwell_limit",
            "peak_excursion_mm", "excursion_limit_mm", "feasible", "search_seed",
        ))
        for row in results:
            recipe, profile, cycle = row.recipe, row.profile, row.cycle
            writer.writerow((
                recipe.name, row.strategy, recipe.damping_ratio, row.fill_rate_ml_s,
                profile.rise_s, profile.cruise_s, profile.fall_s, profile.peak_speed,
                profile.peak_acceleration, cycle.move_s, cycle.fill_s, cycle.settle_s,
                cycle.seal_s, cycle.dwell_s, cycle.cycle_s,
                cycle.throughput if row.feasible else "",
                cycle.dwell_limit, cycle.excursion_m * 1000,
                recipe.cup.excursion_limit_m * 1000, row.feasible, row.search_seed,
            ))


def plot_comparison(path, results):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Patch

    ink, muted = "#183041", "#607583"
    index_color = "#175884"
    dwell_colors = {"Filling": "#749182", "Settling + sealing": "#BA8B59", "Both": "#797B96"}
    extra_checks = {"Fast index check", "Other recipe's PSO"}
    results = [row for row in results if row.strategy not in extra_checks and row.feasible]
    end = max(row.cycle.cycle_s for row in results)
    fig = Figure(figsize=(13.4, 7.1), facecolor="white")
    FigureCanvasAgg(fig)
    fig.text(.09, .93, "Cycle time for two beverage recipes", color=ink, fontsize=23, weight="bold")
    fig.text(.09, .872, "Same single-lane cup line, 300 mL fill and film seal",
             color=muted, fontsize=11)

    stages = fig.add_axes((.09, .62, .84, .18))
    stages.set_axis_off()
    for x, title, detail in (
        (.14, "Fill", "Recipe-specific flow rate"),
        (.50, "Index", "160 mm servo transfer"),
        (.86, "Seal", "Settle when needed, then heat-seal"),
    ):
        stages.text(x, .68, title, ha="center", va="center", fontsize=13, weight="bold", color=ink,
                    bbox=dict(boxstyle="round,pad=.38", fc="#ECF2F6", ec="#C8D5DE"))
        stages.text(x, .22, detail, ha="center", fontsize=9.5, color=muted)
    for left, right in ((.23, .41), (.59, .77)):
        stages.annotate("", xy=(right, .68), xytext=(left, .68),
                        arrowprops=dict(arrowstyle="-|>", color=index_color, lw=1.2))
    fig.text(.09, .557, "Filling and sealing run in parallel while the carrier is stopped.",
             fontsize=10, color=muted)

    layout = fig.add_gridspec(1, 2, left=.235, right=.955, top=.47, bottom=.20, wspace=.27)
    for column, recipe in enumerate(RECIPES):
        axis = fig.add_subplot(layout[0, column])
        rows = [row for row in results if row.recipe == recipe]
        for index, row in enumerate(rows):
            cycle = row.cycle
            axis.barh(index, cycle.move_s, height=.59, color=index_color)
            axis.barh(index, cycle.dwell_s, left=cycle.move_s, height=.59,
                      color=dwell_colors[cycle.dwell_limit])
            axis.text(cycle.cycle_s + .05, index, f"{cycle.throughput:.1f} cups/min",
                      fontsize=9.5, va="center", color=ink)
        axis.set_yticks(range(len(rows)), [row.strategy if column == 0 else "" for row in rows])
        axis.invert_yaxis()
        axis.set(xlim=(0, end + .82), xlabel="Cycle time (s)")
        axis.set_title(recipe.name, loc="left", color=ink, weight="semibold", fontsize=13, pad=12)
        axis.spines[["top", "right", "left"]].set_visible(False)
        axis.tick_params(axis="y", length=0, pad=8, labelsize=10)
        axis.set_axisbelow(True)
        axis.grid(axis="x", color="#E1E7EA")

    active = {row.cycle.dwell_limit for row in results}
    keys = [Patch(facecolor=index_color, label="Index movement")]
    keys += [Patch(facecolor=color, label=f"Dwell limited by {label.lower()}")
             for label, color in dwell_colors.items() if label in active and label != "Both"]
    if "Both" in active:
        keys.append(Patch(facecolor=dwell_colors["Both"], label="Both dwell branches tied"))
    fig.legend(handles=keys, loc="lower center", bbox_to_anchor=(.5, .076),
               frameon=False, ncol=len(keys), labelcolor=ink, fontsize=9)
    fig.savefig(path, dpi=175)


def plot_slosh_comparison(path, results):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.ticker import MultipleLocator

    ink, muted, fast_color = "#183041", "#657C8B", "#175884"
    limit_color, zone_color = "#9B5927", "#F8EDE3"
    fig = Figure(figsize=(11.8, 5.5), facecolor="white")
    FigureCanvasAgg(fig)
    layout = fig.add_gridspec(1, 2, left=.09, right=.96, top=.70, bottom=.23, wspace=.24)
    fig.text(.09, .925, "Liquid rise during the same cup transfer", fontsize=22,
             weight="bold", color=ink)
    shared_s = next(row.cycle.move_s for row in results if row.strategy == "Shared PSO profile")
    fast_s = next(row.cycle.move_s for row in results
                  if row.strategy == "Recipe-specific PSO" and row.recipe == RECIPES[1])
    fig.text(.09, .858,
             f"Same cup and 300 mL fill. Shared step {shared_s:.3f} s. "
             f"High-damping step {fast_s:.3f} s.",
             fontsize=11, color=muted)

    for column, recipe in enumerate(RECIPES):
        axis = fig.add_subplot(layout[0, column])
        by_strategy = {row.strategy: row for row in results if row.recipe == recipe}
        shared = by_strategy["Shared PSO profile"]
        high_recipe_strategy = "Other recipe's PSO" if column == 0 else "Recipe-specific PSO"
        high_profile = by_strategy[high_recipe_strategy]
        rim_mm = 1000 * (recipe.cup.rim_height_m - recipe.cup.liquid_depth_m)
        limit_mm = 1000 * recipe.cup.excursion_limit_m
        axis.axhspan(limit_mm, rim_mm, facecolor=zone_color)
        axis.axhline(limit_mm, color=limit_color, linestyle=":", linewidth=1.4)
        axis.axhline(rim_mm, color=muted, linewidth=.8)
        axis.text(1.055, limit_mm - .24, f"{limit_mm:.2f} mm rise limit", ha="right", va="top",
                  color=limit_color, fontsize=9)
        axis.text(1.055, rim_mm + .10, "Cup rim", ha="right", va="bottom",
                  color=muted, fontsize=9)

        for result, color, style, label in (
            (shared, muted, "--", "Shared PSO"),
            (high_profile, fast_color, "-", "High-damping PSO"),
        ):
            run = simulate(result.profile, recipe.cup, RESULT_STEP_S)
            points = [(row[0], abs(row[4]) * 1000) for row in run.rows if row[0] <= 1.06]
            times, rises = zip(*points)
            axis.plot(times, rises, color=color, linestyle=style, linewidth=1.6,
                      label=f"{label}  {result.cycle.excursion_m * 1000:.2f} mm")
            peak_time, peak_mm = max(points, key=lambda point: point[1])
            axis.plot(peak_time, peak_mm, "o", markersize=4.8,
                      color=color if result.feasible else limit_color)
        axis.set(xlim=(0, 1.06), ylim=(0, 16.4), xlabel="Time since index start (s)")
        axis.set_title(recipe.name, loc="left", color=ink, fontsize=12, weight="semibold", pad=8)
        axis.xaxis.set_major_locator(MultipleLocator(.2))
        axis.yaxis.set_major_locator(MultipleLocator(4))
        axis.tick_params(labelsize=9, colors=ink)
        axis.spines[["top", "right"]].set_visible(False)
        axis.grid(axis="y", color="#E3EAEE")
        axis.set_axisbelow(True)
        if column == 0:
            axis.set_ylabel("Rise above still level (mm)", color=ink)
        axis.legend(loc="upper left", bbox_to_anchor=(0, -.22), frameon=False, fontsize=9,
                    borderaxespad=0, labelcolor=ink)
    fig.text(.09, .035, "Shaded band shows the 3 mm clearance reserved below the rim.",
             fontsize=9, color=muted)
    fig.savefig(path, dpi=175)


def main(verbose=False):
    print("Searching for a shared motion profile and one profile per recipe...", flush=True)
    shared = optimize_profile(RECIPES, verbose=verbose)
    dedicated = tuple(optimize_profile((recipe,), verbose=verbose) for recipe in RECIPES)
    results = compare(shared, dedicated)
    print("\nFactory-line simulation results")
    for row in results:
        cycle = row.cycle
        output = f"{cycle.throughput:.2f} cups/min" if row.feasible else "outside modeled limits"
        print(f"{row.recipe.name:12} {row.strategy:20} {cycle.cycle_s:.6f} s, "
              f"{output}, peak {1000 * cycle.excursion_m:.4f} mm, "
              f"dwell {cycle.dwell_limit}")
    RESULTS_PATH.parent.mkdir(parents=True, exist_ok=True)
    save_results(RESULTS_PATH, results)
    SIMULATION_ASSETS.mkdir(parents=True, exist_ok=True)
    plot_comparison(SIMULATION_ASSETS / "slide08_throughput_detail.png", results)
    plot_slosh_comparison(SIMULATION_ASSETS / "slide09_liquid_rise_cross_check.png", results)
    print(f"\nResults saved to {RESULTS_PATH}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--verbose", action="store_true", help="show the rechecked result for each PSO seed"
    )
    main(verbose=parser.parse_args().verbose)
