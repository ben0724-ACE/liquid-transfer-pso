"""Output paths shared by the desktop experiment and asset generators."""

from pathlib import Path

# Anchor the output folders to the project, even when invoked from elsewhere.
ROOT = Path(__file__).resolve().parent.parent
RESULTS_PATH = ROOT / "results" / "factory_line_results.csv"
SIMULATION_ASSETS = ROOT / "assets" / "plots"
COMBINED_GIF = SIMULATION_ASSETS / "factory_line_demo.gif"
