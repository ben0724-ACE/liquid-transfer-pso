# Liquid Transfer Optimization with PSO

This project uses particle swarm optimization (PSO) to find a liquid-transfer speed profile for an indexed packaging line.

## Python simulation

- `simulation/factory_line.py` defines the production cycle, runs PSO and compares the results.
- `simulation/baseline.py` defines the motion profile and liquid slosh model.
- `simulation/optimize.py` implements PSO and checks motion limits.
- `simulation/project_paths.py` defines output paths.

Start with `factory_line.py`, then read `baseline.py` and `optimize.py`. Python 3.9 or later and matplotlib are required. From the repository root, run:

```sh
python3 -m pip install matplotlib
python3 simulation/factory_line.py --verbose
```

The program writes `results/factory_line_results.csv` and comparison plots in `assets/plots/`. It searches a shared profile and a separate profile for each of the two simulated liquids.

## STM32F407

- `stm32f407/firmware/planner.c` contains the embedded model and PSO.
- `stm32f407/firmware/board.c` handles the key, display and motor commands.
- `stm32f407/firmware/` also contains hardware headers, startup code and the linker script.
- `stm32f407/tools/` contains the host and firmware build scripts, model comparison, host demo and SRAM loader.

Start with `planner.c`, then read `board.c`. To build and run the host demo after running the Python simulation:

```sh
cd stm32f407
sh tools/build_host.sh
./build/planner_demo 12.32
python3 tools/check_against_python.py
```

The firmware build requires an Arm GNU toolchain. The SRAM loader uses the standard Python library on macOS or Linux. The encoder measures motor speed; liquid rise is predicted by the model.
