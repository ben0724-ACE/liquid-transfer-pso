#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off -Ifirmware \
    firmware/planner.c tools/planner_demo.c -lm -o build/planner_demo
