# tools

Checks of the repository (`check-symbols.py`, `check-links.py`, with tests in `tests/`) and, later, the bench tools for the servos.

Filled by task 2.1 (the checks) and 4.1 (the bench tool) of [the plan](../docs/campaign/tasks.md).

## gen_params.py

`gen_params.py` reads `params/robot.toml` and writes `core/include/brody/params.h` (lengths in mm, angles in radians, single precision) and `emu/model.json` (units of the file, with the servo numbers of each leg and bus, and the SHA-256 of the parameter file). `make params` regenerates both; `gen_params.py --check` (part of `make check`) exits 1 and names the file when a committed one is stale; `--params FILE --out-dir DIR` writes elsewhere. A missing or absurd value stops it with a message that names the key. The Python side reads the model with `emu/model.py`.
