# tools

Checks of the repository (`check-symbols.py`, `check-links.py`, with tests in `tests/`) and, later, the bench tools for the servos.

Filled by task 2.1 (the checks) and 4.1 (the bench tool) of [the plan](../docs/campaign/tasks.md).

## gen_params.py

`gen_params.py` reads `params/robot.toml` and writes `core/include/brody/params.h` (lengths in mm, angles in radians, single precision) and `emu/model.json` (units of the file, with the servo numbers of each leg and bus, and the SHA-256 of the parameter file). `make params` regenerates both; `gen_params.py --check` (part of `make check`) exits 1 and names the file when a committed one is stale; `--params FILE --out-dir DIR` writes elsewhere. A missing or absurd value stops it with a message that names the key. The Python side reads the model with `emu/model.py`.

## The ESP32-S3 build

`get-esp32-toolchain.py` downloads one pinned release of Espressif's cross compiler (`xtensa-esp-elf`, for Linux x86-64) from Espressif's release page, checks its SHA-256 (written in the script) and unpacks it into `build/toolchain/`; `make esp32-toolchain` runs it. `esp32-report.py` is run by `make esp32` after the libraries are compiled for the chip: it writes `build/esp32/report.txt` (sizes, the ten largest stack frames) and exits 1 on a reference to a double-precision helper, a stack frame above 1024 bytes, or a symbol that `check-symbols.py` does not allow. See [firmware](../firmware/README.md#the-libraries-for-the-chip-make-esp32).
