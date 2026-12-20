# params

`robot.toml` is the only place where lengths, limits, mounting angles, masses and servo limits are written. `make params` runs `tools/gen_params.py`, which writes `core/include/brody/params.h` (the core, radians, single precision) and `emu/model.json` (the emulator, the units of the file); both are committed and `make check` fails when they are stale. Never edit them by hand.
