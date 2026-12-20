# emu

The emulator: fake servos, buses and floor, scenarios, runs. `brodylib.py` loads the real C code (built as `build/libbrody.so`) into Python; `make -C emu shared` builds it. The site is in `site/`, the tests in `tests/`.

Filled by tasks 2.10 (fake servos), 2.12 (the emulated body), 2.16 (live) of [the plan](../docs/campaign/tasks.md).
