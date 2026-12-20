# firmware

The ESP-IDF project of the body controller.

Filled by task 5.1 of [the plan](../docs/campaign/tasks.md).

## The libraries for the chip: `make esp32`

The three libraries (`core/`, `bus/`, `body/`) are written for the ESP32-S3 but run in the emulator on a PC. `make esp32` (task 2.23) compiles every source of the three for the chip with Espressif's own cross compiler, in CI and on a PC, with no hardware. The compiler is the `xtensa-esp32s3-elf-gcc` of Espressif's crosstool-NG release `esp-14.2.0_20260121` (GCC 14.2.0); `make esp32-toolchain` downloads that one release from Espressif's release page, checks its SHA-256 (written in `tools/get-esp32-toolchain.py`) and unpacks it into `build/toolchain/` (ignored by git); nothing is installed in the system. `make check` does the build when the compiler is there and prints one line that it was skipped when it is not.

The options are the warnings of the PC build (C11, `-Wall -Wextra -Werror -pedantic -Wshadow -Wdouble-promotion -Wfloat-conversion`) and the ones Espressif's SDK passes for this chip (`-mlongcalls`, `-ffunction-sections -fdata-sections`, `-fno-jump-tables -fno-tree-switch-conversion`, `-fstrict-volatile-bitfields`, `-Os`), see `mk/esp32.mk`. The output is three static libraries in `build/esp32/` and `build/esp32/report.txt` (written by `tools/esp32-report.py`, and shown in the summary of the CI job `esp32`).

**What it proves.**

- The code compiles for the chip with the warnings as errors, with no source changed for it.
- It uses no double-precision arithmetic. The chip has a hardware unit for single precision only; a `double` runs as a call to a routine of libgcc (`__adddf3` and the like), tens of times slower, and a call to `sin` instead of `sinf` does the same. The report lists every such reference in every object, and the build fails if the list is not empty.
- It fits, and the stack stays small: no function has a frame above 1024 bytes (the limit is a choice written in the script; the control task runs on a stack of a few KB).
- It needs nothing from the system that the chip does not have: no allocator, no input/output (the rule of `tools/check-symbols.py`, applied to the objects for the chip).

**What it does NOT prove.** The time of a control cycle on the real chip (the number of instructions says little about the time: cache, flash, the other tasks, the interrupts); the drivers (serial ports, Wi-Fi, pins, the timer that gives the 20 ms), which are the firmware's and are not written; the timing of the serial bus to the servos; that the code, once linked with the SDK, boots. The sizes are of the libraries alone, before the linker drops what is not called, and without the SDK, which is much larger.

**The numbers** (of the first run, `-Os`, GCC 14.2.0; they move with the code, the CI summary has the current ones):

| library | text (code and constants) | data | bss |
|---|---:|---:|---:|
| core | 16008 | 0 | 0 |
| bus | 2722 | 0 | 0 |
| body | 7455 | 0 | 0 |
| total | 26185 | 0 | 0 |

No reference to a double-precision helper. The largest stack frame is 432 bytes (`process` in `body/src/legs.c`), then 336 (`brody_legs_run`) and 320 (`blend_to` and `brody_core_step` in `core/src/core.c`). The emulator and its limits: [emulation.md](../docs/emulation.md#what-the-emulator-cannot-tell).

