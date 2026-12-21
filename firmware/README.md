# firmware

The ESP-IDF project of the body controller (task 5.1 of [the plan](../docs/campaign/tasks.md); this is part a, the skeleton: Wi-Fi, the WebSocket server of the body protocol and the update over the air are part b, the serial driver of the servo buses is task 5.2).

## Build and run

```
make -C firmware build        # the image: firmware/build/brody_firmware.bin, with its size
make -C firmware test-build   # the test application: firmware/test_app/build/brody_tests.bin
make -C firmware qemu-test    # boots the test application in Espressif's QEMU; exit 0 only if all tests passed
make firmware                 # the same as build, from the top
```

The targets use `idf.py` when it is on the PATH (an installed ESP-IDF); otherwise they run in the official Docker image `espressif/idf`, as the user of the PC (`--user`, and a `HOME` in `build/idf-home`), with the repository mounted at `/work`, so no file of the work tree belongs to root. The release and the image are written in one place, the top of [`Makefile`](Makefile): ESP-IDF **v6.1.1**, image `espressif/idf@sha256:2b4f966c37ea...` (pinned by digest; the image is 4.2 GB, pulled once). It brings the compiler `xtensa-esp-elf-gcc` 15.2.0 (crosstool-NG `esp-15.2.0_20251204`) and Espressif's QEMU `esp_develop_9.2.2_20260417`. The firmware is **not** part of `make check` (it needs the Docker image or an SDK); CI runs it in the job `firmware`, which also writes the size of the image and the list of tests in its summary.

The compiler of the firmware is the one of the SDK (GCC 15.2.0); the one of `make esp32` below is GCC 14.2.0 from another Espressif release. Both compile the same three libraries without a warning.

## What the skeleton does

- **The libraries are not copied.** [`components/brody_core`, `brody_bus`, `brody_body`](components) are ESP-IDF components whose `CMakeLists.txt` point at `../../../core/src` and so on; a new source in a library is picked up. They are built with C11, `-pedantic -Wshadow -Wdouble-promotion -Wfloat-conversion` on top of the SDK's own `-Wall -Wextra -Werror` and chip options (`-mlongcalls`, `-ffunction-sections -fdata-sections`, `-fno-jump-tables -fno-tree-switch-conversion`, `-fstrict-volatile-bitfields`, `-Os`): [`components/brody_warnings.cmake`](components/brody_warnings.cmake). `main` includes headers of the SDK, which are not `-pedantic` clean, so it has the same set without `-std=c11 -pedantic`. `sdkconfig.defaults` is committed; `sdkconfig` is not. Only the components that are required are built (`MINIMAL_BUILD`): see the note on QEMU below.
- **One control task** ([`main/main.c`](main/main.c)), period 20 ms (`CONFIG_BRODY_CONTROL_PERIOD_MS`, tick of 1 ms), calls `brody_body_run` and counts the overruns (a step longer than the period, or a wake-up that the scheduler gave late) and logs each one. Every 5 seconds it logs the state of the body, its cycles, the overruns and the bytes sent on the buses.
- **The six functions of the machine** (`brody_machine`, [body/README.md](../body/README.md#the-border-with-the-machine-includebrodymsgh-brody_machine)): `now_us` is `esp_timer_get_time`; `power` drives one pin (`CONFIG_BRODY_POWER_GPIO`, default 4, set in `idf.py menuconfig`; low at start); `bus_send` and `bus_recv` are stubs behind [`main/bus_port.h`](main/bus_port.h) (nothing is sent, nothing arrives; the serial driver, a task of its own, replaces `bus_port.c`); `send` logs a line of the body's messages, at most one in half a second; `sense` is a stub with no sensors.
- With no answer on the buses the body stays in `rest` (state 0) and says so in its log: in QEMU, `state=0 cycles=... overruns=0 ... bus tx A=0 B=0 bytes, no answers` (tried: 35 s on the emulated chip, no crash, no overrun).

Image of the first build: 168640 bytes (`.bin`), most of it the SDK.

## The tests on the chip

[`test_app/`](test_app) is a second application. It builds **the same test files as the PC** (`core/test`, `bus/test`, `body/test`; no copy, no edit): each `main` is renamed at compile time (`-Dmain=brody_test_<library>_<file>`), and [`test_app/main/runner.c`](test_app/main/runner.c) calls them one after the other in a task with a 64 KB stack, and ends with `brody tests: N passed, M failed`. The list of the tests, with the name that each prints, is [`test_app/tests.def`](test_app/tests.def).

- **Left out:** `bus/test/bus_fuzz.c` (300000 random transactions) and `body/test/codec_fuzz.c` (400000 random texts). Their count is an `enum` constant of the file, with no knob to turn it down, and the rule is not to edit a test; they stay on the PC (with the sanitizers).
- **External RAM.** `body/test/link_test.c`, `legs_test.c` and `nosense_test.c` hold simulators of 5.3, 3.1 and 0.8 MB in `static` variables (a record of up to 4096 messages each), far more than the 336 KB of internal RAM. The test application therefore puts the `.bss` of the tests in external RAM ([`test_app/main/linker.lf`](test_app/main/linker.lf), `CONFIG_SPIRAM`), which QEMU provides with `-m 16M`. The chip's own largest is 8 MB, so this application is for QEMU only (the firmware itself has a few KB of `.bss` and needs no external RAM).
- **QEMU runs them** with [`tools/qemu-test.py`](tools/qemu-test.py): it joins bootloader, partition table and application in a flash image (`esptool merge-bin`), starts `qemu-system-xtensa -nographic -machine esp32s3 -m 16M`, reads the console until the last line or the timeout (`QEMU_TIMEOUT`, 1800 s by default), and exits 0 only if the last line says `0 failed` and every name of `tests.def` printed `<name>: PASS`.

## What QEMU can and cannot do for this chip

"Tried" is what I ran in the image above (`esp_develop_9.2.2_20260417`); "read" is what the sources say and I did not run.

**Does Espressif's QEMU run ESP32-S3 images?** Yes. Espressif keeps a fork of QEMU with the Xtensa machine `esp32s3` ([github.com/espressif/qemu](https://github.com/espressif/qemu), read), and ESP-IDF documents how to run an application in it: install the tool `qemu-xtensa` (`idf_tools.py install qemu-xtensa`), then `idf.py qemu` or `qemu-system-xtensa -nographic -machine esp32s3 -drive file=flash_image.bin,if=mtd,format=raw` ([ESP-IDF, QEMU](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32s3/api-guides/tools/qemu.html), read; [the ESP32-S3 page of Espressif's toolchain docs](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/esp32s3/README.md), read). **Tried:** the build of this directory boots with the second-stage bootloader, the dual-core start of FreeRTOS and `app_main`, runs the control task, and runs 17 of the libraries' tests; the image of ESP-IDF already contains QEMU. The SDK's own `idf.py qemu` (read in `tools/idf_py_actions/qemu_ext.py`, tried for the boot) adds an e-fuse file that sets the chip revision to 0.3, disables the watchdogs of the timer groups and gives 32 MB of external RAM; this project's script uses the plain command (chip revision 0.0), which was enough. The Espressif page says that Espressif does not support QEMU ([esp-toolchain-docs, qemu](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/README.md), read).

**Which peripherals are emulated?** Per the feature table of [esp-toolchain-docs](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/README.md) (read): UART, the GPIO strapping pins, the timer groups (the watchdogs), the system timer, TWAI, the DMA controller (GDMA), the flash (SPI NOR), crypto (SHA, AES, RSA, HMAC), an Ethernet controller (OpenCores `open_eth`, for a network: `-nic user,model=open_eth`), a virtual RGB panel, and external RAM with `-m 2M..32M` ([the ESP32-S3 page](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/esp32s3/README.md), read). Tried: `info mtree` of the machine lists three UARTs (at 0x60000000, 0x60010000, 0x6002e000: UART0, UART1, UART2), one SPI, GPIO, RMT, TWAI, the system timer and GDMA. UART0 is the console (tried). A pin written through `gpio_set_level` runs without error (tried); that the pin's level can be observed from outside was **not** tried.

**How can a serial port of the emulated chip be connected to a program on the PC?** By QEMU's own options, in the order of the UARTs: the first `-serial` is UART0, the second UART1, the third UART2, and each can be a TCP server (`-serial tcp::5561,server,nowait`), a Unix socket, a pseudo terminal or a file ([QEMU, invocation](https://www.qemu.org/docs/master/system/invocation.html), read; the ESP32-S3 page uses `-serial tcp::5555,server,nowait` for UART0, read). **Tried, with ESP-IDF's UART driver in a small test program (not committed) at 1 Mbaud:**

- **UART1 works in both directions.** A program on the PC connected with a TCP socket to port 5561 received the bytes the chip wrote every second, and the bytes the PC sent (0x55 0x01 0x02) arrived in `uart_read_bytes` of the chip. Bytes written before the PC connects are lost (QEMU `nowait`): the PC end must connect first, or the chip must wait for the first request, as the servo bus does.
- **UART2 did not work in my try.** The chip's `uart_write_bytes` on UART2 and `uart_wait_tx_done` succeeded, but nothing arrived on the third `-serial` (a TCP server that accepted the connection), and bytes sent to it did not reach the chip. I did not find why (the machine has the register block of a third UART, per `info mtree`). This is the first thing for task 2.15 to settle: whether the third `-serial` is not connected to UART2 in this build, or my try was wrong (pins, driver). The fallback is one UART per QEMU, or a build of the fork with a fix.
- Half duplex (the RS-485-like direction control of the real bus) and the real timing of a UART at 1 Mbaud are **not** modeled by anything I could check: `uart_write_bytes` in QEMU delivers bytes at once. Whether the emulated UART gives a byte at the speed of its baud rate was not tried.

**What is missing (read, unless noted).** The feature table marks the GPIO matrix and IO MUX, general-purpose SPI, I2C, I2S, LEDC, RMT, USB, Wi-Fi, SD/MMC and the ULP coprocessor as not supported on the ESP32-S3; the RTC watchdog and secure boot are not emulated either ([ESP32-S3 page](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/esp32s3/README.md)). For this project that means: **no Wi-Fi** (the network is the Ethernet model; part b must be tested with it, or on the real chip); **no I2C or SPI sensors** (the senses of task 2.18 stay on the fake side of `brody_machine`); no real pin levels from outside; no real time: the emulated chip runs at the speed of the PC (the test application takes some minutes to run, mostly `gait_test`), so **QEMU says nothing about whether the 20 ms loop fits on the real chip**: the overrun counter only counts what the emulated clock shows (tried: 0 overruns in 35 s, which proves the loop runs, not its margin). The numbers of the build (size, stack frames) from `make esp32` and the measurement on the real chip (task 5.2) are the ones to trust. Stray detail (tried): without `MINIMAL_BUILD` the application hangs after `sleep_gpio` in QEMU, with the Wi-Fi and radio components linked in (the calibration of the radio at start); with only the required components it boots.

## Findings: the tests that fail on the chip

Run on the emulated ESP32-S3 (15 of 17 pass), two tests of `core/test` fail, and are **not** changed (rule of the task):

- `core/test/states_test.c`: `states: FAIL (line 259): row 1: torque off while standing up`. **Cause found: the test reads uninitialised memory.** `rig_init` fills only `in.angle_rad`, `in.valid` and `in.read_mask` of the `brody_core_input` that lives on the stack of the test; the other fields (voltage, load, temperature...) are whatever the stack held. On the PC, with the sanitizers, the stack happens to be benign; the same file compiled on the PC with `-O0` and no sanitizer fails (`stand in rest: ends in fault, expected standing`), and passes when the test's locals are zeroed (`-ftrivial-auto-var-init=zero` on the test file only) both on the PC and on the chip (tried). Compiled with `-ftrivial-auto-var-init=pattern` on the PC at `-Os`, `core/test/posture_test.c` fails too (`did not stand`, line 111) and `core/test/gait_test.c` fails at line 751 (`tetrapod: the body does not stand up`): they have the same kind of gap. On the chip `posture_test` passed by luck.
- `core/test/gait_test.c`: `gait: FAIL (line 339): tetrapod changing command, run 1: joint 2 goes at 0.504 of the servo speed at t 5.56 s (planned 0.50)` (limit 0.5005). It fails the same with the locals of the libraries and of the test zeroed, so it is not that gap. On the PC (`-O2`, `-Os`, `-O0`, unsigned `char`, fused multiply-add) the same run reaches at most 0.4727 at t 5.92 s (0.4969 in the worst run of the whole test): the trajectories of the PC and of the chip differ, by more than a last bit. Not yet explained: the candidates are the single-precision `libm` of the chip (newlib; `sinf`, `cosf`, `acosf`, `atan2f`) against the PC's, and a discrete decision (a step of the gait) that flips. A next step is to print the angles of the first steps on both and compare.

Until these are fixed (in the tests, or in the core if the second is a real difference), `make -C firmware qemu-test` exits non-zero and the job `firmware` is red: the check is working and tells the truth. A negative check (tried): with the sign of `q2` in `core/src/kin.c` flipped, `qemu-test` exits 2 with `kin_test: FAIL (line 59): ik status 5 leg 0 q -0.610865 -1.0472 -2.61799` and `1 passed, 1 failed`; with the file restored it exits 0.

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

