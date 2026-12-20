# emu

The emulator: fake servos, buses and floor, scenarios, runs. `brodylib.py` loads the real C code (built as `build/libbrody.so`) into Python; `make -C emu shared` builds it. The site is in `site/`, the tests in `tests/`.

Filled by tasks 2.10 (fake servos), 2.12 (the emulated body), 2.16 (live) of [the plan](../docs/campaign/tasks.md).

## The format of a run

A run is a folder with `run.json`, `trace.json` and `console.log`; the contract is [`docs/campaign/run-json.md`](../docs/campaign/run-json.md) (task 2.9).

```
python emu/check-run-json.py RUN_DIR              # exit 0 if valid, else one line for each problem, naming the field
python emu/check-run-json.py --same RUN_A RUN_B   # exit 0 if the runs are the same outside the volatile fields
python emu/site/make-fixture.py OUT_DIR --variant walk   # a synthetic run, for the tests of the site
```

Standard library only. The tests are `emu/tests/test_contract.py`, part of `make check`.
