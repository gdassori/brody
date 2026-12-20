# emu/site

The report site and the replay in three views.

Filled by task 2.13 of [the plan](../../docs/campaign/tasks.md).

## make-fixture.py

Writes a synthetic run folder in the format of [the run contract](../../docs/campaign/run-json.md), for the tests of the site (Python standard library only):

```
python emu/site/make-fixture.py OUT_DIR --variant walk|walk-failed|empty [--seconds N] [--seed S] [--started ISO_TIME]
```

`walk` stands up, walks about 2 m on an alternating gait and sits down, with all checks passing; `walk-failed` has a foot that slips and the failed check and event that go with it; `empty` is a run with three frames and one skipped check. The same arguments give the same bytes, except the start time and the id (`--started` fixes them). The geometry is the fixture's own and reads the lengths and mounts of `params/robot.toml`: it is not the emulator. Its tests are in `emu/tests/test_contract.py`.
