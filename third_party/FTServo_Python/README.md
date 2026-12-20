# FTServo_Python (the maker's Python library), copied without changes

- **Source:** https://github.com/ftservo/FTServo_Python
- **Commit:** 9e6e342f6011dc727ba7144fc835bca5357b3ca9
- **Copied on:** 2026-12-20
- **What is copied:** the folder `scservo_sdk/` and `LICENSE`, byte for byte. Not copied: the examples and the other folders of the repository.
- **License:** MIT (the `LICENSE` file here, the maker's own).
- **Why a copy:** the repository has no `setup.py` and no `pyproject.toml`, so `pip` cannot install it at a commit. `SHA256SUMS` lists the hash of every copied file; `emu/tests/test_ftservo_unchanged.py` fails if a file is edited, added or removed.
- **What uses it:** the tests of the fake servos (`emu/tests/test_servo.py`, through `emu/ftport.py`), which check that the packets of the fakes are the ones this library sends and expects; later, the bench tools. It needs `pyserial` (pinned in `requirements.txt`).
