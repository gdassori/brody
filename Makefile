# One command that checks everything: make check.
# Each folder owns a `check` target in its own Makefile; to add checks later,
# add the folder to a list below (or add the check to the folder's Makefile).

PYTHON ?= python3
VENV := .venv
PY := $(abspath $(VENV))/bin/python
export PY

# Folders walked before the Python tests, in order, and after them.
CHECK_DIRS_BEFORE := core bus body emu tools
CHECK_DIRS_AFTER := docs

.PHONY: help check venv pytest params clean
help:
	@echo "make check   run every check (ends with: brody: all checks passed)"
	@echo "make params  regenerate core/include/brody/params.h and emu/model.json from params/robot.toml"
	@echo "make venv    create .venv with the pinned requirements"
	@echo "make clean   remove build/, .venv/ and caches"

venv: $(VENV)/.stamp

$(VENV)/.stamp: requirements.txt .python-version
	@$(PYTHON) -c 'import sys; sys.exit(0 if sys.version_info[:2] == (3, 12) else "need Python 3.12 (see .python-version), found " + sys.version.split()[0])'
	$(PYTHON) -m venv $(VENV)
	$(PY) -m pip install -q -r requirements.txt
	@touch $@

pytest: venv
	$(PY) -m pytest -q

params: venv
	$(PY) tools/gen_params.py

check: venv
	@set -e; \
	for d in $(CHECK_DIRS_BEFORE); do echo "== $$d"; $(MAKE) --no-print-directory -C $$d check; done; \
	echo "== pytest"; $(MAKE) --no-print-directory pytest; \
	for d in $(CHECK_DIRS_AFTER); do echo "== $$d"; $(MAKE) --no-print-directory -C $$d check; done; \
	echo "brody: all checks passed"

clean:
	rm -rf build $(VENV) .pytest_cache
	find . -name __pycache__ -type d -not -path './.git/*' -prune -exec rm -rf {} +
