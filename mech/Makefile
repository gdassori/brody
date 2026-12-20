# The printed parts of one leg (task 3.1) and of the body (task 3.2a). Own environment: CadQuery is heavy, so it is not in the top-level one.
#   make        write out/*.stl and *.step (not committed), report.json, ../docs/img/leg-cad.svg and ../docs/img/body-cad.svg
#   make check  the checks of tasks 3.1 and 3.2a (it makes out/ first); fails if report.json or a drawing is stale
PYTHON ?= python3
VENV := .venv-mech
PY := $(abspath $(VENV))/bin/python

.PHONY: all venv check clean
all: venv
	$(PY) leg.py
	$(PY) body.py

venv: $(VENV)/.stamp

$(VENV)/.stamp: requirements.txt ../.python-version
	@$(PYTHON) -c 'import sys; sys.exit(0 if sys.version_info[:2] == (3, 12) else "need Python 3.12 (see .python-version), found " + sys.version.split()[0])'
	$(PYTHON) -m venv $(VENV)
	$(PY) -m pip install -q -r requirements.txt
	@touch $@

check: venv
	$(PY) leg.py --out-only
	$(PY) body.py --out-only
	$(PY) check.py

clean:
	rm -rf out $(VENV)
	find . -name __pycache__ -type d -prune -exec rm -rf {} +
