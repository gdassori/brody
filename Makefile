# One command that checks everything: make check.
# Each folder owns a `check` target in its own Makefile; to add checks later,
# add the folder to a list below (or add the check to the folder's Makefile).

PYTHON ?= python3
VENV := .venv
PY := $(abspath $(VENV))/bin/python
export PY

# Folders walked before the Python tests, in order, and after them.
# mech (the CAD of the printed parts, task 3.1) has its own heavy environment; CI runs it in its own job and
# runs this target with CHECK_MECH=0.
CHECK_MECH ?= 1
CHECK_DIRS_BEFORE := core bus body emu tools $(if $(filter 1,$(CHECK_MECH)),mech)
CHECK_DIRS_AFTER := docs

.PHONY: help check venv pytest params mech firmware clean replay replay-local replay-open
help:
	@echo "make check   run every check (ends with: brody: all checks passed)"
	@echo "make params  regenerate core/include/brody/params.h and emu/model.json from params/robot.toml"
	@echo "make mech    write the STL and STEP files of one leg (mech/out), mech/report.json and docs/img/leg-cad.svg; own environment .venv-mech"
	@echo "make esp32  compile core, bus and body for the ESP32-S3 (build/esp32) and report sizes, double arithmetic and stack frames; needs the cross compiler (make esp32-toolchain)"
	@echo "make firmware  build the firmware image for the ESP32-S3 (firmware/build); with idf.py, else Docker; the tests in QEMU: make -C firmware qemu-test. Not part of make check"
	@echo "make venv    create .venv with the pinned requirements"
	@echo "make replay RUN=<n>  download the runs of CI run <n> (the number in https://github.com/gdassori/brody/actions/runs/<n>) and open them in a local site; needs gh, logged in"
	@echo "make replay-local     the same with the last local runs (build/runs; it runs the scenarios if they are missing), no network"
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

mech:
	$(MAKE) --no-print-directory -C mech

firmware:
	$(MAKE) --no-print-directory -C firmware build

check: venv
	@set -e; \
	for d in $(CHECK_DIRS_BEFORE); do echo "== $$d"; $(MAKE) --no-print-directory -C $$d check; done; \
	echo "== esp32"; $(MAKE) --no-print-directory esp32-check; \
	echo "== pytest"; $(MAKE) --no-print-directory pytest; \
	for d in $(CHECK_DIRS_AFTER); do echo "== $$d"; $(MAKE) --no-print-directory -C $$d check; done; \
	echo "brody: all checks passed"

# The runs of CI, replayed on this PC: build/replay/<n>/runs (downloaded) and build/replay/<n>/site (built, checked).
REPO ?= gdassori/brody
REPLAY := $(CURDIR)/build/replay

replay: venv
	@case "$(RUN)" in ""|*[!0-9]*) echo "usage: make replay RUN=<n>; <n> is the number in https://github.com/$(REPO)/actions/runs/<n>" >&2; exit 2;; esac
	rm -rf $(REPLAY)/$(RUN)
	mkdir -p $(REPLAY)/$(RUN)
	gh run download $(RUN) --repo $(REPO) --name brody-runs --dir $(REPLAY)/$(RUN)/runs
	$(MAKE) --no-print-directory -C emu site-from-runs RUNS_IN=$(REPLAY)/$(RUN)/runs SITE_OUT=$(REPLAY)/$(RUN)/site
	@$(MAKE) --no-print-directory replay-open SITE=$(REPLAY)/$(RUN)/site

replay-local: venv
	@if ! ls build/runs/*/run.json >/dev/null 2>&1; then echo "no local runs yet: running the scenarios"; $(MAKE) --no-print-directory -C emu runs; fi
	$(MAKE) --no-print-directory -C emu site-from-runs RUNS_IN=$(CURDIR)/build/runs SITE_OUT=$(REPLAY)/local/site
	@$(MAKE) --no-print-directory replay-open SITE=$(REPLAY)/local/site

# Prints the page to look at; opens it only where there is a program to open it and a display to show it on.
replay-open:
	@echo "site: $(SITE)/index.html"
	@if command -v xdg-open >/dev/null 2>&1 && { [ -n "$$DISPLAY" ] || [ -n "$$WAYLAND_DISPLAY" ]; }; then xdg-open "$(SITE)/index.html" >/dev/null 2>&1 & fi; true

clean:
	rm -rf build $(VENV) .pytest_cache
	$(MAKE) --no-print-directory -C mech clean
	find . -name __pycache__ -type d -not -path './.git/*' -prune -exec rm -rf {} +

include mk/esp32.mk
