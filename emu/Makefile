include ../mk/c.mk
include ../mk/py.mk

SHARED := $(BUILD)/libbrody.so
LIB_SRCS := $(wildcard ../core/src/*.c ../bus/src/*.c ../body/src/*.c)
LIB_HDRS := $(wildcard ../core/include/brody/*.h ../bus/include/brody/*.h ../body/include/brody/*.h)

.PHONY: all shared check clean runs ci-runs site site-from-runs site-check
all: shared
shared: $(SHARED)

# The three libraries in one shared object: the seam of the emulator.
$(SHARED): $(LIB_SRCS) $(LIB_HDRS)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS_STD) -fPIC -shared -I../core/include -I../bus/include -I../body/include $(LIB_SRCS) -o $@ -lm

# The scenarios, run with the first floor under the body: one folder each in build/runs/. A check that fails fails make.
RUNS := $(BUILD)/runs
SCENARIOS := stand_sit servo_silent leg_stuck walk_2m turn_360 slope_10 tipped hose_leak sill_15 step_20 ramp_10

runs: shared
	rm -rf $(RUNS)
	for s in $(SCENARIOS); do $(PY) run.py --scenario $$s --check --out $(RUNS)/$$s || exit 1; done

# CI: the same scenarios and folders, every one run even if an earlier one failed (make then fails at the end). The
# environment names the CI run: CI_ID (required; the run id is CI_ID-<scenario>), CI_URL, CI_COMMIT, CI_BRANCH.
ci-runs: shared
	rm -rf $(RUNS)
	rc=0; for s in $(SCENARIOS); do $(PY) run.py --scenario $$s --check --out $(RUNS)/$$s --id "$${CI_ID:?}-$$s" $${CI_URL:+--url "$$CI_URL"} $${CI_COMMIT:+--commit "$$CI_COMMIT"} $${CI_BRANCH:+--branch "$$CI_BRANCH"} || rc=1; done; exit $$rc

# The report site, built from the five variants of the synthetic run and from the runs of the scenarios: build/site/.
SITE := $(BUILD)/site
FIX := $(BUILD)/fixtures
CHROME_BIN := $(firstword $(shell command -v google-chrome google-chrome-stable chromium chromium-browser 2>/dev/null))

site: runs
	rm -rf $(SITE) $(FIX)
	$(PY) site/make-fixture.py $(FIX)/walk --variant walk --started 2026-12-20T08:00:00Z
	$(PY) site/make-fixture.py $(FIX)/failed --variant walk-failed --seed 2 --started 2026-12-20T08:10:00Z
	$(PY) site/make-fixture.py $(FIX)/empty --variant empty --started 2026-12-20T08:20:00Z
	$(PY) site/make-fixture.py $(FIX)/senses --variant walk-senses --started 2026-12-20T08:30:00Z
	$(PY) site/make-fixture.py $(FIX)/ground --variant walk-ground --started 2026-12-20T08:40:00Z
	for r in $(FIX)/walk $(FIX)/failed $(FIX)/empty $(FIX)/senses $(FIX)/ground $(foreach s,$(SCENARIOS),$(RUNS)/$(s)); do $(PY) site/add-run.py --site $(SITE) --run $$r || exit 1; done

# A site from the run folders in RUNS_IN alone, with no fixture run: SITE_OUT (CI and make replay use it).
site-from-runs:
	rm -rf $(or $(SITE_OUT),$(error SITE_OUT is not set))
	for r in $(or $(RUNS_IN),$(error RUNS_IN is not set))/*/; do $(PY) site/add-run.py --site $(SITE_OUT) --run $$r || exit 1; done
	$(PY) site/check-site.py $(SITE_OUT)

# The site, checked: links, no outside address, two builds with the same bytes, and the replay in a browser.
site-check: site
	$(PY) site/check-site.py $(SITE)
	rm -rf $(SITE)-again
	cp -r $(SITE) $(SITE)-again && $(PY) site/build.py $(SITE)-again > /dev/null
	$(PY) site/check-site.py $(SITE) --same $(SITE)-again
	@if [ -n "$(CHROME_BIN)" ]; then $(PY) site/test-replay.py $(SITE) --chrome $(CHROME_BIN); \
	else echo "replay test: SKIPPED (no Chrome found)"; fi

# The tests of this folder run in the top-level pytest step.
check: shared site-check

clean:
	rm -f $(SHARED)
