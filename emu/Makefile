include ../mk/c.mk
include ../mk/py.mk

SHARED := $(BUILD)/libbrody.so
LIB_SRCS := $(wildcard ../core/src/*.c ../bus/src/*.c ../body/src/*.c)
LIB_HDRS := $(wildcard ../core/include/brody/*.h ../bus/include/brody/*.h ../body/include/brody/*.h)

.PHONY: all shared check clean site site-check
all: shared
shared: $(SHARED)

# The three libraries in one shared object: the seam of the emulator.
$(SHARED): $(LIB_SRCS) $(LIB_HDRS)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS_STD) -fPIC -shared -I../core/include -I../bus/include -I../body/include $(LIB_SRCS) -o $@ -lm

# The report site, built from the three variants of the synthetic run: build/site/.
SITE := $(BUILD)/site
FIX := $(BUILD)/fixtures
CHROME_BIN := $(firstword $(shell command -v google-chrome google-chrome-stable chromium chromium-browser 2>/dev/null))

site:
	rm -rf $(SITE) $(FIX)
	$(PY) site/make-fixture.py $(FIX)/walk --variant walk --started 2026-12-20T08:00:00Z
	$(PY) site/make-fixture.py $(FIX)/failed --variant walk-failed --seed 2 --started 2026-12-20T08:10:00Z
	$(PY) site/make-fixture.py $(FIX)/empty --variant empty --started 2026-12-20T08:20:00Z
	for r in walk failed empty; do $(PY) site/add-run.py --site $(SITE) --run $(FIX)/$$r || exit 1; done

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
