include ../mk/py.mk

LIBS := core bus body

.PHONY: check
check:
	@for l in $(LIBS); do $(MAKE) -C ../$$l all || exit 1; done
	$(PY) check-symbols.py
	$(PY) gen_params.py --check
