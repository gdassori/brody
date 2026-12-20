# The Python of the pinned environment (make venv, at the top level).
PY ?= $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/../.venv/bin/python)
