# The firmware of the body controller (task 5.1): build, test build, the tests in QEMU. See README.md.
#   make -C firmware build       the firmware image (build/brody_firmware.bin), prints its size
#   make -C firmware test-build  the test application (test_app/build)
#   make -C firmware qemu-test   boots the test application in Espressif's QEMU; exits 0 only if every test passed, but for the ones listed in test_app/known.txt
#   make -C firmware clean
# With `idf.py` on the PATH (an installed ESP-IDF, IDF_PATH set) it is used as it is; otherwise the commands run in the
# official Docker image below, as the user of this PC, in this repository mounted at /work.

# The one place where the ESP-IDF release is written: the version, and the image that holds it (pinned by digest).
IDF_VERSION := v6.1.1
IDF_IMAGE := espressif/idf@sha256:2b4f966c37eaedc19542b0637a5f850b2eff9478d8e858192aa0073d92c2dc91
# Seconds that the tests may run in QEMU.
QEMU_TIMEOUT ?= 1800

HERE := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
ROOT := $(abspath $(HERE)/..)
PYTHON ?= python3

ifneq ($(shell command -v idf.py 2>/dev/null),)
# An installed SDK: run in the folder of the project.
RUN = cd $(HERE)$(1) &&
IN = $(HERE)
else
# A HOME that the user of this PC can write (the SDK wants one): no file of the worktree is root's.
DOCKER_HOME := $(ROOT)/build/idf-home
RUN = mkdir -p $(DOCKER_HOME) && docker run --rm --user $$(id -u):$$(id -g) -e HOME=/work/build/idf-home \
	-v $(ROOT):/work -w /work/firmware$(if $(1),/$(1)) $(IDF_IMAGE)
endif

# The QEMU configuration of the firmware (the network in QEMU): its own build folder and its own sdkconfig.
QEMU_BUILD := build-qemu
QEMU_IDF := -B $(QEMU_BUILD) -DSDKCONFIG=$(QEMU_BUILD)/sdkconfig -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.qemu" -DIDF_TARGET=esp32s3

.PHONY: build test-build qemu-test qemu-build qemu-net-test clean print-image
print-image:
	@echo $(IDF_IMAGE)

# The board configuration: sdkconfig.defaults, and sdkconfig.local (not committed) for the name and password of the Wi-Fi
# network and the token, if the file exists. (An sdkconfig that exists already is not changed by either: `make clean` first.)
BOARD_IDF := -DIDF_TARGET=esp32s3 -DSDKCONFIG_DEFAULTS="sdkconfig.defaults$(if $(wildcard $(HERE)sdkconfig.local),;sdkconfig.local)"

build:
	$(call RUN,) idf.py $(BOARD_IDF) build
	$(call RUN,) idf.py $(BOARD_IDF) size
	@ls -l build/brody_firmware.bin | awk '{print "image: build/brody_firmware.bin, " $$5 " bytes"}'

test-build:
	$(call RUN,test_app) idf.py -DIDF_TARGET=esp32s3 build
	@ls -l test_app/build/brody_tests.bin | awk '{print "test image: test_app/build/brody_tests.bin, " $$5 " bytes"}'

qemu-build:
	$(call RUN,) idf.py $(QEMU_IDF) build
	$(call RUN,) idf.py $(QEMU_IDF) size
	$(call RUN,) python3 -m esptool --chip esp32s3 merge-bin --pad-to-size 4MB -o $(QEMU_BUILD)/flash_image.bin --flash-mode dio --flash-freq 80m --flash-size 4MB \
		0x0 $(QEMU_BUILD)/bootloader/bootloader.bin 0x8000 $(QEMU_BUILD)/partition_table/partition-table.bin 0x10000 $(QEMU_BUILD)/brody_firmware.bin
	@ls -l $(QEMU_BUILD)/brody_firmware.bin | awk '{print "image: $(QEMU_BUILD)/brody_firmware.bin, " $$5 " bytes"}'

# The test of the server: the firmware of the QEMU configuration in QEMU, judged with the client of client/ (it runs on this PC,
# with the packages of requirements.txt: `make venv` at the root makes them). QEMU runs in the Docker image, with its port
# forwarded to 127.0.0.1.
NET_PY := $(if $(wildcard $(ROOT)/.venv/bin/python),$(ROOT)/.venv/bin/python,$(PYTHON))
qemu-net-test: qemu-build
	$(NET_PY) tools/qemu-net-test.py $(QEMU_BUILD) $(if $(DOCKER_HOME),--docker-image $(IDF_IMAGE)) --log $(QEMU_BUILD)/console.log

qemu-test: test-build
	$(call RUN,) python3 tools/qemu-test.py test_app/build --timeout $(QEMU_TIMEOUT) --log test_app/build/console.log --summary test_app/build/summary.md

clean:
	rm -rf build build-qemu test_app/build sdkconfig sdkconfig.old test_app/sdkconfig test_app/sdkconfig.old
