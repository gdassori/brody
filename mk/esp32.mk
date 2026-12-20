# The three libraries (core, bus, body) cross-compiled for the ESP32-S3 (task 2.23): `make esp32` at the top.
# Only the libraries, in build/esp32/: no tests (they run on the PC), no firmware, no SDK of the maker.
# New sources are picked up by the wildcards. tools/esp32-report.py then writes build/esp32/report.txt and fails
# on a double-precision helper, a large stack frame or a symbol outside the allow list.
#
# The compiler is the first of: $(ESP32_CC) given on the command line, xtensa-esp32s3-elf-gcc on the PATH, the one
# that tools/get-esp32-toolchain.py unpacks in build/toolchain (make esp32-toolchain).

ifndef ESP32_CC
ESP32_CC := $(shell command -v xtensa-esp32s3-elf-gcc 2>/dev/null || { d=$$($(PYTHON) tools/get-esp32-toolchain.py --where 2>/dev/null) && echo "$$d/xtensa-esp32s3-elf-gcc"; })
endif
ESP32_PREFIX := $(patsubst %gcc,%,$(ESP32_CC))
ESP32_DIR := $(CURDIR)/build/esp32
ESP32_LIBS := core bus body

# The warnings of the PC build (mk/c.mk), and the options the maker's SDK passes for this chip:
#  -mlongcalls                 calls reach the whole address space (the code may be farther than a call can reach)
#  -ffunction-sections -fdata-sections   one section per item, so the linker drops what is not used
#  -fno-jump-tables -fno-tree-switch-conversion   no tables in flash that the instruction bus must read as data
#  -fstrict-volatile-bitfields   a volatile bit-field is read with the width of its type, as peripherals need
#  -Os                         the SDK's default for a release
# -fstack-usage writes a .su file next to each object.
ESP32_CFLAGS := -std=c11 -Wall -Wextra -Werror -pedantic -Wshadow -Wdouble-promotion -Wfloat-conversion \
	-Os -g -mlongcalls -ffunction-sections -fdata-sections -fno-jump-tables -fno-tree-switch-conversion \
	-fstrict-volatile-bitfields -fstack-usage

ESP32_INC_core := -Icore/include
ESP32_INC_bus := -Ibus/include
ESP32_INC_body := -Ibody/include -Icore/include -Ibus/include
ESP32_HDRS := $(wildcard core/include/brody/*.h bus/include/brody/*.h body/include/brody/*.h)

.PHONY: esp32 esp32-check esp32-toolchain
esp32-toolchain:
	@$(PYTHON) tools/get-esp32-toolchain.py

ifeq ($(strip $(ESP32_CC)),)
esp32:
	@echo "make esp32: no cross compiler for the ESP32-S3 (xtensa-esp32s3-elf-gcc)." >&2
	@echo "  get the pinned one with: make esp32-toolchain   (downloads it into build/toolchain, checks its SHA-256)" >&2
	@exit 1
esp32-check:
	@echo "brody: ESP32 build skipped (no xtensa-esp32s3-elf-gcc; make esp32-toolchain fetches it)"
else
# An archive is written anew (ar would keep the members of a source that was removed).
define esp32_lib
ESP32_OBJS_$(1) := $$(patsubst $(1)/src/%.c,$$(ESP32_DIR)/obj/$(1)/%.o,$$(wildcard $(1)/src/*.c))
$$(ESP32_DIR)/libbrody_$(1).a: $$(ESP32_OBJS_$(1))
	@mkdir -p $$(dir $$@)
	rm -f $$@
	$$(ESP32_PREFIX)ar rcs $$@ $$^
$$(ESP32_DIR)/obj/$(1)/%.o: $(1)/src/%.c $$(ESP32_HDRS)
	@mkdir -p $$(dir $$@)
	$$(ESP32_CC) $$(ESP32_CFLAGS) $$(ESP32_INC_$(1)) -c $$< -o $$@
endef
$(foreach l,$(ESP32_LIBS),$(eval $(call esp32_lib,$(l))))

esp32: $(foreach l,$(ESP32_LIBS),$(ESP32_DIR)/libbrody_$(l).a)
	$(PYTHON) tools/esp32-report.py $(ESP32_DIR) $(ESP32_PREFIX)

esp32-check: esp32
endif
