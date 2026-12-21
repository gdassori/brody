# Shared C settings and rules. A library Makefile sets NAME and includes this file.
# It may also set EXTRA_INC (more -I flags) and EXTRA_SRCS (sources of the libraries it builds on, linked into its tests).
CC ?= cc
CFLAGS_STD := -std=c11 -Wall -Wextra -Werror -pedantic -Wshadow -Wdouble-promotion -Wfloat-conversion -O2 -g
SAN := -fsanitize=address,undefined -fno-sanitize-recover=all

MK_DIR := $(dir $(lastword $(MAKEFILE_LIST)))
BUILD := $(abspath $(MK_DIR)/../build)

ifdef NAME
OBJ_DIR := $(BUILD)/obj/$(NAME)
LIB := $(BUILD)/libbrody_$(NAME).a
SRCS := $(wildcard src/*.c)
OBJS := $(patsubst src/%.c,$(OBJ_DIR)/%.o,$(SRCS))
TESTS := $(patsubst test/%.c,$(BUILD)/test/$(NAME)_%,$(wildcard test/*.c))
TESTS_PAT := $(patsubst test/%.c,$(BUILD)/test-pattern/$(NAME)_%,$(wildcard test/*.c))

.PHONY: all test test-pattern check clean
all: $(LIB)

$(LIB): $(OBJS)
	@mkdir -p $(dir $@)
	ar rcs $@ $^

$(OBJ_DIR)/%.o: src/%.c $(wildcard include/brody/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_STD) -Iinclude $(EXTRA_INC) -c $< -o $@

# Tests are built with the sanitizers, from the sources, and run at once.
$(BUILD)/test/$(NAME)_%: test/%.c $(SRCS) $(EXTRA_SRCS) $(wildcard include/brody/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_STD) $(SAN) -Iinclude $(EXTRA_INC) $< $(SRCS) $(EXTRA_SRCS) -o $@ -lm

test: $(TESTS)
	@for t in $(TESTS); do $$t || exit 1; done

# The same tests again, with every local that no code sets filled with a pattern: a test that hands the core a
# structure it did not fill (what the stack held) fails here, on every machine, not by luck on the chip.
$(BUILD)/test-pattern/$(NAME)_%: test/%.c $(SRCS) $(EXTRA_SRCS) $(wildcard include/brody/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_STD) $(SAN) -ftrivial-auto-var-init=pattern -Iinclude $(EXTRA_INC) $< $(SRCS) $(EXTRA_SRCS) -o $@ -lm

test-pattern: $(TESTS_PAT)
	@for t in $(TESTS_PAT); do $$t || exit 1; done

check: test test-pattern

clean:
	rm -rf $(OBJ_DIR) $(LIB) $(BUILD)/test/$(NAME)_* $(BUILD)/test-pattern/$(NAME)_*
endif
