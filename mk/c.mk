# Shared C settings and rules. A library Makefile sets NAME and includes this file.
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

.PHONY: all test check clean
all: $(LIB)

$(LIB): $(OBJS)
	@mkdir -p $(dir $@)
	ar rcs $@ $^

$(OBJ_DIR)/%.o: src/%.c $(wildcard include/brody/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_STD) -Iinclude -c $< -o $@

# Tests are built with the sanitizers, from the sources, and run at once.
$(BUILD)/test/$(NAME)_%: test/%.c $(SRCS) $(wildcard include/brody/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_STD) $(SAN) -Iinclude $< $(SRCS) -o $@ -lm

test: $(TESTS)
	@for t in $(TESTS); do $$t || exit 1; done

check: test

clean:
	rm -rf $(OBJ_DIR) $(LIB) $(BUILD)/test/$(NAME)_*
endif
