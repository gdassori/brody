NAME := body
# The body builds on the core and the driver: their headers, and their sources linked into the tests.
EXTRA_INC := -I../core/include -I../bus/include
EXTRA_SRCS := $(wildcard ../core/src/*.c ../bus/src/*.c)
include ../mk/c.mk
