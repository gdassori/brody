include ../mk/c.mk
include ../mk/py.mk

SHARED := $(BUILD)/libbrody.so
LIB_SRCS := $(wildcard ../core/src/*.c ../bus/src/*.c ../body/src/*.c)
LIB_HDRS := $(wildcard ../core/include/brody/*.h ../bus/include/brody/*.h ../body/include/brody/*.h)

.PHONY: all shared check clean
all: shared
shared: $(SHARED)

# The three libraries in one shared object: the seam of the emulator.
$(SHARED): $(LIB_SRCS) $(LIB_HDRS)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS_STD) -fPIC -shared -I../core/include -I../bus/include -I../body/include $(LIB_SRCS) -o $@ -lm

# The tests of this folder run in the top-level pytest step.
check: shared

clean:
	rm -f $(SHARED)
