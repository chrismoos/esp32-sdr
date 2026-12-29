BUILD ?= /var/tmp/esp32-sdr-host
CFLAGS := -std=gnu11 -O2 -Wall -Wextra -Werror -fPIC -Idsp/include
SRCS := $(wildcard dsp/src/*.c) sim/src/pair.c

.PHONY: lib test driver-test
lib: $(BUILD)/libiqb.so
$(BUILD)/libiqb.so: Makefile $(SRCS) $(wildcard dsp/include/*.h)
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -shared -o $@ $(SRCS) -lm
test: lib driver-test
	IQB_BUILD=$(BUILD) python3 -m pytest -q -p no:cacheprovider tests $(TEST_ARGS)
driver-test:
	RADIO_BUILD_DIR=$(BUILD)/driver driver/tests/host/run.sh
