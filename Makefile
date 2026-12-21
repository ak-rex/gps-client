VERSION := 0.2

CC      ?= aarch64-linux-gnu-gcc
ifeq ($(origin CC),default)
CC      := aarch64-linux-gnu-gcc
endif
CFLAGS  ?= -O2
CFLAGS  += -Wall -I. -Ilvgl -Isrc -DLV_CONF_INCLUDE_SIMPLE -pthread
CPPFLAGS ?=
LDFLAGS ?=
LDLIBS  += -lSDL2 -lcurl -lpthread -lm

MACHINE := $(shell $(CC) -dumpmachine)
BUILD   := build/$(MACHINE)
TARGET  := $(BUILD)/gps-client

LVGL_SRCS := $(shell find lvgl/src -name '*.c')
APP_SRCS  := $(wildcard src/*.c)
OBJS      := $(patsubst %.c,$(BUILD)/%.o,$(LVGL_SRCS) $(APP_SRCS))

all: $(TARGET)

$(TARGET): $(OBJS)
	@echo "  LD  $@"
	@$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/lvgl/%.o: lvgl/%.c lv_conf.h
	@mkdir -p $(dir $@)
	@$(CC) $(CPPFLAGS) $(filter-out -Wall,$(CFLAGS)) -w -c $< -o $@

$(BUILD)/src/main.o: src/main.c lv_conf.h $(wildcard src/*.h) Makefile
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(CFLAGS) -DVERSION='"$(VERSION)"' -c $< -o $@

$(BUILD)/%.o: %.c lv_conf.h $(wildcard src/*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

test:
	@mkdir -p build
	gcc -O2 -Wall -Isrc src/gnss.c tests/gnss_test.c -lm -o build/gnss_test
	build/gnss_test

clean:
	rm -rf build

.PHONY: all clean test
