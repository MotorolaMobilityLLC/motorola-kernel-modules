TEST_APP = vl53lb_test

DRIVER_DIR ?= "../vl53lb"
INC_CFLAGS := -I$(DRIVER_DIR) -I./cjson
CC 		:= gcc
CFLAGS  := $(INC_CFLAGS) -Wall -Werror -Wno-format -O0 -g0
LFLAGS  := -lm
SOURCES := $(wildcard *.c) cjson/cJSON.c
BUILD_DIR := build
OBJS := $(addprefix $(BUILD_DIR)/, $(SOURCES:.c=.o))
TARGET := $(BUILD_DIR)/$(TEST_APP)

.PHONY: all clean

all: $(TEST_APP)

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

$(TEST_APP): $(OBJS)
	$(CC) -o $@ $^ $(LFLAGS)

clean:
	rm -f $(OBJS) $(TEST_APP)
