CC ?= cc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Wpedantic
CPPFLAGS += -D_POSIX_C_SOURCE=200809L
LDLIBS += -pthread -lrt -lm

DXL_INC ?= /usr/local/include/dynamixel_sdk_c
DXL_LIBDIR ?= /usr/local/lib
DXL_LIB ?= -L$(DXL_LIBDIR) -ldxl_c

.PHONY: all hardware clean

all: build/libpipeipc.so

hardware: build/libpipehw.so build/libpipeipc.so

build:
	mkdir -p build

build/libpipeipc.so: c/ipc.c c/ipc.h c/platform.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -fPIC -shared c/ipc.c -o $@ $(LDLIBS)

build/libpipehw.so: c/hw_api.c c/hw_api.h c/i2c_sensors.c c/i2c_sensors.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -D_XOPEN_SOURCE=700 -fPIC -shared -I$(DXL_INC) \
		c/hw_api.c c/i2c_sensors.c -o $@ $(DXL_LIB) $(LDLIBS)

clean:
	rm -rf build
