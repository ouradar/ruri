KERNEL := $(shell uname)
MACHINE := $(shell uname -m)
KERNEL_VER := $(shell uname -v)
CPUS := $(shell (nproc --all || sysctl -n hw.ncpu) 2>/dev/null || echo 1)
BRANCH := $(shell git rev-parse --abbrev-ref HEAD)
VERSION := 0.1

CC = gcc
CFLAGS = -O2
CFLAGS += -std=gnu2x

CPP = g++
CPPFLAGS = -O2
CPPFLAGS += -std=c++17 -Iinclude
CPPFLAGS += -Wall -Wextra

LDFLAGS = -L/lib/aarch64-linux-gnu -Wl,-whole-archive -luhd -Wl,-no-whole-archive -lboost_program_options -lpthread

# UHD to build against. Default: UHD 4.9 in /opt/uhd-4.9, matching the N310 (the 4.10/4.11
# N3xx FPGA cannot drive front-panel GPIO from the radio). Use the system UHD with
# "make UHD_PREFIX=". Add -B when switching, since make does not track the UHD in use.
# The prefix's headers and library take precedence over the system UHD, and the rpath
# makes the programs load that library at run time without setting LD_LIBRARY_PATH.
UHD_PREFIX ?= /opt/uhd-4.9
ifneq ($(UHD_PREFIX),)
CFLAGS := -I$(UHD_PREFIX)/include $(CFLAGS)
CPPFLAGS := -I$(UHD_PREFIX)/include $(CPPFLAGS)
LDFLAGS := -L$(UHD_PREFIX)/lib -Wl,-rpath,$(UHD_PREFIX)/lib $(LDFLAGS)
endif

C_PROGS = rx_samples_c tx_samples_c playground_c
CPP_PROGS = benchmark_rate trxd gpio_pulse gpio

# SRC_DIR = src
# BIN_DIR = bin
# CPP_SRCS = $(wildcard $(SRC_DIR)/*.cpp)
# CPP_OBJS = $(CPP_SRCS:.cpp=.o)

all: showinfo $(C_PROGS) $(CPP_PROGS)

# # Link object files to create the binary
# $(CPP_TARGET): $(CPP_OBJS)
# 	@mkdir -p $(BIN_DIR)
# 	$(CXX) $(CPP_OBJS) -o $(CPP_TARGET)

# # Compile source files to object files
# %.o: %.cpp
# 	$(CXX) $(CXXFLAGS) -c $< -o $@

clean:
	@echo "\033[38;5;203mCleaning...\033[0m"
	@echo "\033[38;5;203mRemoving $(C_PROGS) $(CPP_PROGS)\033[0m"
	@rm -f $(C_PROGS) $(CPP_PROGS)

showinfo:
	@echo $(EFLAG) "\033[0m\
	KERNEL_VER = \033[38;5;43m$(KERNEL_VER)\033[0m\n\
	KERNEL = \033[38;5;15m$(KERNEL)\033[0m\n\
	VERSION = \033[38;5;46m$(VERSION)\033[0m\n\
	MACHINE = \033[38;5;226m$(MACHINE)\033[0m\n\
	BRANCH = \033[38;5;208m$(BRANCH)\033[0m\n\
	CPUS = \033[38;5;203m$(CPUS)\033[0m\n\
	CFLAGS = \033[38;5;141m$(CFLAGS)\033[0m\n\
	CPPFLAGS = \033[38;5;141m$(CPPFLAGS)\033[0m\n\
	UHD_PREFIX = \033[38;5;141m$(or $(UHD_PREFIX),system)\033[0m\n\
	C_PROGS = \033[38;5;45m$(C_PROGS)\033[0m\n\
	CPP_PROGS = \033[38;5;45m$(CPP_PROGS)\033[0m\n\
	"

$(C_PROGS): %: src/%.c
	@echo "\033[38;5;45m$@\033[0m"
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

$(CPP_PROGS): %: src/%.cpp
	@echo "\033[38;5;45m$@\033[0m"
	$(CPP) $(CPPFLAGS) -o $@ $< $(LDFLAGS)
