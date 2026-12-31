# Sanity test of usb_host_top_axi with Verilator.
#   make                build and run
#   make SEED=3 TRACE=1
#   make TEST=disk_irq
#   make lint
SEED  ?= 1
TRACE ?=
TEST  ?=
OUT   ?= build

RTLDIR := ../rtl
SWDIR  := ../sw
RTL    := $(addprefix $(RTLDIR)/,$(shell cat $(RTLDIR)/filelist.f))
TB     := $(OUT)/tb
OBJ    := $(OUT)/usb_host.o $(OUT)/usb_msc.o
# Debounce, reset and resume are shortened
PARAMS := -GT_DEBOUNCE=4 -GT_RESET=48 -GT_RESUME=16

.PHONY: all run lint clean
all: run

$(OUT)/%.o: $(SWDIR)/baremetal/%.c $(wildcard $(SWDIR)/include/*.h)
	@mkdir -p $(OUT)
	$(CC) -O2 -Wall -Wextra -I$(SWDIR)/include -c $< -o $@

$(TB): $(RTL) tests.cpp $(wildcard *.h) $(OBJ)
	verilator --cc --exe --build --build-jobs 4 --assert --trace -O3 -Wno-fatal -Wno-UNUSED \
	    --x-assign unique --x-initial unique $(PARAMS) \
	    -CFLAGS "-O2 -std=c++17 -I$(CURDIR) -I$(abspath $(SWDIR)/include)" -LDFLAGS "$(abspath $(OBJ))" \
	    $(RTL) $(CURDIR)/tests.cpp --top-module usb_host_top_axi --Mdir $(OUT)/obj -o ../tb \
	    > $(OUT)/build.log 2>&1 || (cat $(OUT)/build.log; false)

run: $(TB)
	$(TB) seed=$(SEED) $(if $(TRACE),+trace) $(TEST)

LINT := verilator --lint-only --assert -Wall -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME $(RTL) --top-module usb_host_top_axi
lint:
	$(LINT)
	$(LINT) -GCHANNELS=1 -GPERF=0

clean:
	rm -rf $(OUT) trace.vcd
