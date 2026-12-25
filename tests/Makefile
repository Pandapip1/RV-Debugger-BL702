# Host tests of the usb2uartjtag MPSSE engine: `make -C tests`.
SDK := ../firmware/bl_mcu_sdk
APP := ../firmware/app/usb2uartjtag

CC ?= cc
CFLAGS := -std=gnu11 -O2 -g -Wall -Wextra -Werror -Isim -I$(APP) -I$(SDK)/common/ring_buffer

SRCS := test_mpsse.c sim/sim.c \
	$(APP)/jtag_process.c $(APP)/mpsse.c $(APP)/ftdi_ep.c \
	$(SDK)/common/ring_buffer/ring_buffer.c \
	$(SDK)/drivers/bl702_driver/hal_drv/src/hal_usb_ep.c

all: test_mpsse
	./test_mpsse

test_mpsse: $(SRCS) sim/*.h $(APP)/*.h
	$(CC) $(CFLAGS) -o $@ $(SRCS)

clean:
	rm -f test_mpsse

.PHONY: all clean
