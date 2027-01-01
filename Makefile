# libusbhost: what drivers for USB controllers need. (It's not a shared library: only two programs use it)
C_CODE = main.c controller.c device.c hub.c transfer.c memory.c
CLEAN = libusbhost.a

all: libusbhost.a

LIB_NAME = libusbhost

INSTALL_LIBS = libusbhost.a

# (usb/host.h is in lib)
CFLAGS += $(LIBC_CFLAGS)

include $(BUILD_HELPERS)/Makefile.common
