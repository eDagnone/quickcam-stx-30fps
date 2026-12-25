# Out-of-tree build of gspca_zc3xx. The stock gspca_main is used unchanged.
KVER ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVER)/build

obj-m := gspca_zc3xx.o
gspca_zc3xx-y := zc3xx.o

# Match the compiler the kernel was built with.
ifneq ($(shell grep -s CONFIG_CC_IS_CLANG=y $(KDIR)/.config),)
LLVM_ARG := LLVM=1
endif

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) $(LLVM_ARG) modules
clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) $(LLVM_ARG) clean

# Build, and check that the module fits the kernel's gspca_main.
checked: all
	./tools/check-abi.sh $(KVER)

# Permanent install for all kernels, rebuilt by DKMS when they are updated.
DKMS_NAME := gspca-zc3xx-stx
DKMS_VER := 1.2
DKMS_SRC := /usr/src/$(DKMS_NAME)-$(DKMS_VER)
install:
	install -d $(DKMS_SRC)/tools
	install -m644 Makefile dkms.conf zc3xx.c zc3xx-reg.h gspca.h jpeg.h $(DKMS_SRC)
	install -m755 tools/check-abi.sh $(DKMS_SRC)/tools
	for k in /lib/modules/*/build/Makefile; do \
		k=$${k#/lib/modules/}; \
		dkms install --force $(DKMS_NAME)/$(DKMS_VER) -k $${k%%/*} || exit 1; \
	done
uninstall:
	dkms remove $(DKMS_NAME)/$(DKMS_VER) --all
.PHONY: all clean checked install uninstall

check:
	sed -n '/^#define ZC3XX_FRAME_HDR_SZ/,/^static int sd_set_jcomp/{/^static int sd_set_jcomp/!p}' zc3xx.c > tests/pkt_scan.inc
	gcc -Wall -g -O1 -fsanitize=address,undefined -Itests -o tests/pkt_scan_test tests/pkt_scan_test.c
	./tests/pkt_scan_test
.PHONY: check
