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
install: all
	install -Dm644 gspca_zc3xx.ko /lib/modules/$(KVER)/updates/gspca_zc3xx.ko
	depmod $(KVER)
uninstall:
	rm -f /lib/modules/$(KVER)/updates/gspca_zc3xx.ko
	depmod $(KVER)
.PHONY: all clean install uninstall
check:
	sed -n '/^#define ZC3XX_FRAME_HDR_SZ/,/^}/p' zc3xx.c > tests/pkt_scan.inc
	gcc -Wall -g -O1 -fsanitize=address,undefined -Itests -o tests/pkt_scan_test tests/pkt_scan_test.c
	./tests/pkt_scan_test
.PHONY: check
