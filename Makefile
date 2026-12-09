KDIR ?= /lib/modules/$(shell uname -r)/build

.PHONY: all vaapi check dtbo kernel clean

all: vaapi dtbo

vaapi:
	CPPFLAGS="$(CPPFLAGS) -DVPU_BOOK_S" $(MAKE) -C vaapi build/vpu_drv_video.so

check:
	VPU_SC8180X_BRINGUP= CPPFLAGS="$(CPPFLAGS) -DVPU_BOOK_S" $(MAKE) -C vaapi check

dtbo: dts/book-s-iris.dtbo

dts/book-s-iris.dtbo: dts/book-s-iris.dtso
	cpp -P -nostdinc -undef -x assembler-with-cpp $< dts/book-s-iris.dts
	dtc -@ -I dts -O dtb -o $@ dts/book-s-iris.dts

kernel:
	$(MAKE) -C $(KDIR) M=$(CURDIR)/kernel modules

clean:
	$(MAKE) -C vaapi clean
	rm -f dts/book-s-iris.dts dts/book-s-iris.dtbo
	rm -f kernel/*.o kernel/*.ko kernel/*.mod kernel/*.mod.c kernel/*.cmd \
	      kernel/.*.cmd kernel/Module.symvers kernel/modules.order kernel/.module-common.c
	rm -rf kernel/.tmp_versions
