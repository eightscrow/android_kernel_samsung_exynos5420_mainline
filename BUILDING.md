# Building the Galaxy Tab S 10.5 LTE (SM-T805) Android kernel

This repository contains the Linux 6.18.y kernel source for the Samsung
Galaxy Tab S 10.5 LTE (`chagalllte`, Exynos 5420) running Android.

## Toolchain

Build with LLVM/Clang (AOSP `clang-r584948b` or LLVM 18+) and standard
Linux kernel build tools (`make`, `bc`, `bison`, `flex`, `python3`,
`dtc`, `perl`, `kmod`/`depmod`).

## Standalone kernel build

`arch/arm/configs/chagall_android_defconfig` is a self-contained
configuration matching the SM-T805 Android kernel build, with
`CONFIG_INITRAMFS_SOURCE` left empty so the kernel image, device tree
blob, and loadable modules compile without an external Android source
tree. `arch/arm/configs/exynos5420_android.config` holds the smaller
device fragment merged on top of `exynos5_defconfig` and LineageOS
Android fragments in an integrated ROM build.

```sh
make O=out ARCH=arm LLVM=1 KCFLAGS=-mcpu=cortex-a15 chagall_android_defconfig
make O=out ARCH=arm LLVM=1 KCFLAGS=-mcpu=cortex-a15 \
    zImage modules samsung/exynos5420-chagall-lte-android.dtb
```

Outputs:

- `out/arch/arm/boot/zImage`
- `out/arch/arm/boot/dts/samsung/exynos5420-chagall-lte-android.dtb`
- `out/modroot/lib/modules/*` via:

```sh
make O=out ARCH=arm LLVM=1 KCFLAGS=-mcpu=cortex-a15 \
    INSTALL_MOD_PATH="$PWD/out/modroot" INSTALL_MOD_STRIP=1 modules_install
```

## Packing `zImage-dtb` and embedding an Android ramdisk

The Samsung SBOOT bootloader expects the DTB appended to `zImage` and
the Android first-stage ramdisk built into the kernel image
(`CONFIG_INITRAMFS_SOURCE`), rather than loaded as a separate `boot.img`
ramdisk.

1. Obtain the `ramdisk.img` (gzip-compressed cpio archive) produced by
   the target Android ROM build, decompress it into the kernel build
   directory, and enable it in `.config`:

```sh
gzip -dc /path/to/ramdisk.img > out/initramfs.cpio
scripts/config --file out/.config \
    --set-str INITRAMFS_SOURCE "initramfs.cpio" \
    --enable INITRAMFS_COMPRESSION_NONE
make O=out ARCH=arm LLVM=1 KCFLAGS=-mcpu=cortex-a15 olddefconfig
make O=out ARCH=arm LLVM=1 KCFLAGS=-mcpu=cortex-a15 \
    zImage modules samsung/exynos5420-chagall-lte-android.dtb
```

2. Concatenate the kernel image and LTE Android DTB:

```sh
cat out/arch/arm/boot/zImage \
    out/arch/arm/boot/dts/samsung/exynos5420-chagall-lte-android.dtb \
    > out/zImage-dtb
```

3. Ship the required vendor modules (and their dependencies from
   `modules.dep`): `brcmfmac`, `brcmfmac-wcc`, `hci_uart`, `s5p-mfc`,
   `s5p-jpeg`, `exynos-gsc`, `pwm-samsung`, `max77693-haptic`,
   `bmc150-accel-i2c`, `bmg160_i2c`, `ak8975`, `cm3323`, `chagall-dt2w`,
   `s5p-fimc`, `exynos-fimc-lite`, `s5p-csis`, `s5k6b2`, `imx134`,
   `sd_mod`, `usb-storage`, `snd-usb-audio`, `hid-multitouch`,
   `exynos5422-dmc`, `sipc5-hsic`, and `cdc_ncm`.

## Third-party notices for binary distribution

The kernel is licensed under GPLv2 (`COPYING`). In addition, the
following MobiCore header files carry 3-clause BSD notices that must be
preserved in source and included in accompanying documentation when
distributing compiled binaries:

- `drivers/misc/gud/build_tag.h`
- `drivers/misc/gud/public/mc_linux.h`
- `drivers/misc/gud/public/version.h`
