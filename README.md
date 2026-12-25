# mt6785-linux (nashc)

Linux **7.3.4** kernel tree for the **Realme 8 4G (`nashc` / RMX3085, project `20730`)** on the **MediaTek MT6785** (Helio G95), built on top of [`kalpakprod/mt6785-linux`](https://github.com/kalpakprod/mt6785-linux) with its full commit history preserved.

For LineageOS 24 (Android 17) inline builds, this repository is checked out at `kernel/realme/nashc` and configured by [`android_device_realme_nashc`](https://github.com/nashc-7-3/android_device_realme_nashc).

## Building

### Standalone

```sh
make ARCH=arm64 LLVM=1 nashc_defconfig
make ARCH=arm64 LLVM=1 -j"$(nproc)" Image.gz dtbs modules
```

- Defconfig: `arch/arm64/configs/nashc_defconfig` (upstream `configs/mt6785-rosemary.config` is retained for reference)
- Device tree: `arch/arm64/boot/dts/mediatek/mt6785-realme-nashc.dtb` (audio overrides in `mt6785-realme-nashc-audio.dtsi`)

### Inline LineageOS Build

Configured in `android_device_realme_nashc`:

- `TARGET_KERNEL_SOURCE := kernel/realme/nashc`
- `TARGET_KERNEL_CONFIG := nashc_defconfig`
- `TARGET_KERNEL_CLANG_COMPILE := true` (`r547379`)
- `TARGET_KERNEL_NO_GCC := true`
- `BOARD_KERNEL_IMAGE_NAME := Image.gz`

> Note: Inline compilation with LineageOS's Clang `r547379` toolchain has not yet been build-tested after switching away from prebuilt images. Verify that `kernel.mk` selects `mt6785-realme-nashc.dtb` when `BOARD_INCLUDE_DTB_IN_BOOTIMG := true`.

Vendor firmware is not included in this repository; it comes from the device's vendor partition.

## Status on Realme 8 4G (`nashc`)

| Area | State | Notes |
|---|---|---|
| Boot, UFS, ADB | Working | Boots LineageOS 24 (Android 17) |
| Display (`AMS643XY04` AMOLED, DSI) | Partial | Works on boot; wake-from-sleep black screen issue needs further verification |
| Speaker & earpiece audio (`AW88264`, `MT6359`) | Working | Bottom speaker works; earpiece (upper speaker) confirmed working on v8.5 |
| 3.5 mm jack (`ACCDET` / `MT6359`) | In progress | Vendor audio HAL / `audio_device.xml` fix prepared; not yet confirmed on device |
| RIL / Modem / VoLTE (`rosemary_ccci`) | Working / Partial | VoLTE and cellular calls brought up |
| Battery / Charging (`MT6360`, `MT6359`, `bq27541` RO) | In progress | `MT6359` OCV gauge readings fluctuate; read-only Oplus `bq27541` (`i2c7@0x55`) driver added |
| Cameras (`IMX471`, `OV8856`, `seninf`, `camsv`, `FAN53870`) | In progress | Black/green preview; bring-up ongoing |
| Wi-Fi (`gen4m`), BT, SCP / SensorHub, Vibrator (`MT6359` LDO) | Included | Ongoing device verification |

## Related Repositories

- [`nashc-7-3/android_device_realme_nashc`](https://github.com/nashc-7-3/android_device_realme_nashc) — LineageOS device tree
- [`nashc-7-3/android_vendor_realme_nashc`](https://github.com/nashc-7-3/android_vendor_realme_nashc) — proprietary vendor blobs
- [`nashc-7-3/android_vendor_realme_nashc-opluscamera`](https://github.com/nashc-7-3/android_vendor_realme_nashc-opluscamera) — Realme/Oplus camera package (Git LFS)
- [`nashc-7-3/android_hardware_interfaces`](https://github.com/nashc-7-3/android_hardware_interfaces) — HAL fixes

## Upstream & Credits

- [`kalpakprod/mt6785-linux`](https://github.com/kalpakprod/mt6785-linux) (`c9106500a001521ef11f17a90d5faebbfca63d21`) — full commit history preserved below the `nashc` commits
- [`Dinolek/mt6785-mainline`](https://github.com/Dinolek/mt6785-mainline) — original MT6785 mainline SoC base forward-ported to Linux 7.3.4

## Licence

GPL-2.0, as the Linux kernel. See `COPYING`.
