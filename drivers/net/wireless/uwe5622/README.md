# uwe5622 Linux Driver

> **本仓集成说明（AOSP 板级内核）**
>
> 本目录是树外驱动 vendor 进 `kernel-6.18/common/` 后的副本，来源与移植记录见
> `vendor/6xyun/.root/openspec/changes/orangepi-3b-wireless-bringup/`。相对上游
> 仓库只做构建系统适配，不改驱动业务逻辑：
>
> - 顶层 `Makefile` 用 `obj-$(CONFIG_SPARD_WLAN_SUPPORT) += unisocwcn/` 进入
>   子目录，`CONFIG_SPARD_WLAN_SUPPORT` 是**三态**符号（板级 fragment 声明
>   `=m`）。板级是 mixed build，板级 `obj-y` 会被丢弃，所以不能写回 `obj-y`。
> - `CONFIG_WCN_BSP_DRIVER_BUILDIN` 必须保持未设置，`unisocwcn/Makefile` 才会
>   走 `obj-m` 分支。
> - 固件默认路径改为 `/vendor/firmware/`（`UNISOC_FW_PATH_CONFIG`、
>   `UNISOC_WIFI_CUS_CONFIG`），与 Android ueventd 的固件目录一致。
> - 三个产物：`uwe5622_bsp_sdio.ko`、`sprdwl_ng.ko`、`sprdbt_tty.ko`，需同时
>   出现在 `kernel-6.18/common/BUILD.bazel` 的 `_ORANGEPI3B_MODULE_OUTS` 中。
> - `unisocwifi/cfg80211.c` 用 `SPRDWL_CFG80211_WDEV_OPS` /
>   `SPRDWL_CFG80211_REMAIN_RX_ADDR` 选择本树（AOSP 6.18.33）已 backport 的
>   7.x cfg80211 操作签名，不能按 `LINUX_VERSION_CODE` 的上游版本号判断。
> - GKI 的 `build/kernel/abi/symbols.deny` 禁止模块 `filp_open`/`kernel_read`/
>   `kernel_write`。固件与 WiFi ini 改用 `request_firmware()`；分区固件解析、
>   CP2 日志转储、抓包落盘、调试 ini、psm/softap/WoBLE 配置文件读取已停用，
>   相关接口保留但不访问文件系统。
>
> 上游 `reference/`、`workflow_files/`、`unisocwcn/fw/*.hex` 与 CI 配置未纳入
> 内核树，避免把 27MB 历史补丁和 10MB hex 固件带进构建。

Linux kernel drivers for the Unisoc/Spreadtrum uwe5622 wireless connectivity chipset.

## Overview

This repository provides out-of-tree kernel drivers for the uwe5622 wireless chipset, commonly found on ARM-based single-board computers from Allwinner and Rockchip platforms (e.g., Orange Pi Zero 2, Orange Pi 3 LTS, Orange Pi 4).

The uwe5622 is a combo chipset that provides:
- **WiFi** (802.11b/g/n, 2.4 GHz)
- **Bluetooth** (BLE + Classic)
- **GNSS** (GPS/GLONASS/BeiDou/Galileo)

## Project Structure

```
uwe5622/
├── unisocwcn/      # Wireless Connectivity Network core
│   ├── boot/       # Firmware/boot loader
│   ├── gnss/       # GNSS driver components
│   ├── sdio/       # SDIO interface
│   ├── usb/        # USB interface
│   ├── pcie/       # PCIe interface
│   └── ...
├── unisocwifi/     # WiFi driver (cfg80211-based)
├── tty-sdio/       # TTY over SDIO driver (for Bluetooth)
└── reference/      # Historical patches and documentation
```

## Features

- **WiFi driver**: Full cfg80211-based implementation supporting:
  - Station and SoftAP modes
  - IBSS (Ad-hoc) with WPA2 support
  - WMM AC certification
  - NAN (Neighbor Awareness Network)
  - RTT (Round Trip Time)
  - DFS (Dynamic Frequency Selection)

- **Bluetooth**: TTY over SDIO for Bluetooth HCI communication

- **GNSS**: Support for multiple satellite navigation systems

- **Power Management**: Platform-specific power saving and sleep modes

## Status

This is community-maintained software derived from vendor BSPs. It is actively developed to support newer kernel versions as they are released.

## Kernel Compatibility

The drivers are maintained to work with modern kernel versions. Patches for specific kernel versions are available in the `reference/` directory.

Supported kernel versions include:
- Linux 6.1
- Linux 6.12
- Linux 6.18
- Linux 7.0
- Linux 7.1

## Building

### In an Armbian image

The driver is built automatically and included in images created with the Armbian
Build Framework.

### Out of tree with DKMS

A `dkms.conf` is provided, so the driver can be built against the kernel the
system is actually running and reinstalled automatically on kernel updates:

```sh
sudo apt install dkms
sudo cp -r . /usr/src/uwe5622-1.0
sudo dkms add -m uwe5622 -v 1.0
sudo dkms install -m uwe5622 -v 1.0
```

This builds and installs `uwe5622_bsp_sdio`, `sprdwl_ng` and `sprdbt_tty` under
`/lib/modules/$(uname -r)/updates/dkms/`, and runs `depmod`.

Notes:

* The default `dkms.conf` builds the **Allwinner** variant
  (`CONFIG_AW_WIFI_DEVICE_UWE5622=y`). On Rockchip boards replace it with
  `CONFIG_RK_WIFI_DEVICE_UWE5622=y` in `MAKE[0]`.
* DKMS only provides the kernel modules. The **device tree** has to describe the
  chip already (the SDIO bus and the `mmc-pwrseq` that powers/resets it, plus the
  `uwe-bsp` node when the driver is built with `CONFIG_WCN_PARSE_DTS`), and the
  **firmware** has to be in place — see below.
* Verified with DKMS 3.2.2: builds against Linux 7.2 and installs correctly
  (cross-built for arm64, so `strip` warns about the architecture; a native build
  on the board does not).


## Platform Support

Tested on:
- **Orange Pi Zero 2** (Allwinner H616)
- **Orange Pi 3 LTS** (Allwinner H6)
- **Orange Pi 4** (Rockchip RK3399)
- Similar boards with UWE5622 chipset

## Firmware

The WCN core looks for `wcnmodem.bin` in `/lib/firmware/uwe5622/` first and in
`/lib/firmware/` as a fallback: the first path comes from `UNISOC_FW_PATH_CONFIG`
in the top-level Makefile, the second is the hardcoded entry in
`unisocwcn/platform/wcn_boot.c`. Either location works, and the firmware shipped
with the boards is normally in `/lib/firmware/`:

- `wcnmodem.bin` - main firmware binary
- `nvm.bin` - NV configuration

The WiFi driver additionally reads its per-board configuration
(`wifi_2355b001_1ant.ini` and similar) from the default firmware path, so
`/lib/firmware/` is the location that covers both.

## Contributing

This is community-supported software. Contributions are certainly appreciated.

## License

GPL-2.0

## References

- Original driver source: Spreadtrum Communications Inc.
- Armbian integration: https://github.com/armbian/build
