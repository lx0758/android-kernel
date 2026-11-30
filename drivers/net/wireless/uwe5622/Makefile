# SPDX-License-Identifier: GPL-2.0
#
# Unisoc UWE5621/UWE5622 组合无线芯片驱动（SDIO 核 + WiFi + 蓝牙 tty）。
#
# 板级内核是 mixed build：板级没有自己的 vmlinux，本目录里任何 obj-y 都会被
# 丢弃（见 arch/arm64/configs/orangepi3b_gki.fragment 头部说明）。所以：
#   * CONFIG_SPARD_WLAN_SUPPORT 是三态符号，板级 fragment 声明为 =m；
#   * 这里用 obj-$(CONFIG_SPARD_WLAN_SUPPORT) 进入子目录，结果只能是 obj-m；
#   * 子目录内部 unisocwcn/Makefile 保持 obj-m 分支，
#     CONFIG_WCN_BSP_DRIVER_BUILDIN 必须保持未设置。
obj-$(CONFIG_SPARD_WLAN_SUPPORT) += unisocwcn/
obj-$(CONFIG_WLAN_UWE5622) += unisocwifi/
obj-$(CONFIG_TTY_OVERY_SDIO) += tty-sdio/

UNISOCWCN_DIR := $(shell cd $(src)/unisocwcn/ && /bin/pwd)
UNISOC_BSP_INCLUDE := $(UNISOCWCN_DIR)/include
export UNISOC_BSP_INCLUDE

# 固件搜索路径。Android 的 ueventd 把 /vendor/firmware 作为固件目录，
# 内核命令行也带 firmware_class.path=/vendor/firmware，两者保持一致。
# 允许构建参数覆盖，便于在非 Android 环境复用本目录。
UNISOC_FW_PATH_CONFIG ?= "/vendor/firmware/"
export UNISOC_FW_PATH_CONFIG

# WiFi 板级参数文件（wifi_<chipid>_<ant>ant.ini）的目录。
UNISOC_WIFI_CUS_CONFIG ?= "/vendor/firmware"
export UNISOC_WIFI_CUS_CONFIG