/*
 * Copyright (c) 2017 Spreadtrum
 *
 * WCN partition parser for different CPU have different path with EMMC and NAND
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * NOTE (AOSP / GKI):
 * 原实现从 /、/etc 下的 fstab 里找 userdata 分区，拼出 wcnmodem 的块设备路径，
 * 并用 filp_open/kernel_read/iterate_dir 直接访问文件系统。GKI 的
 * build/kernel/abi/symbols.deny 明确禁止厂商模块打开文件（filp_open、
 * kernel_read 等），因此这条分区固件路径不可用。
 *
 * 本板固件由设备树 unisoc,btwf-file-name 指定为 /vendor/firmware/wcnmodem.bin，
 * wcn_boot.c 的 find_firmware_path() 在 BTWF_FIRMWARE_PATH 非空时直接返回，
 * 不会调用本函数；真正加载走 request_firmware()。这里固定返回 -ENOENT，
 * 保留接口供未启用 DTS 路径的旧平台使用（那些平台需改回分区加载方案）。
 */

#include <linux/errno.h>
#include <linux/module.h>

#include "wcn_parn_parser.h"

int parse_firmware_path(char *firmware_path)
{
	if (firmware_path)
		firmware_path[0] = '\0';

	return -ENOENT;
}