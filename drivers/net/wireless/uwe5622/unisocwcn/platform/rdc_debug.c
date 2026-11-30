/*
 *  log, watchdog, loopcheck, reset, .
 *
 *  WCN log debug module header.
 *
 *  Copyright (C) 2017 Spreadtrum Company
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License version 2 as
 *  published by the Free Software Foundation.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 *  GNU General Public License for more details.
 *
 * NOTE (AOSP / GKI):
 * 原实现把 CP2 日志/内存转储写到 /data/unisoc_dbg（filp_open、kernel_write、
 * 目录遍历）。GKI 的 build/kernel/abi/symbols.deny 禁止厂商模块直接访问文件，
 * 且这些转储只用于研发分析，不属于开机或无线功能必需路径。
 *
 * 本文件保留对外接口（wcn_dump.c / wcn_procfs.c 会调用），但不再落盘：
 * 回调直接丢弃数据，配置函数返回成功，proc 控制入口仍可写入而不报错。
 */

#include <linux/kernel.h>
#include <linux/module.h>

#include "rdc_debug.h"

int log_rx_callback(void *addr, unsigned int len)
{
	(void)addr;
	(void)len;
	return 0;
}

int dumpmem_rx_callback(void *addr, unsigned int len)
{
	(void)addr;
	(void)len;
	return 0;
}

int wcn_set_log_file_limit_size(unsigned int log_file_limit_size)
{
	(void)log_file_limit_size;
	return 0;
}

int wcn_set_log_file_max_num(unsigned int log_file_max_num)
{
	(void)log_file_max_num;
	return 0;
}

int wcn_set_log_file_cover_old(unsigned int is_cover_old)
{
	(void)is_cover_old;
	return 0;
}

int wcn_set_log_file_path(char *path, unsigned int path_len)
{
	(void)path;
	(void)path_len;
	return 0;
}

int wcn_debug_init(void)
{
	return 0;
}