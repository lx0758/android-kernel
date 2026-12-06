/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Copyright (c) Fuzhou Rockchip Electronics Co.Ltd
 * Authors:
 *	Mark Yao <yzq@rock-chips.com>
 *
 * Userspace interface for creating Rockchip GEM objects of an arbitrary
 * size and obtaining their mmap offset. AOSP kernels do not carry these
 * downstream ioctls; they are needed by minigbm's rockchip backend to
 * allocate decoder capture buffers with hardware-specific stride and
 * trailing colmv space.
 */

#ifndef _UAPI_ROCKCHIP_DRM_H
#define _UAPI_ROCKCHIP_DRM_H

#include <drm/drm.h>

#if defined(__cplusplus)
extern "C" {
#endif

/**
 * struct drm_rockchip_gem_create - create a GEM object with an explicit size
 * @size: user-desired allocation size in bytes
 * @flags: memory type / cache attribute requests (currently unused)
 * @handle: returned GEM handle
 */
struct drm_rockchip_gem_create {
	__u64 size;
	__u32 flags;
	__u32 handle;
};

/**
 * struct drm_rockchip_gem_map_off - get the mmap offset of a GEM object
 * @handle: GEM handle
 * @pad: padding to 64-bit alignment
 * @offset: returned mmap offset
 */
struct drm_rockchip_gem_map_off {
	__u32 handle;
	__u32 pad;
	__u64 offset;
};

#define DRM_ROCKCHIP_GEM_CREATE		0x00
#define DRM_ROCKCHIP_GEM_MAP_OFFSET	0x01

#define DRM_IOCTL_ROCKCHIP_GEM_CREATE						\
	DRM_IOWR(DRM_COMMAND_BASE + DRM_ROCKCHIP_GEM_CREATE,			\
		 struct drm_rockchip_gem_create)

#define DRM_IOCTL_ROCKCHIP_GEM_MAP_OFFSET					\
	DRM_IOWR(DRM_COMMAND_BASE + DRM_ROCKCHIP_GEM_MAP_OFFSET,			\
		 struct drm_rockchip_gem_map_off)

#if defined(__cplusplus)
}
#endif

#endif /* _UAPI_ROCKCHIP_DRM_H */
