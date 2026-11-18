/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Explicit dma-buf surface fences for the iris video driver.
 *
 * iris-vaapi hands decoded pictures to the display stack through dma-bufs.
 * The VPU (and the driver's own Vulkan copy) write those buffers while the
 * GPU samples them, and nothing in the kernel serialises the two: there is no
 * implicit fence on the buffer and the VPU stack has no notion of one.  At
 * 4K the race window is large enough that the GPU job touching the buffer
 * never completes, which wedges the compositor (no swap ever returns).
 *
 * The userspace driver already carries the ABI: attach a fence to a buffer's
 * reservation object before the write is issued, signal it when the write is
 * complete.  Any dma-buf importer that honours reservation fences (GBM/EGL,
 * Wayland compositor) then waits for the VPU side instead of reading garbage.
 */

#ifndef __IRIS_SURFACE_FENCE_H__
#define __IRIS_SURFACE_FENCE_H__

#include <linux/ioctl.h>
#include <linux/types.h>

struct iris_surface_fence_cmd {
	__u32 op;
	__s32 dmabuf_fd;
	__u64 token;
};

#define IRIS_SURFACE_FENCE_ATTACH	1
#define IRIS_SURFACE_FENCE_SIGNAL	2

#define VIDIOC_IRIS_SURFACE_FENCE \
	_IOW('V', BASE_VIDIOC_PRIVATE, struct iris_surface_fence_cmd)

struct iris_core;

int iris_surface_fence_attach(struct iris_core *core, int dmabuf_fd,
			      u64 token);
int iris_surface_fence_signal(struct iris_core *core, u64 token);
void iris_surface_fence_signal_all(struct iris_core *core);
long iris_surface_fence_ioctl(struct iris_core *core, unsigned int cmd,
			      unsigned long arg);

#endif /* __IRIS_SURFACE_FENCE_H__ */
