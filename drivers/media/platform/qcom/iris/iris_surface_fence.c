// SPDX-License-Identifier: GPL-2.0-only
/*
 * Explicit dma-buf surface fences for the iris video driver.
 *
 * iris-vaapi exports every decoded picture as a dma-buf and the display stack
 * imports it (Chromium GPU process, Wayland compositor, EGL/GBM).  The VPU and
 * the driver's own Vulkan copy write those buffers while the GPU samples them,
 * and this kernel has no serialisation for that: the buffers carry no implicit
 * fence and the VPU stack has no notion of one.  At 4K the race window is large
 * enough that the GPU job touching the buffer stops completing, the compositor
 * never gets its buffer release back and the whole window freezes while the
 * decoder keeps overwriting the visible buffer ("older frames repeat").
 *
 * ABI (already used by iris-vaapi's v4l2_dec.c):
 *   ATTACH: dmabuf_fd + token -> append an unsignalled dma_fence to the
 *           buffer's reservation object as a write fence, remember it.
 *   SIGNAL: token -> signal that fence and drop it.
 * A dma-buf importer that honours reservation fences (GBM/EGL, Wayland
 * compositor) then waits until the VPU side is done instead of reading a
 * half-written picture.
 */

#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-resv.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>

#include <media/v4l2-dev.h>

#include "iris_core.h"
#include "iris_surface_fence.h"

MODULE_IMPORT_NS("DMA_BUF");

struct iris_surface_fence {
	struct dma_fence	fence;
	struct list_head	node;
	struct rcu_head		rcu;
	u64			token;
	spinlock_t		lock;
};

static atomic64_t iris_sf_context = ATOMIC64_INIT(0);

static const char *
iris_sf_get_driver_name(struct dma_fence *fence)
{
	return "iris-vpu";
}

static const char *
iris_sf_get_timeline_name(struct dma_fence *fence)
{
	return "iris-surface";
}

static bool
iris_sf_enable_signaling(struct dma_fence *fence)
{
	return true;
}

static void
iris_sf_release(struct dma_fence *fence)
{
	struct iris_surface_fence *sf;

	sf = container_of(fence, struct iris_surface_fence, fence);
	kfree_rcu(sf, rcu);
}

static const struct dma_fence_ops iris_sf_ops = {
	.get_driver_name	= iris_sf_get_driver_name,
	.get_timeline_name	= iris_sf_get_timeline_name,
	.enable_signaling	= iris_sf_enable_signaling,
	.release		= iris_sf_release,
};

static struct iris_surface_fence *
iris_surface_fence_find(struct iris_core *core, u64 token)
{
	struct iris_surface_fence *sf;

	list_for_each_entry(sf, &core->surface_fences, node) {
		if (sf->token == token)
			return sf;
	}

	return NULL;
}

int
iris_surface_fence_attach(struct iris_core *core, int dmabuf_fd, u64 token)
{
	struct iris_surface_fence *sf;
	struct dma_buf *dmabuf;
	struct dma_resv *resv;
	int ret;

	if (dmabuf_fd < 0)
		return -EINVAL;

	dmabuf = dma_buf_get(dmabuf_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	sf = kzalloc(sizeof(*sf), GFP_KERNEL);
	if (!sf) {
		ret = -ENOMEM;
		goto err_buf;
	}

	sf->token = token;
	spin_lock_init(&sf->lock);
	dma_fence_init(&sf->fence, &iris_sf_ops, &sf->lock,
		       atomic64_inc_return(&iris_sf_context), 1);

	mutex_lock(&core->surface_fence_lock);
	if (iris_surface_fence_find(core, token)) {
		ret = -EEXIST;
	} else {
		list_add_tail(&sf->node, &core->surface_fences);
		ret = 0;
	}
	mutex_unlock(&core->surface_fence_lock);
	if (ret)
		goto err_fence;

	resv = dmabuf->resv;
	dma_resv_lock(resv, NULL);
	ret = dma_resv_reserve_fences(resv, 1);
	if (!ret)
		dma_resv_add_fence(resv, &sf->fence, DMA_RESV_USAGE_WRITE);
	dma_resv_unlock(resv);
	if (ret)
		goto err_unlist;

	/*
	 * The fence must not hold a reference on the buffer: the buffer's
	 * reservation object keeps the fence, also after it is signalled, until
	 * a later write fence replaces it or the buffer is freed. A buffer
	 * reference in the fence closes a cycle, and every buffer that ever had
	 * a surface fence then leaks together with its fence.
	 */
	dma_buf_put(dmabuf);
	return 0;

err_unlist:
	mutex_lock(&core->surface_fence_lock);
	list_del(&sf->node);
	mutex_unlock(&core->surface_fence_lock);
err_fence:
	dma_fence_put(&sf->fence);
err_buf:
	dma_buf_put(dmabuf);
	return ret;
}

static void
iris_surface_fence_complete(struct iris_surface_fence *sf)
{
	dma_fence_signal(&sf->fence);
	dma_fence_put(&sf->fence);
}

int
iris_surface_fence_signal(struct iris_core *core, u64 token)
{
	struct iris_surface_fence *sf;

	mutex_lock(&core->surface_fence_lock);
	sf = iris_surface_fence_find(core, token);
	if (sf)
		list_del(&sf->node);
	mutex_unlock(&core->surface_fence_lock);

	if (!sf)
		return -ENOENT;

	iris_surface_fence_complete(sf);

	return 0;
}

/*
 * Signal everything still attached.  Called when the last user closes the
 * video device (or the device goes away): a fence that is never signalled
 * would leave any dma-buf importer waiting forever, which is much worse than
 * an early release.
 */
void
iris_surface_fence_signal_all(struct iris_core *core)
{
	struct iris_surface_fence *sf, *tmp;

	mutex_lock(&core->surface_fence_lock);
	list_for_each_entry_safe(sf, tmp, &core->surface_fences, node) {
		list_del(&sf->node);
		iris_surface_fence_complete(sf);
	}
	mutex_unlock(&core->surface_fence_lock);
}

long
iris_surface_fence_ioctl(struct iris_core *core, unsigned int cmd,
			 unsigned long arg)
{
	struct iris_surface_fence_cmd c;

	if (cmd != VIDIOC_IRIS_SURFACE_FENCE)
		return -ENOTTY;
	if (copy_from_user(&c, (void __user *)arg, sizeof(c)))
		return -EFAULT;

	switch (c.op) {
	case IRIS_SURFACE_FENCE_ATTACH:
		return iris_surface_fence_attach(core, c.dmabuf_fd, c.token);
	case IRIS_SURFACE_FENCE_SIGNAL:
		return iris_surface_fence_signal(core, c.token);
	default:
		return -EINVAL;
	}
}
