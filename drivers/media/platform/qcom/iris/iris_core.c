// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/pm_runtime.h>
#include <linux/sysfs.h>

#include "iris_core.h"
#include "iris_ctrls.h"
#include "iris_firmware.h"
#include "iris_state.h"
#include "iris_vpu_common.h"

static int iris_busy_index(enum domain_type domain)
{
	return domain == DECODER ? 0 : 1;
}

void iris_busy_update(struct iris_core *core, enum domain_type domain,
		      bool streaming)
{
	unsigned long flags;
	int idx = iris_busy_index(domain);

	spin_lock_irqsave(&core->busy_lock, flags);
	if (streaming) {
		if (!core->busy_streams[idx]++)
			core->busy_start_ns[idx] = ktime_get_ns();
	} else if (core->busy_streams[idx]) {
		if (!--core->busy_streams[idx])
			core->busy_total_ns[idx] +=
				ktime_get_ns() - core->busy_start_ns[idx];
	}
	spin_unlock_irqrestore(&core->busy_lock, flags);
}

static u64 iris_busy_total_ns(struct iris_core *core, int idx, u64 now)
{
	u64 total = core->busy_total_ns[idx];

	if (core->busy_streams[idx])
		total += now - core->busy_start_ns[idx];

	return total;
}

static int iris_busy_percent(struct iris_core *core, enum domain_type domain)
{
	unsigned long flags;
	u64 now = ktime_get_ns();
	u64 total, busy_delta, wall_delta;
	int idx = iris_busy_index(domain);
	int percent = 0;

	spin_lock_irqsave(&core->busy_lock, flags);
	total = iris_busy_total_ns(core, idx, now);
	if (!core->busy_sample_ns[idx]) {
		core->busy_sample_ns[idx] = now;
		core->busy_sample_busy_ns[idx] = total;
	} else {
		busy_delta = total - core->busy_sample_busy_ns[idx];
		wall_delta = now - core->busy_sample_ns[idx];
		if (wall_delta)
			percent = min_t(u64, div64_u64(busy_delta * 100, wall_delta), 100);
		core->busy_sample_ns[idx] = now;
		core->busy_sample_busy_ns[idx] = total;
	}
	spin_unlock_irqrestore(&core->busy_lock, flags);

	return percent;
}

static ssize_t decoder_busy_percent_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct iris_core *core = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", iris_busy_percent(core, DECODER));
}
static DEVICE_ATTR_RO(decoder_busy_percent);

static ssize_t encoder_busy_percent_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct iris_core *core = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", iris_busy_percent(core, ENCODER));
}
static DEVICE_ATTR_RO(encoder_busy_percent);

static struct attribute *iris_busy_attrs[] = {
	&dev_attr_decoder_busy_percent.attr,
	&dev_attr_encoder_busy_percent.attr,
	NULL
};

const struct attribute_group iris_busy_group = {
	.attrs = iris_busy_attrs,
};

void iris_core_deinit(struct iris_core *core)
{
	int ret;

	ret = pm_runtime_resume_and_get(core->dev);

	/* The threaded IRQ handler takes core->lock, so the interrupt has to be
	 * quiesced before the lock is taken: iris_vpu_power_off() ends with
	 * disable_irq(), which synchronises with that handler, and with the lock
	 * already held the handler can never finish -> unload deadlocks (seen as
	 * an unkillable modprobe stuck in __synchronize_irq while irq/NN-iris
	 * sits in iris_hfi_isr_handler).  The disable here only adds a level to
	 * the nest count; the device is torn down right after. */
	disable_irq(core->irq);

	mutex_lock(&core->lock);
	if (core->state != IRIS_CORE_DEINIT) {
		iris_fw_unload(core);

		if (!ret)
			iris_vpu_power_off(core);

		iris_hfi_queues_deinit(core);
		core->state = IRIS_CORE_DEINIT;
	}
	mutex_unlock(&core->lock);

	if (!ret)
		pm_runtime_put_sync(core->dev);
}

static int iris_wait_for_system_response(struct iris_core *core)
{
	int ret;

	if (core->state == IRIS_CORE_ERROR)
		return -EIO;

	ret = wait_for_completion_timeout(&core->core_init_done,
					  msecs_to_jiffies(HW_RESPONSE_TIMEOUT_VALUE));
	if (!ret) {
		core->state = IRIS_CORE_ERROR;
		return -ETIMEDOUT;
	}

	return 0;
}

int iris_core_init(struct iris_core *core)
{
	const struct vpu_ops *vpu_ops = core->iris_platform_data->vpu_ops;
	int ret;

	mutex_lock(&core->lock);
	if (core->state == IRIS_CORE_INIT) {
		ret = 0;
		goto exit;
	} else if (core->state == IRIS_CORE_ERROR) {
		ret = -EINVAL;
		goto error;
	}

	core->state = IRIS_CORE_INIT;

	ret = iris_hfi_queues_init(core);
	if (ret)
		goto error;

	ret = iris_vpu_power_on(core);
	if (ret)
		goto error_queue_deinit;

	ret = iris_fw_load(core);
	if (ret)
		goto error_power_off;

	ret = iris_vpu_boot_firmware(core);
	if (ret)
		goto error_unload_fw;

	ret = iris_vpu_switch_to_hwmode(core);
	if (ret)
		goto error_unload_fw;

	if (vpu_ops->disable_arp)
		vpu_ops->disable_arp(core);

	core->iris_firmware_data->init_hfi_ops(core);
	iris_session_init_caps(core);

	ret = iris_hfi_core_init(core);
	if (ret)
		goto error_unload_fw;

	mutex_unlock(&core->lock);

	return iris_wait_for_system_response(core);

error_unload_fw:
	iris_fw_unload(core);
error_power_off:
	iris_vpu_power_off(core);
error_queue_deinit:
	iris_hfi_queues_deinit(core);
error:
	core->state = IRIS_CORE_DEINIT;
exit:
	mutex_unlock(&core->lock);

	return ret;
}
