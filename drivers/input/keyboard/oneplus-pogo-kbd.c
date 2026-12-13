// SPDX-License-Identifier: GPL-2.0
/*
 * OnePlus pogo-pin keyboard and touchpad driver.
 *
 * Protocol, key maps, touchpad reports and connection handling are based on
 * OnePlus' sm8750_v_15.0.1_pad_3 pogo_keyboard driver.
 */

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/gpio/legacy.h>
#include <linux/hrtimer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/kfifo.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pogo_common.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/proc_fs.h>
#include <linux/regulator/consumer.h>
#include <linux/sched/signal.h>
#include <linux/serial_core.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_ldisc.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define POGO_KEYBOARD_NAME		"pogo_keyboard"
#define POGO_NFC_NAME			"pogo_keyboard_nfc"
#define POGO_TOUCHPAD_NAME		"pogo_touchpad"
#define POGO_WAKEUP_NAME		"pogo_wakeup"
#define POGO_KEYBOARD_COMPATIBLE	"tinno,pogo_keyboard"

#define POGO_UART_BUFFER_SIZE		256
#define POGO_TOUCH_FINGER_MAX		5
#define POGO_DEFAULT_X_MAX		4096
#define POGO_DEFAULT_Y_MAX		4096

#define POGO_HEAD_SYNC			0x55
#define POGO_TAIL_SYNC			0xaa
#define POGO_FRAME_START		0xf1
#define POGO_FRAME_REPEAT		0xf2
#define POGO_FRAME_END			0xfe
#define POGO_KEYBOARD_ADDR		0xa1
#define POGO_PAD_ADDR			0xa2

#define POGO_CMD_KEY			0x01
#define POGO_CMD_MEDIA_KEY		0x02
#define POGO_CMD_TOUCHPAD		0x03
#define POGO_CMD_PARAM_SET		0x20
#define POGO_CMD_PARAM_SET_ACK		0x21
#define POGO_CMD_OTA			0x24
#define POGO_CMD_OTA_ACK		0x25
#define POGO_CMD_SYNC_UPLOAD		0x2f
#define POGO_CMD_I2C_READ_ACK		0x37
#define POGO_CMD_USER_PASSTHROUGH	0x38
#define POGO_CMD_USER_PASSTHROUGH_ACK	0x39
#define POGO_CMD_USER_GENERAL		0x3a
#define POGO_CMD_USER_GENERAL_ACK	0x3b

#define POGO_CRC_POLY_IBM		0x8005
#define POGO_CRC_INIT_IBM		0xc596

#define POGO_STATUS_CONNECTED		BIT(0)
#define POGO_STATUS_LCD_ON		BIT(1)
#define POGO_STATUS_CAPSLOCK		BIT(2)
#define POGO_STATUS_MUTE		BIT(3)
#define POGO_STATUS_MIC_MUTE		BIT(4)

#define POGO_HEARTBEAT_INTERVAL_MS	50
#define POGO_PLUG_INTERVAL_MS		20
#define POGO_POWEROFF_INTERVAL_MS	50
#define POGO_DISCONNECT_MAX		10
#define POGO_PLUG_IN_DISCONNECT_MAX	40
#define POGO_POWEROFF_DISCONNECT_MAX	20
#define POGO_POWEROFF_CONNECT_MAX	12
#define POGO_POWEROFF_CHECK_MAX		20
#define POGO_PLUGIN_CHECK_MAX		6
#define POGO_SYNC_LCD_STATE_MAX		50

#define POGO_DEFAULT_SN_LEN		24
#define POGO_KBVER_LEN_MAX		30
#define POGO_KBLOG_LEN_MAX		106

#define POGO_KEY_LOCKSCREEN		0x280
#define POGO_KEY_SWITCHLANGUAGE		0x282
#define POGO_KEY_MICDISABLE		0x283
#define POGO_KEY_TOUCHPANELMUTE		0x284
#define POGO_KEY_GLOBALSEARCH		0x285
#define POGO_KEY_FULLSCREEN		0x286
#define POGO_KEY_SPLITSCREEN		0x287
#define POGO_KEY_SUPERINTCON		0x289
#define POGO_KEY_CUSTOMERAPP1		0x28a
#define POGO_KEY_CUSTOMERAPP2		0x28b
#define POGO_KEY_KB_ENABLE		0x28e
#define POGO_KEY_KB_DISABLE		0x28f

#ifndef LED_MIC_MUTE
#define LED_MIC_MUTE			0x0b
#endif

enum pogo_keyboard_event {
	POGO_EVENT_PLUG_IN = 1,
	POGO_EVENT_PLUG_OUT,
	POGO_EVENT_LCD_ON,
	POGO_EVENT_LCD_OFF,
	POGO_EVENT_CAPSLOCK_ON,
	POGO_EVENT_CAPSLOCK_OFF,
	POGO_EVENT_MUTE_ON,
	POGO_EVENT_MUTE_OFF,
	POGO_EVENT_MIC_MUTE_ON,
	POGO_EVENT_MIC_MUTE_OFF,
	POGO_EVENT_RX_GPIO,
	POGO_EVENT_RX_UART,
	POGO_EVENT_POWER_ON,
	POGO_EVENT_POWER_OFF,
	POGO_EVENT_REPORT_SN,
	POGO_EVENT_REPORT_TOUCH_STATUS,
	POGO_EVENT_REPORT_KBVER,
	POGO_EVENT_REPORT_KBLOG,
	POGO_EVENT_REPORT_NFC,
	POGO_EVENT_MAX,
};

struct pogo_event_item {
	u8 event;
};

struct pogo_keyboard_data {
	struct platform_device *plat_dev;
	struct task_struct *task;
	struct kfifo event_fifo;
	spinlock_t event_lock;
	int event_pending;

	struct mutex transaction_lock;
	struct file *file_client;
	struct uart_port *port;

	struct input_dev *keyboard;
	struct input_dev *touchpad;
	struct input_dev *wakeup;
	u8 old[8];
	u8 new[8];
	u8 mm_old[4];
	u8 mm_new[4];
	bool is_down;
	unsigned int down_code;
	bool is_mmdown;
	unsigned int down_mmcode;

	u8 touchpad_data[5 + POGO_TOUCH_FINGER_MAX * 5];
	u8 touch_down;
	u8 touch_temp;
	bool touch_left;
	bool touch_right;
	u32 touchpad_x_max;
	u32 touchpad_y_max;
	bool touchpad_disable_state;
	bool touchpad_gesture_state;
	bool touchpad_supported;
	bool report_touch_status;

	u8 write_buf[POGO_UART_BUFFER_SIZE];
	u8 read_buf[POGO_UART_BUFFER_SIZE];
	u8 write_check_buf[POGO_UART_BUFFER_SIZE];
	int read_flag;
	int read_len;
	int write_len;

	u8 recv_buf[POGO_UART_BUFFER_SIZE];
	size_t recv_len;
	unsigned int head_sync_count;
	bool receiving;

	struct pinctrl *pinctrl;
	struct pinctrl_state *uart_rx_set;
	struct pinctrl_state *uart_rx_clear;
	struct pinctrl_state *uart_wake_gpio_pin;
	struct pinctrl_state *power_enable;
	struct pinctrl_state *power_disable;
	struct regulator *vcc_reg;
	bool vcc_from_regulator;
	atomic_t vcc_on;
	int tx_en_gpio;
	int uart_wake_gpio;
	int uart_wake_irq;

	struct hrtimer plug_timer;
	struct hrtimer heartbeat_timer;
	struct hrtimer poweroff_timer;
	struct hrtimer plugin_check_timer;
	bool plug_timer_used;
	int disconnect_count;
	int plug_in_count;
	int poweroff_disconnect_count;
	int poweroff_connect_count;
	int poweroff_check_count;
	int check_connect_count;
	int check_disconnect_count;

	u8 status;
	unsigned int sync_lcd_state_count;
	u8 keyboard_brand;
	u64 mac_addr;
	const char *tty_name;
	const char *keyboard_name;
	const char *keyboard_ble_name;
	u16 product_id;
	u16 crc_init;
	bool crc_from_dts;
	bool battery_supported;
	u8 battery_level;
	bool fw_supported;
	u8 report_sn[POGO_DEFAULT_SN_LEN + 1];
	u8 report_kbver[POGO_KBVER_LEN_MAX + 1];
	u8 kbver_len;
	u8 report_kblog[POGO_KBLOG_LEN_MAX + 1];
	u8 kblog_len;
	u8 nfc_status;
	u8 keypad_status;

	struct class *uevent_class;
	struct device *uevent_dev;
	dev_t uevent_devt;
	struct class *nfc_class;
	struct device *nfc_dev;
	dev_t nfc_devt;
	struct proc_dir_entry *proc_dir;
};

static struct pogo_keyboard_data *pogo_client;
static DECLARE_WAIT_QUEUE_HEAD(pogo_event_wait);
static DECLARE_WAIT_QUEUE_HEAD(pogo_read_wait);

static int pogo_keyboard_write(void *buf, int len);
static int pogo_keyboard_write_and_read(void *wbuf, int wlen,
					void *rbuf, int *rlen);
static void pogo_event_send(u8 event);

static u16 pogo_crc16_byte(u16 crc, u8 data)
{
	int i;

	for (i = 0; i < 8; i++) {
		if (((crc >> 8) ^ data) & 0x80)
			crc = (crc << 1) ^ POGO_CRC_POLY_IBM;
		else
			crc <<= 1;
		data <<= 1;
	}
	return crc;
}

static u16 pogo_crc16(const u8 *buf, size_t len)
{
	u16 crc = POGO_CRC_INIT_IBM;
	size_t i;

	if (pogo_client && pogo_client->crc_init)
		crc = pogo_client->crc_init;
	for (i = 0; i < len; i++)
		crc = pogo_crc16_byte(crc, buf[i]);
	return crc;
}

static int pogo_package_data(const u8 *buf, int len, u8 *out, int *out_len)
{
	u16 crc;
	u8 data_len;
	int i;

	if (!buf || !out || !out_len || len < 2)
		return -EINVAL;
	data_len = buf[1];
	if (data_len + 2 > len || data_len + 20 > POGO_UART_BUFFER_SIZE)
		return -EINVAL;

	for (i = 0; i < 8; i++)
		out[i] = POGO_HEAD_SYNC;
	out[8] = POGO_FRAME_START;
	out[9] = POGO_PAD_ADDR;
	out[10] = POGO_KEYBOARD_ADDR;
	out[11] = buf[0];
	out[12] = data_len;
	memcpy(&out[13], &buf[2], data_len);
	crc = pogo_crc16(&out[8], data_len + 5);
	out[13 + data_len] = crc >> 8;
	out[14 + data_len] = crc;
	out[15 + data_len] = POGO_FRAME_END;
	for (i = 0; i < 4; i++)
		out[16 + data_len + i] = POGO_TAIL_SYNC;
	*out_len = data_len + 20;
	return 0;
}

static bool pogo_frame_valid(const u8 *buf, size_t len)
{
	u16 received;
	u16 calculated;

	if (len < 11 || (buf[2] != POGO_KEYBOARD_ADDR &&
			 buf[2] != POGO_PAD_ADDR))
		return false;
	received = ((u16)buf[len - 5] << 8) | buf[len - 4];
	calculated = pogo_crc16(buf, len - 5);
	return received == calculated;
}

static struct tty_struct *pogo_file_tty(struct file *file)
{
	struct tty_file_private *priv;

	if (!file)
		return NULL;
	priv = file->private_data;
	return priv ? priv->tty : NULL;
}

static int pogo_tty_write_lock(struct tty_struct *tty, bool nonblock)
{
	if (nonblock)
		return mutex_trylock(&tty->atomic_write_lock) ? 0 : -EAGAIN;
	return mutex_lock_interruptible(&tty->atomic_write_lock) ?
		-ERESTARTSYS : 0;
}

static void pogo_tty_write_unlock(struct tty_struct *tty)
{
	mutex_unlock(&tty->atomic_write_lock);
	wake_up_interruptible_poll(&tty->write_wait, EPOLLOUT);
}

static ssize_t pogo_do_tty_write(ssize_t (*write)(struct tty_struct *,
				 struct file *, const unsigned char *, size_t),
				 struct tty_struct *tty, struct file *file,
				 const u8 *buf, size_t count)
{
	ssize_t ret;
	ssize_t written = 0;
	size_t chunk = min_t(size_t, count, 2048);

	ret = pogo_tty_write_lock(tty, file->f_flags & O_NDELAY);
	if (ret)
		return ret;

	if (tty->write_cnt < chunk) {
		u8 *new_buf;

		chunk = max_t(size_t, chunk, 1024);
		new_buf = kmalloc(chunk, GFP_KERNEL);
		if (!new_buf) {
			ret = -ENOMEM;
			goto out;
		}
		kfree(tty->write_buf);
		tty->write_buf = new_buf;
		tty->write_cnt = chunk;
	}

	while (count) {
		size_t size = min(count, chunk);

		memcpy(tty->write_buf, buf, size);
		ret = write(tty, file, tty->write_buf, size);
		if (ret <= 0)
			break;
		written += ret;
		buf += ret;
		count -= ret;
		if (count && signal_pending(current)) {
			ret = -ERESTARTSYS;
			break;
		}
		cond_resched();
	}
	if (written)
		ret = written;
out:
	pogo_tty_write_unlock(tty);
	return ret;
}

static ssize_t pogo_tty_write(struct file *file, const u8 *buf, size_t count)
{
	struct tty_struct *tty = pogo_file_tty(file);
	struct tty_ldisc *ld;
	ssize_t ret;

	if (!tty || !tty->ops->write || tty_io_error(tty))
		return -EIO;
	ld = tty_ldisc_ref(tty);
	if (!ld)
		return -EIO;
	if (!ld->ops->write)
		ret = -EIO;
	else
		ret = pogo_do_tty_write(ld->ops->write, tty, file, buf, count);
	tty_ldisc_deref(ld);
	return ret;
}

static int pogo_enable_uart_tx(int enable)
{
	if (!pogo_client || !gpio_is_valid(pogo_client->tx_en_gpio))
		return -ENODEV;

	if (enable && !gpio_get_value(pogo_client->tx_en_gpio)) {
		gpio_set_value(pogo_client->tx_en_gpio, 1);
		udelay(450);
	} else if (!enable && gpio_get_value(pogo_client->tx_en_gpio)) {
		udelay(300);
		gpio_set_value(pogo_client->tx_en_gpio, 0);
	}
	return 0;
}

static int pogo_write_callback(void *param, int enable)
{
	if (enable != 0 && enable != 1)
		return -EINVAL;
	return pogo_enable_uart_tx(enable);
}

static int pogo_tty_write_packet(const u8 *buf, size_t count)
{
	ssize_t ret;

	if (!pogo_client || !pogo_client->file_client)
		return -ENODEV;
	ret = pogo_tty_write(pogo_client->file_client, buf, count);
	return ret < 0 ? ret : 0;
}

static int pogo_keyboard_write_locked(void *buf, int len)
{
	u8 packet[POGO_UART_BUFFER_SIZE] = { 0 };
	int packet_len = 0;
	int payload_len;
	int ret;
	int i;

	if (!pogo_client)
		return -ENODEV;
	memset(pogo_client->write_buf, 0, sizeof(pogo_client->write_buf));
	memset(pogo_client->write_check_buf, 0,
	       sizeof(pogo_client->write_check_buf));
	pogo_client->write_len = 0;
	pogo_client->read_len = 0;

	ret = pogo_package_data(buf, len, packet, &packet_len);
	if (ret)
		return ret;
	payload_len = packet_len - 15;
	if (payload_len <= 0 || payload_len > sizeof(pogo_client->write_buf))
		return -EINVAL;
	memcpy(pogo_client->write_buf, &packet[11], payload_len);

	pogo_client->read_flag = 1;
	for (i = 0; i < 3; i++) {
		ret = pogo_tty_write_packet(packet, packet_len);
		if (!ret)
			break;
	}
	if (i == 3) {
		pogo_client->read_flag = 0;
		return ret;
	}

	wait_event_interruptible_timeout(pogo_read_wait,
					 pogo_client->read_flag != 1, HZ / 20);
	if (pogo_client->read_flag == 1 || pogo_client->write_len != payload_len) {
		pogo_client->read_flag = 0;
		pogo_client->write_len = 0;
		return -ETIMEDOUT;
	}

	ret = 0;
	if (pogo_client->write_buf[0] != pogo_client->write_check_buf[0] ||
	    pogo_client->write_buf[payload_len - 2] !=
	    pogo_client->write_check_buf[payload_len - 2])
		ret = -EIO;
	pogo_client->write_len = 0;
	memset(pogo_client->write_check_buf, 0,
	       sizeof(pogo_client->write_check_buf));
	return ret;
}

static int pogo_keyboard_write(void *buf, int len)
{
	int ret;

	if (!pogo_client)
		return -ENODEV;
	mutex_lock(&pogo_client->transaction_lock);
	ret = pogo_keyboard_write_locked(buf, len);
	mutex_unlock(&pogo_client->transaction_lock);
	return ret;
}

static int pogo_keyboard_read_locked(void *buf, int *len)
{
	if (!buf || !len || *len <= 0)
		return -EINVAL;
	if (pogo_client->read_len <= 0)
		pogo_client->read_flag = 1;
	wait_event_interruptible_timeout(pogo_read_wait,
					 pogo_client->read_flag != 1 ||
					 pogo_client->read_len > 0, HZ / 10);
	if (pogo_client->read_len <= 0 ||
	    pogo_client->read_len > sizeof(pogo_client->read_buf)) {
		pogo_client->read_flag = 0;
		pogo_client->read_len = 0;
		return -ETIMEDOUT;
	}
	if (*len < pogo_client->read_len)
		return -EMSGSIZE;
	memcpy(buf, pogo_client->read_buf, pogo_client->read_len);
	*len = pogo_client->read_len;
	pogo_client->read_len = 0;
	memset(pogo_client->read_buf, 0, sizeof(pogo_client->read_buf));
	return 0;
}

static int pogo_keyboard_write_and_read(void *wbuf, int wlen,
					void *rbuf, int *rlen)
{
	int ret = -EIO;
	int i;

	if (!pogo_client)
		return -ENODEV;
	pm_stay_awake(&pogo_client->plat_dev->dev);
	mutex_lock(&pogo_client->transaction_lock);
	for (i = 0; i < 3; i++) {
		ret = pogo_keyboard_write_locked(wbuf, wlen);
		if (ret) {
			msleep(50);
			continue;
		}
		if (!rbuf)
			break;
		ret = pogo_keyboard_read_locked(rbuf, rlen);
		if (!ret)
			break;
	}
	mutex_unlock(&pogo_client->transaction_lock);
	pm_relax(&pogo_client->plat_dev->dev);
	return ret;
}

static int pogo_get_sn(void)
{
	u8 command[] = { POGO_CMD_USER_GENERAL, 0x04, 0x0b, 0x02, 0x02, 0x14 };
	u8 response[100];
	int response_len = sizeof(response);
	int ret;
	int i;

	for (i = 0; i < 3; i++) {
		response_len = sizeof(response);
		ret = pogo_keyboard_write_and_read(command, sizeof(command),
						   response, &response_len);
		if (!ret && response_len >= 3 && response[0] == POGO_CMD_USER_GENERAL_ACK &&
		    response[2] == 0x0b)
			return 0;
	}
	return ret;
}

static int pogo_get_version(void)
{
	u8 command[] = { POGO_CMD_USER_PASSTHROUGH, 0x03, 0x08, 0x01, 0x01 };
	u8 response[100];
	int response_len;
	int ret = -EIO;
	int i;

	if (!pogo_client->fw_supported)
		return 0;
	for (i = 0; i < 3; i++) {
		response_len = sizeof(response);
		ret = pogo_keyboard_write_and_read(command, sizeof(command),
						   response, &response_len);
		if (!ret && response_len >= 1 &&
		    response[0] == POGO_CMD_USER_PASSTHROUGH_ACK)
			return 0;
	}
	return ret;
}

static int pogo_set_touch_status(bool disabled)
{
	u8 command[] = { POGO_CMD_USER_GENERAL, 0x03, 0x11, 0x01,
			 disabled ? 0x01 : 0x00 };
	u8 expected[] = { POGO_CMD_USER_GENERAL_ACK, 0x03, 0x11, 0x01,
			  disabled ? 0x01 : 0x00 };
	u8 response[128];
	int response_len;
	int ret;
	int i;

	for (i = 0; i < 3; i++) {
		response_len = sizeof(response);
		ret = pogo_keyboard_write_and_read(command, sizeof(command),
						   response, &response_len);
		if (!ret && response_len >= sizeof(expected) &&
		    !memcmp(response, expected, sizeof(expected)))
			return 0;
	}
	return ret;
}

static int pogo_set_touch_gesture(bool enabled)
{
	u8 command[] = { POGO_CMD_USER_GENERAL, 0x03, 0x17, 0x01,
			 enabled ? 0x01 : 0x00 };
	u8 expected[] = { POGO_CMD_USER_GENERAL_ACK, 0x03, 0x17, 0x01,
			  enabled ? 0x01 : 0x00 };
	u8 response[128];
	int response_len;
	int ret;
	int i;

	for (i = 0; i < 3; i++) {
		response_len = sizeof(response);
		ret = pogo_keyboard_write_and_read(command, sizeof(command),
						   response, &response_len);
		if (!ret && response_len >= sizeof(expected) &&
		    !memcmp(response, expected, sizeof(expected)))
			return 0;
	}
	return ret;
}

static int pogo_get_charge_current(void)
{
	u8 command[] = { POGO_CMD_USER_GENERAL, 0x03, 0x09, 0x01, 0x01 };
	u8 expected[] = { POGO_CMD_USER_GENERAL_ACK, 0x06, 0x09, 0x04 };
	u8 response[128];
	int response_len;
	int ret;
	int i;

	for (i = 0; i < 3; i++) {
		response_len = sizeof(response);
		ret = pogo_keyboard_write_and_read(command, sizeof(command),
						   response, &response_len);
		if (!ret && response_len >= 8 &&
		    !memcmp(response, expected, sizeof(expected)))
			return ((u16)response[7] << 8) | response[6];
	}
	return -EIO;
}

static int pogo_set_lcd_state(bool on)
{
	u8 command[] = { POGO_CMD_USER_GENERAL, 0x03, 0x02, 0x01,
			 on ? 0x00 : 0x01 };
	u8 expected[] = { POGO_CMD_USER_GENERAL_ACK, 0x04, 0x02, 0x02,
			  on ? 0x00 : 0x01 };
	u8 response[128];
	int response_len;
	int ret;
	int i;

	for (i = 0; i < 3; i++) {
		response_len = sizeof(response);
		ret = pogo_keyboard_write_and_read(command, sizeof(command),
						   response, &response_len);
		if (!ret && response_len >= 6 &&
		    !memcmp(response, expected, sizeof(expected)) && response[5] == 1)
			return 0;
	}
	return ret;
}

static int pogo_set_led(u8 event)
{
	u8 command[] = { POGO_CMD_PARAM_SET, 0x06, 0x0d, 0x04,
			 0x00, 0x00, 0x00, 0x00 };

	if (pogo_client->status & POGO_STATUS_CAPSLOCK)
		command[4] = 1;
	if (pogo_client->status & POGO_STATUS_MUTE)
		command[6] = 1;
	if (pogo_client->status & POGO_STATUS_MIC_MUTE)
		command[7] = 1;
	if (event == POGO_EVENT_LCD_OFF || event == POGO_EVENT_PLUG_OUT)
		memset(&command[4], 0, 4);
	if (event == POGO_EVENT_CAPSLOCK_ON)
		command[4] = 1;
	if (event == POGO_EVENT_CAPSLOCK_OFF)
		command[4] = 0;
	if (event == POGO_EVENT_MUTE_ON)
		command[6] = 1;
	if (event == POGO_EVENT_MUTE_OFF)
		command[6] = 0;
	if (event == POGO_EVENT_MIC_MUTE_ON)
		command[7] = 1;
	if (event == POGO_EVENT_MIC_MUTE_OFF)
		command[7] = 0;

	usleep_range(15000, 16000);
	return pogo_keyboard_write(command, sizeof(command));
}

#define unk KEY_UNKNOWN
static const u8 pogo_keycode[256] = {
	  0,   0,   0,   0,  30,  48,  46,  32,  18,  33,  34,  35,  23,  36,  37,  38,
	 50,  49,  24,  25,  16,  19,  31,  20,  22,  47,  17,  45,  21,  44,   2,   3,
	  4,   5,   6,   7,   8,   9,  10,  11,  28,   1,  14,  15,  57,  12,  13,  26,
	 27,  43,  43,  39,  40,  41,  51,  52,  53,  58,  59,  60,  61,  62,  63,  64,
	 65,  66,  67,  68,  87,  88,  99,  70, 119, 110, 102, 104, 111, 107, 109, 106,
	105, 108, 103,  69,  98,  55,  74,  78,  96,  79,  80,  81,  75,  76,  77,  71,
	 72,  73,  82,  83,  86, 127, 116, 117, 183, 184, 185, 186, 187, 188, 189, 190,
	191, 192, 193, 194, 134, 138, 130, 132, 128, 129, 131, 137, 133, 135, 136, 113,
	115, 114, unk, unk, unk, 121, unk,  89,  93, 124,  92,  94,  95, unk, unk, unk,
	122, 123,  90,  91,  85, unk, unk, unk, unk, unk, unk, unk, 111, unk, unk, unk,
	unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk,
	unk, unk, unk, unk, unk, unk, 179, 180, unk, unk, unk, unk, unk, unk, unk, unk,
	unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk, unk,
	unk, unk, unk, unk, unk, unk, unk, unk, 111, unk, unk, unk, unk, unk, unk, unk,
	 29,  42,  56, 125,  97,  54, 100, 126, 164, 166, 165, 163, 161, 115, 114, 113,
	150, 158, 159, 128, 136, 177, 178, 176, 142, 152, 173, 140, unk, unk, unk, unk,
};

static const u16 pogo_media_keycode[][2] = {
	{ 0x070, KEY_BRIGHTNESSDOWN },
	{ 0x06f, KEY_BRIGHTNESSUP },
	{ 0x0e2, KEY_MUTE },
	{ 0x0ea, KEY_VOLUMEDOWN },
	{ 0x0e9, KEY_VOLUMEUP },
	{ 0x224, KEY_BACK },
	{ 0x38e, POGO_KEY_LOCKSCREEN },
	{ 0x390, POGO_KEY_SWITCHLANGUAGE },
	{ 0x391, POGO_KEY_MICDISABLE },
	{ 0x392, POGO_KEY_TOUCHPANELMUTE },
	{ 0x393, POGO_KEY_GLOBALSEARCH },
	{ 0x394, POGO_KEY_FULLSCREEN },
	{ 0x395, POGO_KEY_SPLITSCREEN },
	{ 0x397, POGO_KEY_SUPERINTCON },
	{ 0x398, POGO_KEY_CUSTOMERAPP1 },
	{ 0x399, POGO_KEY_CUSTOMERAPP2 },
	{ 0x0cd, KEY_PLAYPAUSE },
	{ 0x0b5, KEY_NEXTSONG },
	{ 0x0b6, KEY_PREVIOUSSONG },
	{ 0x244, KEY_APPSELECT },
};

static int pogo_media_code(u16 code)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(pogo_media_keycode); i++)
		if (pogo_media_keycode[i][0] == code)
			return pogo_media_keycode[i][1];
	return KEY_UNKNOWN;
}

static void pogo_led_report(unsigned int key)
{
	int value;

	if (key == KEY_MUTE) {
		pogo_client->status ^= POGO_STATUS_MUTE;
		value = !!(pogo_client->status & POGO_STATUS_MUTE);
		input_event(pogo_client->keyboard, EV_LED, LED_MUTE, value);
	} else if (key == POGO_KEY_MICDISABLE) {
		pogo_client->status ^= POGO_STATUS_MIC_MUTE;
		value = !!(pogo_client->status & POGO_STATUS_MIC_MUTE);
		input_event(pogo_client->keyboard, EV_LED, LED_MIC_MUTE, value);
	}
}

static int pogo_keyboard_event_handler(struct input_dev *dev,
				       unsigned int type, unsigned int code, int value)
{
	u8 event;

	if (type != EV_LED)
		return -EINVAL;
	switch (code) {
	case LED_CAPSL:
		event = value ? POGO_EVENT_CAPSLOCK_ON : POGO_EVENT_CAPSLOCK_OFF;
		if (value)
			pogo_client->status |= POGO_STATUS_CAPSLOCK;
		else
			pogo_client->status &= ~POGO_STATUS_CAPSLOCK;
		break;
	case LED_MUTE:
		event = value ? POGO_EVENT_MUTE_ON : POGO_EVENT_MUTE_OFF;
		if (value)
			pogo_client->status |= POGO_STATUS_MUTE;
		else
			pogo_client->status &= ~POGO_STATUS_MUTE;
		break;
	case LED_MIC_MUTE:
		event = value ? POGO_EVENT_MIC_MUTE_ON : POGO_EVENT_MIC_MUTE_OFF;
		if (value)
			pogo_client->status |= POGO_STATUS_MIC_MUTE;
		else
			pogo_client->status &= ~POGO_STATUS_MIC_MUTE;
		break;
	default:
		return -EINVAL;
	}
	if (pogo_client->status & POGO_STATUS_LCD_ON)
		pogo_event_send(event);
	return 0;
}

static const char *pogo_get_keyboard_name(bool ble)
{
	const char *property;
	const char **name;
	int count;
	int ret;

	if (!pogo_client->keyboard_brand)
		return NULL;
	if (ble) {
		property = "keyboard-ble-name-strings";
		name = &pogo_client->keyboard_ble_name;
	} else {
		property = "keyboard-name-strings";
		name = &pogo_client->keyboard_name;
	}
	count = of_property_count_strings(pogo_client->plat_dev->dev.of_node,
					  property);
	if (count <= 0 || pogo_client->keyboard_brand > count)
		return NULL;
	ret = of_property_read_string_index(pogo_client->plat_dev->dev.of_node,
					    property,
					    pogo_client->keyboard_brand - 1, name);
	return ret ? NULL : *name;
}

static int pogo_keyboard_input_init(void)
{
	struct input_dev *input;
	const char *name;
	int ret;
	int i;

	input = input_allocate_device();
	if (!input)
		return -ENOMEM;
	name = pogo_get_keyboard_name(false);
	input->name = name ? name : POGO_KEYBOARD_NAME;
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x22d9;
	input->id.product = pogo_client->product_id ? pogo_client->product_id : 0x3869;
	input->id.version = 0x0010;
	input->event = pogo_keyboard_event_handler;
	__set_bit(EV_KEY, input->evbit);
	__set_bit(EV_LED, input->evbit);
	__set_bit(LED_CAPSL, input->ledbit);
	__set_bit(KEY_TOUCHPAD_TOGGLE, input->keybit);
	for (i = 0; i < ARRAY_SIZE(pogo_keycode); i++)
		if (pogo_keycode[i] && pogo_keycode[i] != KEY_UNKNOWN)
			__set_bit(pogo_keycode[i], input->keybit);
	for (i = 0; i < ARRAY_SIZE(pogo_media_keycode); i++)
		__set_bit(pogo_media_keycode[i][1], input->keybit);
	ret = input_register_device(input);
	if (ret) {
		input_free_device(input);
		return ret;
	}
	pogo_client->keyboard = input;
	return 0;
}

static int pogo_touchpad_input_init(void)
{
	struct input_dev *input;
	int ret;

	input = input_allocate_device();
	if (!input)
		return -ENOMEM;
	input->name = POGO_TOUCHPAD_NAME;
	input->phys = POGO_TOUCHPAD_NAME "_phys";
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x22d9;
	input->id.product = pogo_client->product_id ? pogo_client->product_id : 0x3869;
	input->id.version = 0x0010;
	set_bit(EV_ABS, input->evbit);
	set_bit(EV_KEY, input->evbit);
	set_bit(ABS_X, input->absbit);
	set_bit(ABS_Y, input->absbit);
	set_bit(ABS_PRESSURE, input->absbit);
	set_bit(ABS_MT_TRACKING_ID, input->absbit);
	set_bit(ABS_MT_TOUCH_MAJOR, input->absbit);
	set_bit(ABS_MT_TOUCH_MINOR, input->absbit);
	set_bit(ABS_MT_POSITION_X, input->absbit);
	set_bit(ABS_MT_POSITION_Y, input->absbit);
	set_bit(BTN_TOUCH, input->keybit);
	set_bit(BTN_MOUSE, input->keybit);
	set_bit(BTN_RIGHT, input->keybit);
	set_bit(BTN_TOOL_FINGER, input->keybit);
	if (!pogo_client->touchpad_x_max)
		pogo_client->touchpad_x_max = POGO_DEFAULT_X_MAX;
	if (!pogo_client->touchpad_y_max)
		pogo_client->touchpad_y_max = POGO_DEFAULT_Y_MAX;
	input_set_abs_params(input, ABS_MT_POSITION_X, 0,
			     pogo_client->touchpad_x_max, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0,
			     pogo_client->touchpad_y_max, 0, 0);
	input_set_abs_params(input, ABS_X, 0, pogo_client->touchpad_x_max, 0, 0);
	input_set_abs_params(input, ABS_Y, 0, pogo_client->touchpad_y_max, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 100, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 100, 0, 0);
	input_abs_set_res(input, ABS_X, pogo_client->touchpad_x_max);
	input_abs_set_res(input, ABS_Y, pogo_client->touchpad_y_max);
	input_set_abs_params(input, ABS_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TRACKING_ID, 65535, 0, 0, 0);
	set_bit(INPUT_PROP_POINTER, input->propbit);
	set_bit(INPUT_PROP_BUTTONPAD, input->propbit);
	ret = input_mt_init_slots(input, POGO_TOUCH_FINGER_MAX, INPUT_MT_POINTER);
	if (ret)
		goto free_input;
	ret = input_register_device(input);
	if (ret)
		goto free_input;
	pogo_client->touchpad = input;
	return 0;
free_input:
	input_free_device(input);
	return ret;
}

static int pogo_wakeup_input_init(void)
{
	struct input_dev *input;
	int ret;

	input = input_allocate_device();
	if (!input)
		return -ENOMEM;
	input->name = POGO_WAKEUP_NAME;
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x8286;
	input->id.product = 0x8002;
	input->id.version = 0x0010;
	__set_bit(EV_KEY, input->evbit);
	__set_bit(KEY_POWER, input->keybit);
	__set_bit(POGO_KEY_KB_ENABLE, input->keybit);
	__set_bit(POGO_KEY_KB_DISABLE, input->keybit);
	ret = input_register_device(input);
	if (ret) {
		input_free_device(input);
		return ret;
	}
	pogo_client->wakeup = input;
	return 0;
}

static int pogo_input_connect(void)
{
	int ret;

	if (!pogo_client->keyboard) {
		ret = pogo_keyboard_input_init();
		if (ret)
			return ret;
	}
	if (pogo_client->touchpad_supported && !pogo_client->touchpad) {
		ret = pogo_touchpad_input_init();
		if (ret)
			return ret;
	}
	return 0;
}

static void pogo_input_disconnect(void)
{
	if (pogo_client->touchpad) {
		input_unregister_device(pogo_client->touchpad);
		pogo_client->touchpad = NULL;
	}
	if (pogo_client->keyboard) {
		input_unregister_device(pogo_client->keyboard);
		pogo_client->keyboard = NULL;
	}
}

static bool pogo_key_up(void)
{
	bool released = false;
	int i;

	if (!pogo_client->keyboard)
		return false;
	for (i = 0; i < 8; i++) {
		if ((pogo_client->old[0] & BIT(i)) && pogo_keycode[i + 224] &&
		    pogo_keycode[i + 224] != KEY_UNKNOWN) {
			input_report_key(pogo_client->keyboard,
					 pogo_keycode[i + 224], 0);
			released = true;
		}
	}
	for (i = 2; i < 8; i++) {
		u8 code = pogo_client->old[i];

		if (code > 3 && pogo_keycode[code] && pogo_keycode[code] != KEY_UNKNOWN) {
			input_report_key(pogo_client->keyboard, pogo_keycode[code], 0);
			released = true;
		}
	}
	for (i = 0; i < 2; i++) {
		u16 code = get_unaligned_le16(&pogo_client->mm_old[i * 2]);
		int key = pogo_media_code(code);

		if (code && key != KEY_UNKNOWN) {
			input_report_key(pogo_client->keyboard, key, 0);
			released = true;
		}
	}
	memset(pogo_client->old, 0, sizeof(pogo_client->old));
	memset(pogo_client->mm_old, 0, sizeof(pogo_client->mm_old));
	pogo_client->is_down = false;
	pogo_client->is_mmdown = false;
	if (released)
		input_sync(pogo_client->keyboard);
	return released;
}

static bool pogo_touch_up(void)
{
	int i;

	if (!pogo_client->touchpad)
		return false;
	if (!pogo_client->touch_down)
		return false;
	for (i = 0; i < POGO_TOUCH_FINGER_MAX; i++) {
		if (!(pogo_client->touch_down & BIT(i)))
			continue;
		input_mt_slot(pogo_client->touchpad, i);
		input_mt_report_slot_state(pogo_client->touchpad,
					   MT_TOOL_FINGER, false);
	}
	input_report_key(pogo_client->touchpad, BTN_TOOL_FINGER, 0);
	input_report_key(pogo_client->touchpad, BTN_TOUCH, 0);
	input_sync(pogo_client->touchpad);
	pogo_client->touch_down = 0;
	pogo_client->touch_temp = 0;
	return true;
}

static int pogo_keyboard_report(const u8 *buf, int len)
{
	int i;

	if (len < 9 || !pogo_client->keyboard)
		return -EINVAL;
	memcpy(pogo_client->new, &buf[1], 8);
	for (i = 0; i < 8; i++)
		input_report_key(pogo_client->keyboard, pogo_keycode[i + 224],
				 !!(pogo_client->new[0] & BIT(i)));
	for (i = 2; i < 8; i++) {
		u8 old = pogo_client->old[i];
		u8 new = pogo_client->new[i];

		if (old > 3 && !memchr(pogo_client->new + 2, old, 6) &&
		    pogo_keycode[old]) {
			input_report_key(pogo_client->keyboard, pogo_keycode[old], 0);
			pogo_client->is_down = false;
			pogo_led_report(pogo_keycode[old]);
		}
		if (new > 3 && !memchr(pogo_client->old + 2, new, 6) &&
		    pogo_keycode[new]) {
			input_report_key(pogo_client->keyboard, pogo_keycode[new], 1);
			pogo_client->is_down = true;
			pogo_client->down_code = pogo_keycode[new];
		}
	}
	input_sync(pogo_client->keyboard);
	memcpy(pogo_client->old, pogo_client->new, 8);
	return 0;
}

static bool pogo_media_present(const u8 *buf, u16 code)
{
	int i;

	for (i = 0; i < 2; i++)
		if (get_unaligned_le16(&buf[i * 2]) == code)
			return true;
	return false;
}

static int pogo_media_report(const u8 *buf, int len)
{
	int i;

	if (len < 5 || !pogo_client->keyboard)
		return -EINVAL;
	memcpy(pogo_client->mm_new, &buf[1], 4);
	for (i = 0; i < 2; i++) {
		u16 old = get_unaligned_le16(&pogo_client->mm_old[i * 2]);
		u16 new = get_unaligned_le16(&pogo_client->mm_new[i * 2]);
		int key;

		if (old && !pogo_media_present(pogo_client->mm_new, old)) {
			key = pogo_media_code(old);
			if (key != KEY_UNKNOWN) {
				input_report_key(pogo_client->keyboard, key, 0);
				pogo_client->is_mmdown = false;
				pogo_led_report(key);
			}
		}
		if (new && !pogo_media_present(pogo_client->mm_old, new)) {
			key = pogo_media_code(new);
			if (key != KEY_UNKNOWN) {
				input_report_key(pogo_client->keyboard, key, 1);
				pogo_client->is_mmdown = true;
				pogo_client->down_mmcode = key;
			}
		}
	}
	input_sync(pogo_client->keyboard);
	memcpy(pogo_client->mm_old, pogo_client->mm_new, 4);
	return 0;
}

static int pogo_touchpad_report(const u8 *buf, int len)
{
	const u8 *data;
	u8 fingers;
	u8 buttons;
	int i;
	int j;

	if (len < 2 || !pogo_client->touchpad)
		return -EINVAL;
	if (buf[0] > sizeof(pogo_client->touchpad_data) || buf[0] + 1 > len)
		return -EINVAL;
	len = buf[0];
	data = &buf[1];
	if (len < 1)
		return -EINVAL;
	fingers = data[len - 1];
	if (fingers > POGO_TOUCH_FINGER_MAX || len < fingers * 5 + 1)
		return -EINVAL;
	if (!memcmp(pogo_client->touchpad_data, data, len))
		return 0;
	memcpy(pogo_client->touchpad_data, data, len);
	buttons = data[len - 1];

	for (j = 0; j < fingers; j++) {
		int offset = j * 5;
		u8 id = (data[offset] >> 4) & 0x0f;
		bool down = (data[offset] >> 1) & 1;
		u16 x;
		u16 y;

		if (id >= POGO_TOUCH_FINGER_MAX)
			continue;
		x = get_unaligned_le16(&data[offset + 1]);
		y = get_unaligned_le16(&data[offset + 3]);
		input_mt_slot(pogo_client->touchpad, id);
		if (down) {
			input_mt_report_slot_state(pogo_client->touchpad,
						   MT_TOOL_FINGER, true);
			input_report_key(pogo_client->touchpad, BTN_TOOL_FINGER, 1);
			input_report_key(pogo_client->touchpad, BTN_TOUCH, 1);
			pogo_client->touch_down |= BIT(id);
			pogo_client->touch_temp |= BIT(id);
			input_report_abs(pogo_client->touchpad, ABS_MT_POSITION_X, x);
			input_report_abs(pogo_client->touchpad, ABS_MT_POSITION_Y, y);
		} else {
			input_mt_report_slot_state(pogo_client->touchpad,
						   MT_TOOL_FINGER, false);
			pogo_client->touch_down &= ~BIT(id);
			for (i = 0; i < POGO_TOUCH_FINGER_MAX; i++) {
				if (!(BIT(i) & (pogo_client->touch_down ^
						pogo_client->touch_temp)))
					continue;
				input_mt_slot(pogo_client->touchpad, i);
				input_mt_report_slot_state(pogo_client->touchpad,
							   MT_TOOL_FINGER, false);
			}
			if (!pogo_client->touch_down) {
				input_report_key(pogo_client->touchpad, BTN_TOOL_FINGER, 0);
				input_report_key(pogo_client->touchpad, BTN_TOUCH, 0);
				pogo_client->touch_down = 0;
				pogo_client->touch_temp = 0;
			}
		}
	}

	if ((buttons & BIT(0)) != pogo_client->touch_left) {
		pogo_client->touch_left = buttons & BIT(0);
		input_report_key(pogo_client->touchpad, BTN_MOUSE,
				 pogo_client->touch_left);
	}
	if (!!(buttons & BIT(1)) != pogo_client->touch_right) {
		pogo_client->touch_right = !!(buttons & BIT(1));
		input_report_key(pogo_client->touchpad, BTN_RIGHT,
				 pogo_client->touch_right);
	}
	input_sync(pogo_client->touchpad);
	return 0;
}

static void pogo_store_response(const u8 *buf, int len)
{
	if (!pogo_client || len <= 0 || len > POGO_UART_BUFFER_SIZE)
		return;
	if (buf[0] == pogo_client->write_buf[0]) {
		memcpy(pogo_client->write_check_buf, buf, len);
		pogo_client->write_len = len;
	} else if (buf[0] == pogo_client->write_buf[0] + 1) {
		memcpy(pogo_client->read_buf, buf, len);
		pogo_client->read_len = len;
	}
}

static void pogo_process_sync(const u8 *buf, int len)
{
	u8 subcmd = buf[2];
	bool connected = pogo_client->status & POGO_STATUS_CONNECTED;

	if (len < 5)
		return;
	if (!connected || (subcmd == 0x01 && connected)) {
		if (subcmd == 0x01 && buf[3] == 0x02 && len >= 11) {
			pogo_client->keyboard_brand = buf[4];
			memcpy(&pogo_client->mac_addr, &buf[5], 6);
			if (pogo_client->touchpad_supported && len >= 12)
				pogo_client->touchpad_disable_state = buf[11];
		} else if (subcmd == 0x05 && buf[3] == 0x02 && len >= 12) {
			pogo_client->keyboard_brand = buf[5];
			memcpy(&pogo_client->mac_addr, &buf[6], 6);
			if (pogo_client->touchpad_supported && len >= 13)
				pogo_client->touchpad_disable_state = buf[12];
		}
		pogo_client->status &= ~POGO_STATUS_CONNECTED;
		pogo_client->plug_in_count = 0;
		pogo_event_send(POGO_EVENT_PLUG_IN);
		return;
	}

	if (subcmd == 0x05 && buf[3] == 0x02) {
		if (pogo_client->touchpad_supported && len >= 13 &&
		    pogo_client->report_touch_status) {
			pogo_client->report_touch_status = false;
			pogo_client->touchpad_disable_state = buf[12];
			pogo_event_send(POGO_EVENT_REPORT_TOUCH_STATUS);
		}
		if ((buf[4] & BIT(0)) != !!(pogo_client->status & POGO_STATUS_CAPSLOCK)) {
			if (pogo_client->status & POGO_STATUS_LCD_ON)
				pogo_event_send((pogo_client->status & POGO_STATUS_CAPSLOCK) ?
							 POGO_EVENT_CAPSLOCK_ON :
							 POGO_EVENT_CAPSLOCK_OFF);
		}
		if (pogo_client->touchpad_supported)
			pogo_touch_up();
	}
	if (subcmd == 0x05 && !(pogo_client->status & POGO_STATUS_LCD_ON)) {
		if (++pogo_client->sync_lcd_state_count >= POGO_SYNC_LCD_STATE_MAX) {
			pogo_client->sync_lcd_state_count = 0;
			pogo_event_send(POGO_EVENT_LCD_OFF);
		}
	}
	if (subcmd == 0x07 && buf[3] == 0xe0) {
		pogo_client->nfc_status = 1;
		pogo_event_send(POGO_EVENT_REPORT_NFC);
	} else if (subcmd == 0x08 && buf[3] == 0xe1) {
		pogo_client->nfc_status = 0;
		pogo_event_send(POGO_EVENT_REPORT_NFC);
	}
}

static int pogo_process_payload(const u8 *buf, int len)
{
	u8 cmd;
	u8 data_len;

	if (!pogo_client || len < 4)
		return -EINVAL;
	cmd = buf[0];
	data_len = buf[1];
	if (len < data_len + 4)
		return -EINVAL;
	pogo_client->disconnect_count = 0;

	switch (cmd) {
	case POGO_CMD_KEY:
		return pogo_keyboard_report(&buf[1], data_len + 1);
	case POGO_CMD_MEDIA_KEY:
		return pogo_media_report(&buf[1], data_len + 1);
	case POGO_CMD_TOUCHPAD:
		return pogo_touchpad_report(&buf[1], data_len + 1);
	case POGO_CMD_SYNC_UPLOAD:
		if (data_len >= 2)
			pogo_process_sync(buf, len);
		return 0;
	case POGO_CMD_PARAM_SET_ACK:
	case POGO_CMD_OTA_ACK:
	case POGO_CMD_I2C_READ_ACK:
	case POGO_CMD_USER_GENERAL_ACK:
	case POGO_CMD_OTA:
	case POGO_CMD_PARAM_SET:
	case POGO_CMD_USER_GENERAL:
	case POGO_CMD_USER_PASSTHROUGH:
	case POGO_CMD_USER_PASSTHROUGH_ACK:
		if (pogo_client->read_flag == 1 &&
		    (cmd == pogo_client->write_buf[0] ||
		     cmd == pogo_client->write_buf[0] + 1)) {
			pogo_client->read_flag = 0;
			wake_up_interruptible(&pogo_read_wait);
		}
		if (cmd == POGO_CMD_USER_GENERAL_ACK && data_len >= 4 &&
		    buf[2] == 0x0e) {
			pogo_client->battery_level = buf[4];
		} else if (cmd == POGO_CMD_USER_GENERAL_ACK && data_len >= 2 &&
			   buf[2] == 0x0b) {
			u8 sn_len = min_t(u8, buf[3], POGO_DEFAULT_SN_LEN);

			if (data_len >= sn_len + 2) {
				memset(pogo_client->report_sn, 0,
				       sizeof(pogo_client->report_sn));
				memcpy(pogo_client->report_sn, &buf[4], sn_len);
				pogo_event_send(POGO_EVENT_REPORT_SN);
			}
		}
		if (pogo_client->fw_supported &&
		    cmd == POGO_CMD_USER_PASSTHROUGH_ACK && data_len >= 2 &&
		    buf[2] == 0x08 && buf[3] >= 13 && buf[3] <= POGO_KBVER_LEN_MAX &&
		    data_len >= buf[3] + 2) {
			pogo_client->kbver_len = buf[3] - 1;
			memset(pogo_client->report_kbver, 0,
			       sizeof(pogo_client->report_kbver));
			memcpy(pogo_client->report_kbver, &buf[4],
			       pogo_client->kbver_len);
			pogo_event_send(POGO_EVENT_REPORT_KBVER);
		}
		if (cmd == POGO_CMD_USER_GENERAL_ACK && data_len >= 2 &&
		    buf[2] == 0x10 && buf[3] <= POGO_KBLOG_LEN_MAX &&
		    data_len >= buf[3] + 2) {
			pogo_client->kblog_len = buf[3];
			memset(pogo_client->report_kblog, 0,
			       sizeof(pogo_client->report_kblog));
			memcpy(pogo_client->report_kblog, &buf[4],
			       pogo_client->kblog_len);
			pogo_event_send(POGO_EVENT_REPORT_KBLOG);
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static int pogo_receive(char *buf, int len)
{
	int ret = 0;
	int i;

	if (!pogo_client || !buf || len <= 0)
		return -EINVAL;
	for (i = 0; i < len; i++) {
		u8 data = buf[i];
		u8 payload[POGO_UART_BUFFER_SIZE];
		int payload_len;

		if (data == POGO_HEAD_SYNC) {
			pogo_client->head_sync_count++;
		} else if (data == POGO_FRAME_START || data == POGO_FRAME_REPEAT) {
			if (pogo_client->head_sync_count >= 4) {
				pogo_client->recv_len = 0;
				pogo_client->receiving = true;
			}
			pogo_client->head_sync_count = 0;
		} else {
			pogo_client->head_sync_count = 0;
		}
		if (!pogo_client->receiving)
			continue;
		if (pogo_client->recv_len >= sizeof(pogo_client->recv_buf)) {
			pogo_client->recv_len = 0;
			pogo_client->receiving = false;
			continue;
		}
		pogo_client->recv_buf[pogo_client->recv_len++] = data;
		if (pogo_client->recv_len < 3 ||
		    pogo_client->recv_buf[pogo_client->recv_len - 1] != POGO_TAIL_SYNC ||
		    pogo_client->recv_buf[pogo_client->recv_len - 2] != POGO_TAIL_SYNC ||
		    pogo_client->recv_buf[pogo_client->recv_len - 3] != POGO_FRAME_END)
			continue;

		pogo_client->receiving = false;
		if (!pogo_frame_valid(pogo_client->recv_buf, pogo_client->recv_len))
			goto reset_frame;
		payload_len = pogo_client->recv_len - 6;
		if (payload_len <= 0 || payload_len > sizeof(payload))
			goto reset_frame;
		memcpy(payload, &pogo_client->recv_buf[3], payload_len);
		pogo_store_response(payload, payload_len);
		ret = pogo_process_payload(payload, payload_len);
reset_frame:
		pogo_client->recv_len = 0;
	}
	return ret;
}

static void pogo_heartbeat_switch(bool start)
{
	if (!pogo_client)
		return;
	if (start) {
		pm_wakeup_event(&pogo_client->plat_dev->dev,
				POGO_HEARTBEAT_INTERVAL_MS + 20);
		hrtimer_start(&pogo_client->heartbeat_timer,
			      ms_to_ktime(POGO_HEARTBEAT_INTERVAL_MS),
			      HRTIMER_MODE_REL);
	} else {
		hrtimer_cancel(&pogo_client->heartbeat_timer);
	}
}

static void pogo_plug_switch(bool start)
{
	if (!pogo_client || pogo_client->plug_timer_used)
		return;
	if (start) {
		pogo_client->plug_timer_used = true;
		hrtimer_start(&pogo_client->plug_timer,
			      ms_to_ktime(POGO_PLUG_INTERVAL_MS), HRTIMER_MODE_REL);
	} else {
		hrtimer_cancel(&pogo_client->plug_timer);
	}
}

static void pogo_poweroff_switch(bool start)
{
	if (!pogo_client)
		return;
	if (start) {
		pm_wakeup_event(&pogo_client->plat_dev->dev,
				POGO_POWEROFF_INTERVAL_MS + 20);
		hrtimer_start(&pogo_client->poweroff_timer,
			      ms_to_ktime(POGO_POWEROFF_INTERVAL_MS),
			      HRTIMER_MODE_REL);
	} else {
		hrtimer_cancel(&pogo_client->poweroff_timer);
	}
}

static void pogo_plugin_check_switch(bool start)
{
	if (!pogo_client)
		return;
	if (start) {
		pm_wakeup_event(&pogo_client->plat_dev->dev, 40);
		hrtimer_start(&pogo_client->plugin_check_timer,
			      ms_to_ktime(POGO_PLUG_INTERVAL_MS), HRTIMER_MODE_REL);
	} else {
		hrtimer_cancel(&pogo_client->plugin_check_timer);
	}
}

static void pogo_event_send(u8 event)
{
	struct pogo_event_item item = { .event = event };
	unsigned long flags;

	if (!pogo_client)
		return;
	spin_lock_irqsave(&pogo_client->event_lock, flags);
	if (kfifo_avail(&pogo_client->event_fifo) >= sizeof(item)) {
		kfifo_in(&pogo_client->event_fifo, &item, sizeof(item));
		pogo_client->event_pending = 1;
		wake_up_interruptible(&pogo_event_wait);
	}
	spin_unlock_irqrestore(&pogo_client->event_lock, flags);
}

static void pogo_send_uevent(void)
{
	char status[32];
	char mac[32];
	char name[64];
	char sn[40];
	char *envp[5];
	const char *ble_name;

	if (!pogo_client->uevent_dev)
		return;
	snprintf(status, sizeof(status), "pogopin_status=%d",
		 !!(pogo_client->status & POGO_STATUS_CONNECTED));
	snprintf(mac, sizeof(mac), "mac_addr=%012llx", pogo_client->mac_addr);
	ble_name = pogo_get_keyboard_name(true);
	snprintf(name, sizeof(name), "keyboard_ble_name=%s",
		 ble_name ? ble_name : POGO_KEYBOARD_NAME);
	snprintf(sn, sizeof(sn), "report_sn=%s", pogo_client->report_sn);
	envp[0] = status;
	envp[1] = mac;
	envp[2] = name;
	envp[3] = sn;
	envp[4] = NULL;
	kobject_uevent_env(&pogo_client->uevent_dev->kobj, KOBJ_CHANGE, envp);
}

static void pogo_send_nfc_uevent(void)
{
	char status[32];
	char *envp[2];

	if (!pogo_client->nfc_dev)
		return;
	snprintf(status, sizeof(status), "nfc_sta=%d", pogo_client->nfc_status);
	envp[0] = status;
	envp[1] = NULL;
	kobject_uevent_env(&pogo_client->nfc_dev->kobj, KOBJ_CHANGE, envp);
}

static void pogo_power_enable(bool enable)
{
	int ret;

	if (pogo_client->vcc_from_regulator) {
		if (!pogo_client->vcc_reg)
			return;
		if (enable && !regulator_is_enabled(pogo_client->vcc_reg))
			ret = regulator_enable(pogo_client->vcc_reg);
		else if (!enable && regulator_is_enabled(pogo_client->vcc_reg))
			ret = regulator_disable(pogo_client->vcc_reg);
		else
			ret = 0;
		if (ret)
			dev_err(&pogo_client->plat_dev->dev,
				"failed to change keyboard regulator state: %d\n", ret);
		return;
	}
	ret = pinctrl_select_state(pogo_client->pinctrl,
				   enable ? pogo_client->power_enable :
				   pogo_client->power_disable);
	if (ret)
		dev_err(&pogo_client->plat_dev->dev,
			"failed to change keyboard power state: %d\n", ret);
}

static void pogo_event_process(u8 event)
{
	bool released;
	int ret = 0;

	switch (event) {
	case POGO_EVENT_PLUG_IN:
		if ((pogo_client->status & POGO_STATUS_CONNECTED) ||
		    !atomic_read(&pogo_client->vcc_on))
			break;
		pogo_client->status |= POGO_STATUS_CONNECTED;
		ret = pogo_input_connect();
		if (!ret) {
			pogo_key_up();
			if (pogo_client->touchpad_supported)
				pogo_touch_up();
		}
		pogo_get_sn();
		pogo_client->keypad_status = 1;
		pogo_heartbeat_switch(true);
		pogo_client->poweroff_check_count = 0;
		pogo_client->sync_lcd_state_count = 0;
		pogo_get_version();
		pogo_send_uevent();
		break;
	case POGO_EVENT_PLUG_OUT:
		if (!(pogo_client->status & POGO_STATUS_CONNECTED))
			break;
		pogo_enable_uart_tx(0);
		if (pogo_client->touchpad_supported)
			pogo_touch_up();
		released = pogo_key_up();
		if (released)
			usleep_range(10000, 11000);
		pogo_input_disconnect();
		pogo_client->status &= ~POGO_STATUS_CONNECTED;
		pogo_client->keypad_status = 0;
		pogo_send_uevent();
		break;
	case POGO_EVENT_LCD_ON:
		pogo_client->status |= POGO_STATUS_LCD_ON;
		if (pogo_client->touchpad_supported)
			pogo_client->report_touch_status = true;
		if (pogo_client->status & POGO_STATUS_CONNECTED)
			pogo_set_lcd_state(true);
		pogo_heartbeat_switch(true);
		pogo_key_up();
		if (pogo_client->touchpad_supported)
			pogo_touch_up();
		break;
	case POGO_EVENT_LCD_OFF:
		if (pogo_client->status & POGO_STATUS_CONNECTED) {
			pogo_set_lcd_state(false);
			pogo_heartbeat_switch(false);
		}
		pogo_client->status &= ~POGO_STATUS_LCD_ON;
		pogo_client->sync_lcd_state_count = 0;
		break;
	case POGO_EVENT_CAPSLOCK_ON:
	case POGO_EVENT_CAPSLOCK_OFF:
	case POGO_EVENT_MUTE_ON:
	case POGO_EVENT_MUTE_OFF:
	case POGO_EVENT_MIC_MUTE_ON:
	case POGO_EVENT_MIC_MUTE_OFF:
		if (pogo_client->status & POGO_STATUS_CONNECTED)
			pogo_set_led(event);
		break;
	case POGO_EVENT_RX_GPIO:
		enable_irq_wake(pogo_client->uart_wake_irq);
		break;
	case POGO_EVENT_RX_UART:
		disable_irq_wake(pogo_client->uart_wake_irq);
		break;
	case POGO_EVENT_POWER_ON:
		if (!atomic_read(&pogo_client->vcc_on))
			break;
		pogo_heartbeat_switch(true);
		pogo_power_enable(true);
		pogo_client->disconnect_count = 0;
		pogo_client->plug_in_count = 0;
		break;
	case POGO_EVENT_POWER_OFF:
		if (!atomic_read(&pogo_client->vcc_on)) {
			pogo_power_enable(false);
			if (pogo_client->status & POGO_STATUS_CONNECTED)
				pogo_event_send(POGO_EVENT_PLUG_OUT);
		}
		if (pogo_client->poweroff_check_count < POGO_POWEROFF_CHECK_MAX) {
			pogo_client->poweroff_disconnect_count = 0;
			pogo_client->poweroff_connect_count = 0;
			pogo_client->poweroff_check_count++;
			pogo_poweroff_switch(true);
		} else {
			enable_irq(pogo_client->uart_wake_irq);
		}
		break;
	case POGO_EVENT_REPORT_TOUCH_STATUS:
		if (pogo_client->keyboard) {
			input_report_key(pogo_client->keyboard, KEY_TOUCHPAD_TOGGLE, 1);
			input_sync(pogo_client->keyboard);
			usleep_range(10000, 11000);
			input_report_key(pogo_client->keyboard, KEY_TOUCHPAD_TOGGLE, 0);
			input_sync(pogo_client->keyboard);
		}
		break;
	case POGO_EVENT_REPORT_NFC:
		pogo_send_nfc_uevent();
		break;
	case POGO_EVENT_REPORT_SN:
	case POGO_EVENT_REPORT_KBVER:
	case POGO_EVENT_REPORT_KBLOG:
		break;
	default:
		break;
	}
}

static int pogo_event_thread(void *unused)
{
	while (!kthread_should_stop()) {
		struct pogo_event_item item;
		unsigned long flags;
		int ret;

		wait_event_interruptible(pogo_event_wait,
					 pogo_client->event_pending || kthread_should_stop());
		if (kthread_should_stop())
			break;
		for (;;) {
			spin_lock_irqsave(&pogo_client->event_lock, flags);
			ret = kfifo_out(&pogo_client->event_fifo, &item, sizeof(item));
			if (ret != sizeof(item))
				pogo_client->event_pending = 0;
			spin_unlock_irqrestore(&pogo_client->event_lock, flags);
			if (ret != sizeof(item))
				break;
			pogo_event_process(item.event);
		}
	}
	return 0;
}

static enum hrtimer_restart pogo_plug_timer(struct hrtimer *timer)
{
	if (!pogo_client->file_client)
		return HRTIMER_NORESTART;
	if (!gpio_get_value(pogo_client->uart_wake_gpio) &&
	    !atomic_read(&pogo_client->vcc_on)) {
		atomic_set(&pogo_client->vcc_on, 1);
		pogo_event_send(POGO_EVENT_POWER_ON);
		disable_irq_nosync(pogo_client->uart_wake_irq);
	}
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart pogo_heartbeat_timer(struct hrtimer *timer)
{
	if (pogo_client->disconnect_count >= POGO_DISCONNECT_MAX &&
	    pogo_client->plug_in_count >= POGO_PLUG_IN_DISCONNECT_MAX) {
		if ((pogo_client->status & POGO_STATUS_CONNECTED) ||
		    atomic_read(&pogo_client->vcc_on)) {
			atomic_set(&pogo_client->vcc_on, 0);
			pogo_event_send(POGO_EVENT_POWER_OFF);
		}
		pogo_client->disconnect_count = 0;
		pogo_client->plug_in_count = 0;
	} else {
		pogo_client->disconnect_count++;
		if ((pogo_client->status & POGO_STATUS_CONNECTED) ||
		    atomic_read(&pogo_client->vcc_on))
			pogo_heartbeat_switch(true);
	}
	if (pogo_client->plug_in_count <= POGO_PLUG_IN_DISCONNECT_MAX)
		pogo_client->plug_in_count++;
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart pogo_poweroff_timer(struct hrtimer *timer)
{
	if (!gpio_get_value(pogo_client->uart_wake_gpio)) {
		pogo_client->poweroff_disconnect_count = 0;
		pogo_client->poweroff_connect_count++;
	} else {
		pogo_client->poweroff_connect_count = 0;
		pogo_client->poweroff_disconnect_count++;
	}
	if (pogo_client->poweroff_disconnect_count >= POGO_POWEROFF_DISCONNECT_MAX) {
		enable_irq(pogo_client->uart_wake_irq);
		return HRTIMER_NORESTART;
	}
	if (pogo_client->poweroff_connect_count >= POGO_POWEROFF_CONNECT_MAX &&
	    !(pogo_client->status & POGO_STATUS_CONNECTED) &&
	    !atomic_read(&pogo_client->vcc_on)) {
		atomic_set(&pogo_client->vcc_on, 1);
		pogo_event_send(POGO_EVENT_POWER_ON);
		pm_wakeup_event(&pogo_client->plat_dev->dev, 2500);
		return HRTIMER_NORESTART;
	}
	pogo_poweroff_switch(true);
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart pogo_plugin_check_timer(struct hrtimer *timer)
{
	if (pogo_client->status & POGO_STATUS_CONNECTED)
		return HRTIMER_NORESTART;
	if (!gpio_get_value(pogo_client->uart_wake_gpio)) {
		pogo_client->check_disconnect_count = 0;
		pogo_client->check_connect_count++;
	} else {
		pogo_client->check_connect_count = 0;
		pogo_client->check_disconnect_count++;
	}
	if (pogo_client->check_disconnect_count >= POGO_PLUGIN_CHECK_MAX / 2) {
		enable_irq(pogo_client->uart_wake_irq);
		return HRTIMER_NORESTART;
	}
	if (pogo_client->check_connect_count >= POGO_PLUGIN_CHECK_MAX) {
		if (!(pogo_client->status & POGO_STATUS_CONNECTED) &&
		    !atomic_read(&pogo_client->vcc_on)) {
			atomic_set(&pogo_client->vcc_on, 1);
			pogo_event_send(POGO_EVENT_POWER_ON);
			pm_wakeup_event(&pogo_client->plat_dev->dev, 500);
		}
		return HRTIMER_NORESTART;
	}
	pogo_plugin_check_switch(true);
	return HRTIMER_NORESTART;
}

static irqreturn_t pogo_wake_irq(int irq, void *data)
{
	if (!(pogo_client->status & POGO_STATUS_CONNECTED) &&
	    !gpio_get_value(pogo_client->uart_wake_gpio)) {
		disable_irq_nosync(irq);
		pogo_client->check_disconnect_count = 0;
		pogo_client->check_connect_count = 0;
		pogo_plugin_check_switch(true);
	}
	return IRQ_HANDLED;
}

static struct file *pogo_port_to_file(struct uart_port *port)
{
	struct uart_state *state = port->state;
	struct tty_struct *tty = state->port.itty;
	struct tty_file_private *priv;
	struct file *file = NULL;

	if (!tty)
		return NULL;
	spin_lock(&tty->files_lock);
	list_for_each_entry(priv, &tty->tty_files, list) {
		if (priv && !strncmp(port->name, pogo_client->tty_name,
				     strlen(pogo_client->tty_name))) {
			file = priv->file;
			break;
		}
	}
	spin_unlock(&tty->files_lock);
	return file;
}

static int pogo_init_callback(void *port, int type)
{
	struct file *file;

	if (!port || !pogo_client)
		return -EINVAL;
	if (type == 1) {
		pogo_client->port = port;
		file = pogo_port_to_file(pogo_client->port);
		if (!pogo_client->file_client && file) {
			pogo_client->file_client = file;
			pogo_plug_switch(true);
		}
	} else if (type == 0) {
		pogo_client->file_client = NULL;
		pogo_client->port = NULL;
	} else {
		return -EINVAL;
	}
	return 0;
}

static bool pogo_is_supported(struct uart_port *port)
{
	if (!port || !pogo_client || !pogo_client->tty_name)
		return false;
	return !strncmp(port->name, pogo_client->tty_name,
			strlen(pogo_client->tty_name));
}

static int pogo_uart_remove(struct platform_device *device);
static int pogo_uart_suspend(struct platform_device *device)
{
	return 0;
}

static int pogo_uart_resume(struct platform_device *device)
{
	return 0;
}

static void pogo_register_callback(void)
{
	struct pogo_keyboard_operations *ops = get_pogo_keyboard_operations();

	if (!ops || ops->init)
		return;
	ops->init = pogo_init_callback;
	ops->write = pogo_write_callback;
	ops->recv = pogo_receive;
	ops->resume = pogo_uart_resume;
	ops->suspend = pogo_uart_suspend;
	ops->remove = pogo_uart_remove;
	ops->check = pogo_is_supported;
}

static void pogo_unregister_callback(void)
{
	struct pogo_keyboard_operations *ops = get_pogo_keyboard_operations();

	if (!ops || ops->init != pogo_init_callback)
		return;
	ops->init = NULL;
	ops->write = NULL;
	ops->recv = NULL;
	ops->resume = NULL;
	ops->suspend = NULL;
	ops->remove = NULL;
	ops->check = NULL;
}

static ssize_t pogo_proc_string_read(struct file *file, char __user *user_buf,
				     size_t count, loff_t *ppos, const char *string)
{
	return simple_read_from_buffer(user_buf, count, ppos, string, strlen(string));
}

static ssize_t pogo_tty_name_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	if (!pogo_client || !pogo_client->tty_name)
		return 0;
	return pogo_proc_string_read(file, buf, count, ppos, pogo_client->tty_name);
}

static const struct proc_ops pogo_tty_name_ops = {
	.proc_read = pogo_tty_name_read,
	.proc_open = simple_open,
	.proc_lseek = default_llseek,
};

static ssize_t pogo_crc_read(struct file *file, char __user *buf,
			     size_t count, loff_t *ppos)
{
	char value[8];

	if (!pogo_client)
		return 0;
	snprintf(value, sizeof(value), "%u", pogo_client->crc_init);
	return pogo_proc_string_read(file, buf, count, ppos, value);
}

static const struct proc_ops pogo_crc_ops = {
	.proc_read = pogo_crc_read,
	.proc_open = simple_open,
	.proc_lseek = default_llseek,
};

static ssize_t pogo_touch_state_read(struct file *file, char __user *buf,
				     size_t count, loff_t *ppos)
{
	char value[8];

	if (!pogo_client)
		return 0;
	snprintf(value, sizeof(value), "%u", pogo_client->touchpad_disable_state);
	return pogo_proc_string_read(file, buf, count, ppos, value);
}

static const struct proc_ops pogo_touch_state_ops = {
	.proc_read = pogo_touch_state_read,
	.proc_open = simple_open,
	.proc_lseek = default_llseek,
};

static ssize_t pogo_bool_proc_write(const char __user *buf, size_t count,
				    int (*set)(bool))
{
	char data[2] = { 0 };

	if (count > sizeof(data))
		return -EINVAL;
	if (copy_from_user(data, buf, count))
		return -EFAULT;
	return set(data[0] != '0') ? -EIO : count;
}

static ssize_t pogo_touch_disable_write(struct file *file, const char __user *buf,
					size_t count, loff_t *ppos)
{
	if (!pogo_client)
		return -ENODEV;
	return pogo_bool_proc_write(buf, count, pogo_set_touch_status);
}

static const struct proc_ops pogo_touch_disable_ops = {
	.proc_read = pogo_touch_state_read,
	.proc_write = pogo_touch_disable_write,
	.proc_lseek = default_llseek,
};

static ssize_t pogo_touch_gesture_read(struct file *file, char __user *buf,
				       size_t count, loff_t *ppos)
{
	char value[8];

	if (!pogo_client)
		return 0;
	snprintf(value, sizeof(value), "%u", pogo_client->touchpad_gesture_state);
	return pogo_proc_string_read(file, buf, count, ppos, value);
}

static ssize_t pogo_touch_gesture_write(struct file *file, const char __user *buf,
					size_t count, loff_t *ppos)
{
	char data[2] = { 0 };
	bool enabled;

	if (!pogo_client)
		return -ENODEV;
	if (count > sizeof(data))
		return -EINVAL;
	if (copy_from_user(data, buf, count))
		return -EFAULT;
	enabled = data[0] != '0';
	if (pogo_set_touch_gesture(enabled))
		return -EIO;
	pogo_client->touchpad_gesture_state = enabled;
	return count;
}

static const struct proc_ops pogo_touch_gesture_ops = {
	.proc_read = pogo_touch_gesture_read,
	.proc_write = pogo_touch_gesture_write,
	.proc_lseek = default_llseek,
};

static ssize_t pogo_battery_level_read(struct file *file, char __user *buf,
				       size_t count, loff_t *ppos)
{
	char value[8];

	if (!pogo_client || !(pogo_client->status & POGO_STATUS_CONNECTED))
		return 0;
	snprintf(value, sizeof(value), "%u", pogo_client->battery_level);
	return pogo_proc_string_read(file, buf, count, ppos, value);
}

static const struct proc_ops pogo_battery_level_ops = {
	.proc_read = pogo_battery_level_read,
	.proc_open = simple_open,
	.proc_lseek = default_llseek,
};

static ssize_t pogo_charge_current_read(struct file *file, char __user *buf,
					size_t count, loff_t *ppos)
{
	char value[16];
	int charge_current = 0;

	if (pogo_client && (pogo_client->status & POGO_STATUS_CONNECTED))
		charge_current = pogo_get_charge_current();
	snprintf(value, sizeof(value), "%d", charge_current);
	return pogo_proc_string_read(file, buf, count, ppos, value);
}

static const struct proc_ops pogo_charge_current_ops = {
	.proc_read = pogo_charge_current_read,
	.proc_open = simple_open,
	.proc_lseek = default_llseek,
};

static ssize_t pogo_keypad_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	char value[8];

	if (!pogo_client)
		return 0;
	snprintf(value, sizeof(value), "%u", pogo_client->keypad_status);
	return pogo_proc_string_read(file, buf, count, ppos, value);
}

static ssize_t pogo_keypad_write(struct file *file, const char __user *buf,
				 size_t count, loff_t *ppos)
{
	char data[2] = { 0 };

	if (count > sizeof(data))
		return -EINVAL;
	if (copy_from_user(data, buf, count))
		return -EFAULT;
	if (pogo_client && data[0] == '1')
		pogo_send_uevent();
	return count;
}

static const struct proc_ops pogo_keypad_ops = {
	.proc_read = pogo_keypad_read,
	.proc_write = pogo_keypad_write,
	.proc_lseek = default_llseek,
};

static int pogo_proc_init(void)
{
	struct proc_dir_entry *dir;
	struct proc_dir_entry *entry;

	dir = proc_mkdir("pogopin", NULL);
	if (!dir)
		return -ENOMEM;
	pogo_client->proc_dir = dir;
	entry = proc_create("tty_name", 0444, dir, &pogo_tty_name_ops);
	if (!entry)
		return -ENOMEM;
	if (pogo_client->crc_from_dts &&
	    !proc_create("crc_ibm_init_val", 0444, dir, &pogo_crc_ops))
		return -ENOMEM;
	if (pogo_client->touchpad_supported) {
		if (!proc_create("kbd_touch_status", 0444, dir, &pogo_touch_state_ops) ||
		    !proc_create("kbd_touch_disable", 0664, dir, &pogo_touch_disable_ops) ||
		    !proc_create("kbd_touch_gesture", 0664, dir, &pogo_touch_gesture_ops))
			return -ENOMEM;
	}
	if (pogo_client->battery_supported) {
		if (!proc_create("kbd_battery_power_level", 0444, dir,
				 &pogo_battery_level_ops) ||
		    !proc_create("kbd_battery_charge_current", 0444, dir,
				 &pogo_charge_current_ops))
			return -ENOMEM;
	}
	if (!proc_create("kbd_keypad_status", 0664, dir, &pogo_keypad_ops))
		return -ENOMEM;
	return 0;
}

static int pogo_uevent_init(void)
{
	int ret;

	pogo_client->uevent_class = class_create("pogopin");
	if (IS_ERR(pogo_client->uevent_class))
		return PTR_ERR(pogo_client->uevent_class);
	ret = alloc_chrdev_region(&pogo_client->uevent_devt, 0, 1, "keyboard");
	if (ret)
		goto destroy_class;
	pogo_client->uevent_dev = device_create(pogo_client->uevent_class, NULL,
						 pogo_client->uevent_devt, NULL,
						 "%s", POGO_KEYBOARD_NAME);
	if (IS_ERR(pogo_client->uevent_dev)) {
		ret = PTR_ERR(pogo_client->uevent_dev);
		pogo_client->uevent_dev = NULL;
		goto unregister_chrdev;
	}
	return 0;
unregister_chrdev:
	unregister_chrdev_region(pogo_client->uevent_devt, 1);
destroy_class:
	class_destroy(pogo_client->uevent_class);
	pogo_client->uevent_class = NULL;
	return ret;
}

static void pogo_uevent_exit(void)
{
	if (pogo_client->uevent_dev)
		device_destroy(pogo_client->uevent_class, pogo_client->uevent_devt);
	if (pogo_client->uevent_devt)
		unregister_chrdev_region(pogo_client->uevent_devt, 1);
	if (pogo_client->uevent_class)
		class_destroy(pogo_client->uevent_class);
	pogo_client->uevent_dev = NULL;
	pogo_client->uevent_class = NULL;
	pogo_client->uevent_devt = 0;
}

static int pogo_nfc_uevent_init(void)
{
	int ret;

	pogo_client->nfc_class = class_create("pogopin_nfc");
	if (IS_ERR(pogo_client->nfc_class))
		return PTR_ERR(pogo_client->nfc_class);
	ret = alloc_chrdev_region(&pogo_client->nfc_devt, 0, 1, "keyboard_nfc");
	if (ret)
		goto destroy_class;
	pogo_client->nfc_dev = device_create(pogo_client->nfc_class, NULL,
					      pogo_client->nfc_devt, NULL,
					      "%s", POGO_NFC_NAME);
	if (IS_ERR(pogo_client->nfc_dev)) {
		ret = PTR_ERR(pogo_client->nfc_dev);
		pogo_client->nfc_dev = NULL;
		goto unregister_chrdev;
	}
	return 0;
unregister_chrdev:
	unregister_chrdev_region(pogo_client->nfc_devt, 1);
destroy_class:
	class_destroy(pogo_client->nfc_class);
	pogo_client->nfc_class = NULL;
	return ret;
}

static void pogo_nfc_uevent_exit(void)
{
	if (pogo_client->nfc_dev)
		device_destroy(pogo_client->nfc_class, pogo_client->nfc_devt);
	if (pogo_client->nfc_devt)
		unregister_chrdev_region(pogo_client->nfc_devt, 1);
	if (pogo_client->nfc_class)
		class_destroy(pogo_client->nfc_class);
	pogo_client->nfc_dev = NULL;
	pogo_client->nfc_class = NULL;
	pogo_client->nfc_devt = 0;
}

static int pogo_get_dts_info(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	u32 value;
	int ret;

	ret = of_property_read_string(node, "tty-name-string", &pogo_client->tty_name);
	if (ret)
		return ret;
	if (of_property_present(node, "touchpad-xy-max")) {
		pogo_client->touchpad_supported = true;
		ret = of_property_read_u32_index(node, "touchpad-xy-max", 0,
						 &pogo_client->touchpad_x_max);
		if (ret)
			return ret;
		ret = of_property_read_u32_index(node, "touchpad-xy-max", 1,
						 &pogo_client->touchpad_y_max);
		if (ret)
			return ret;
	}
	pogo_client->battery_supported = of_property_read_bool(node,
							 "pogopin-battery-support");
	if (!of_property_read_u32(node, "id-product", &value))
		pogo_client->product_id = value;
	if (!of_property_read_u32(node, "crc-ibm-init-val", &value)) {
		pogo_client->crc_init = value;
		pogo_client->crc_from_dts = true;
	}
	pogo_client->fw_supported = of_property_read_bool(node,
						    "pogopin-kb-fw-support");

	pogo_client->pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(pogo_client->pinctrl))
		return PTR_ERR(pogo_client->pinctrl);
	pogo_client->uart_rx_set = pinctrl_lookup_state(pogo_client->pinctrl,
							 "uart_rx_set");
	if (IS_ERR(pogo_client->uart_rx_set))
		return PTR_ERR(pogo_client->uart_rx_set);
	pogo_client->uart_rx_clear = pinctrl_lookup_state(pogo_client->pinctrl,
							   "uart_rx_clear");
	if (IS_ERR(pogo_client->uart_rx_clear))
		return PTR_ERR(pogo_client->uart_rx_clear);
	ret = pinctrl_select_state(pogo_client->pinctrl, pogo_client->uart_rx_set);
	if (ret)
		return ret;
	pogo_client->uart_wake_gpio_pin = pinctrl_lookup_state(pogo_client->pinctrl,
								"uart_wake_gpio");
	if (IS_ERR(pogo_client->uart_wake_gpio_pin))
		return PTR_ERR(pogo_client->uart_wake_gpio_pin);
	ret = pinctrl_select_state(pogo_client->pinctrl,
				   pogo_client->uart_wake_gpio_pin);
	if (ret)
		return ret;

	pogo_client->uart_wake_gpio = of_get_named_gpio(node, "uart-wake-gpio", 0);
	if (!gpio_is_valid(pogo_client->uart_wake_gpio))
		return -EINVAL;
	ret = devm_gpio_request_one(&pdev->dev, pogo_client->uart_wake_gpio,
				    GPIOF_IN, "uart_wake_gpio");
	if (ret)
		return ret;
	pogo_client->uart_wake_irq = gpio_to_irq(pogo_client->uart_wake_gpio);
	if (pogo_client->uart_wake_irq < 0)
		return pogo_client->uart_wake_irq;
	device_init_wakeup(&pdev->dev, true);
	ret = dev_pm_set_wake_irq(&pdev->dev, pogo_client->uart_wake_irq);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(&pdev->dev, pogo_client->uart_wake_irq,
					NULL, pogo_wake_irq,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"keyboard_wake_irq", NULL);
	if (ret)
		return ret;

	pogo_client->tx_en_gpio = of_get_named_gpio(node, "uart-tx-en-gpio", 0);
	if (!gpio_is_valid(pogo_client->tx_en_gpio))
		return -EINVAL;
	ret = devm_gpio_request_one(&pdev->dev, pogo_client->tx_en_gpio,
				    GPIOF_OUT_INIT_LOW, "uart_tx_enable");
	if (ret)
		return ret;

	if (of_property_present(node, "pogopin-power-supply")) {
		pogo_client->vcc_from_regulator = true;
		pogo_client->vcc_reg = devm_regulator_get(&pdev->dev, "pogopin-power");
		if (IS_ERR(pogo_client->vcc_reg))
			return PTR_ERR(pogo_client->vcc_reg);
	} else {
		pogo_client->power_enable = pinctrl_lookup_state(pogo_client->pinctrl,
								  "pogo_power_enable");
		if (IS_ERR(pogo_client->power_enable))
			return PTR_ERR(pogo_client->power_enable);
		pogo_client->power_disable = pinctrl_lookup_state(pogo_client->pinctrl,
								   "pogo_power_disable");
		if (IS_ERR(pogo_client->power_disable))
			return PTR_ERR(pogo_client->power_disable);
		ret = pinctrl_select_state(pogo_client->pinctrl,
					   pogo_client->power_disable);
		if (ret)
			return ret;
	}
	return 0;
}

static void pogo_timers_init(void)
{
	pogo_client->status |= POGO_STATUS_LCD_ON;
	atomic_set(&pogo_client->vcc_on, 0);
	hrtimer_setup(&pogo_client->plug_timer, pogo_plug_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	hrtimer_setup(&pogo_client->heartbeat_timer, pogo_heartbeat_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	hrtimer_setup(&pogo_client->poweroff_timer, pogo_poweroff_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	hrtimer_setup(&pogo_client->plugin_check_timer, pogo_plugin_check_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
}

static int pogo_keyboard_probe(struct platform_device *pdev)
{
	int ret;

	pogo_client = devm_kzalloc(&pdev->dev, sizeof(*pogo_client), GFP_KERNEL);
	if (!pogo_client)
		return -ENOMEM;
	pogo_client->plat_dev = pdev;
	platform_set_drvdata(pdev, pogo_client);
	mutex_init(&pogo_client->transaction_lock);
	spin_lock_init(&pogo_client->event_lock);
	ret = kfifo_alloc(&pogo_client->event_fifo,
			  sizeof(struct pogo_event_item) * POGO_EVENT_MAX, GFP_KERNEL);
	if (ret)
		goto clear_client;
	pogo_timers_init();
	pogo_client->task = kthread_run(pogo_event_thread, NULL, "pogo_keyboard_task");
	if (IS_ERR(pogo_client->task)) {
		ret = PTR_ERR(pogo_client->task);
		pogo_client->task = NULL;
		goto free_fifo;
	}
	ret = pogo_get_dts_info(pdev);
	if (ret)
		goto stop_thread;
	ret = pogo_wakeup_input_init();
	if (ret)
		goto stop_thread;
	ret = pogo_uevent_init();
	if (ret)
		goto unregister_wakeup;
	ret = pogo_nfc_uevent_init();
	if (ret)
		goto uevent_exit;
	ret = pogo_proc_init();
	if (ret)
		goto nfc_exit;
	pogo_register_callback();
	dev_info(&pdev->dev, "OnePlus pogo keyboard registered\n");
	return 0;

nfc_exit:
	if (pogo_client->proc_dir)
		remove_proc_subtree("pogopin", NULL);
	pogo_nfc_uevent_exit();
uevent_exit:
	pogo_uevent_exit();
unregister_wakeup:
	input_unregister_device(pogo_client->wakeup);
	pogo_client->wakeup = NULL;
stop_thread:
	if (pogo_client->task)
		kthread_stop(pogo_client->task);
	hrtimer_cancel(&pogo_client->plug_timer);
	hrtimer_cancel(&pogo_client->heartbeat_timer);
	hrtimer_cancel(&pogo_client->poweroff_timer);
	hrtimer_cancel(&pogo_client->plugin_check_timer);
free_fifo:
	kfifo_free(&pogo_client->event_fifo);
clear_client:
	pogo_client = NULL;
	return ret;
}

static void pogo_keyboard_cleanup(struct platform_device *pdev)
{
	if (!pogo_client)
		return;
	pogo_unregister_callback();
	hrtimer_cancel(&pogo_client->plug_timer);
	hrtimer_cancel(&pogo_client->heartbeat_timer);
	hrtimer_cancel(&pogo_client->poweroff_timer);
	hrtimer_cancel(&pogo_client->plugin_check_timer);
	if (pogo_client->task)
		kthread_stop(pogo_client->task);
	if (pogo_client->proc_dir)
		remove_proc_subtree("pogopin", NULL);
	pogo_nfc_uevent_exit();
	pogo_uevent_exit();
	pogo_input_disconnect();
	if (pogo_client->wakeup)
		input_unregister_device(pogo_client->wakeup);
	kfifo_free(&pogo_client->event_fifo);
	dev_pm_clear_wake_irq(&pdev->dev);
	device_init_wakeup(&pdev->dev, false);
	pogo_client = NULL;
}

static int pogo_uart_remove(struct platform_device *device)
{
	pogo_keyboard_cleanup(device);
	return 0;
}

static void pogo_keyboard_remove(struct platform_device *pdev)
{
	pogo_keyboard_cleanup(pdev);
}

static void pogo_keyboard_shutdown(struct platform_device *pdev)
{
	if (!pogo_client)
		return;
	hrtimer_cancel(&pogo_client->plug_timer);
	hrtimer_cancel(&pogo_client->heartbeat_timer);
	hrtimer_cancel(&pogo_client->poweroff_timer);
	hrtimer_cancel(&pogo_client->plugin_check_timer);
}

static const struct of_device_id pogo_keyboard_of_match[] = {
	{ .compatible = POGO_KEYBOARD_COMPATIBLE },
	{ }
};
MODULE_DEVICE_TABLE(of, pogo_keyboard_of_match);

static struct platform_driver pogo_keyboard_driver = {
	.probe = pogo_keyboard_probe,
	.remove = pogo_keyboard_remove,
	.shutdown = pogo_keyboard_shutdown,
	.driver = {
		.name = POGO_KEYBOARD_COMPATIBLE,
		.of_match_table = pogo_keyboard_of_match,
	},
};
module_platform_driver(pogo_keyboard_driver);

MODULE_AUTHOR("OnePlus");
MODULE_DESCRIPTION("OnePlus pogo-pin keyboard and touchpad driver");
MODULE_LICENSE("GPL");
