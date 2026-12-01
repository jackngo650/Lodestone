/*
 * imu.c - BNO085 / BNO055 orientation sensor over I2C
 *
 * A thread starts automatically at boot. It resets the sensor, detects which
 * one is fitted, then keeps reading orientation in the background.
 *
 * Devicetree names used: alias imu-i2c (I2C bus), node labels imu_int and imu_rst.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "imu.h"
#include "config.h"

#if USE_IMU

/* ============================== Settings ================================== */

/* 1 = also print the orientation 5 times a second (to check it follows motion). */
#define IMU_PRINT_LIVE 0

/* A reading older than this is reported as stale. */
#define IMU_STALE_MS 1000

/*
 * Heading correction. Use the four-direction test (point the board's forward
 * edge N, E, S, W and note the yaw each time) to choose these:
 *   readings 0, 90, 180, 270  -> leave both at 0
 *   readings 180, 270, 0, 90  -> HEADING_OFFSET 180   (the opposite edge is forward)
 *   readings 0, 270, 180, 90  -> HEADING_REVERSE 1    (counts the wrong way round)
 *   readings 180, 90, 0, 270  -> both of the above
 */
#define HEADING_REVERSE 0
#define HEADING_OFFSET  0

/* ============================== Hardware ================================== */

static const struct device *const i2c = DEVICE_DT_GET(DT_ALIAS(imu_i2c));
static const struct gpio_dt_spec imu_int = GPIO_DT_SPEC_GET(DT_NODELABEL(imu_int), gpios);
static const struct gpio_dt_spec imu_rst = GPIO_DT_SPEC_GET(DT_NODELABEL(imu_rst), gpios);

/* ========================= Shared latest reading ========================== */

static struct imu_data imu_latest;   /* written by the IMU thread, read by imu_get() */
static K_MUTEX_DEFINE(imu_lock);
static uint16_t imu_addr;            /* I2C address of the sensor that was found */

#define RAD2DEG 57.2957795f

static void imu_store(float yaw, float pitch, float roll, int acc)
{
	k_mutex_lock(&imu_lock, K_FOREVER);
	imu_latest.yaw10 = (int)lroundf(yaw * 10.0f);
	imu_latest.pitch10 = (int)lroundf(pitch * 10.0f);
	imu_latest.roll10 = (int)lroundf(roll * 10.0f);
	imu_latest.accuracy = acc;
	imu_latest.valid = true;
	imu_latest.updates++;
	imu_latest.last_ms = k_uptime_get();
	k_mutex_unlock(&imu_lock);
}

struct imu_data imu_get(void)
{
	struct imu_data d;

	k_mutex_lock(&imu_lock, K_FOREVER);
	d = imu_latest;
	k_mutex_unlock(&imu_lock);
	d.snap_ms = k_uptime_get();      /* age is measured from when the copy was taken */
	return d;
}

bool imu_is_stale(const struct imu_data *d)
{
	return !d->valid || d->snap_ms - d->last_ms > IMU_STALE_MS;
}

#if IMU_PRINT_LIVE
static void imu_print_live(void)
{
	static int64_t last;
	struct imu_data d = imu_get();

	if (k_uptime_get() - last >= 200) {
		last = k_uptime_get();
		printk("  [IMU live] yaw %d.%d  pitch %d.%d  roll %d.%d  cal %d  reports %u\n",
		       d.yaw10 / 10, abs(d.yaw10 % 10), d.pitch10 / 10, abs(d.pitch10 % 10),
		       d.roll10 / 10, abs(d.roll10 % 10), d.accuracy, d.updates);
	}
}
#endif

/* Pulse the reset pin so the sensor starts from a known state. */
static void imu_hw_reset(void)
{
	gpio_pin_set_dt(&imu_rst, 1);   /* active low: pulls RST low */
	k_msleep(15);
	gpio_pin_set_dt(&imu_rst, 0);
}

/* ================= BNO085 (SH-2 sensor hub, SHTP packets) ================= */

#define SHTP_CH_CONTROL   2      /* channel for commands                      */
#define SHTP_CH_REPORTS   3      /* channel the sensor reports arrive on      */
#define SH2_SET_FEATURE   0xFD   /* command: send report X every N us         */
#define SH2_BASE_TS       0xFB   /* timestamp record that precedes reports    */
#define SH2_ROTATION_VEC  0x05   /* report: rotation vector (fused orientation) */

static uint8_t shtp_seq[6];      /* sequence counter per channel */
static uint8_t shtp_buf[512];    /* receive buffer for one packet */

/* Send one SHTP packet: 4-byte header (length, channel, sequence) + payload. */
static int shtp_send(uint8_t chan, const uint8_t *data, uint16_t len)
{
	uint8_t pkt[32];
	uint16_t total = len + 4;

	if (total > sizeof(pkt)) {
		return -EINVAL;
	}
	sys_put_le16(total, pkt);
	pkt[2] = chan;
	pkt[3] = shtp_seq[chan]++;
	memcpy(&pkt[4], data, len);
	return i2c_write(i2c, pkt, total, imu_addr);
}

/* Read one SHTP packet into shtp_buf. Returns payload length (> 0),
 * 0 if nothing was waiting / packet discarded, or a negative I2C error. */
static int shtp_receive(uint8_t *chan)
{
	uint8_t hdr[4];
	int ret = i2c_read(i2c, hdr, sizeof(hdr), imu_addr);   /* header first */

	if (ret) {
		return ret;
	}

	uint16_t len = sys_get_le16(hdr) & 0x7FFF;

	if (len <= 4 || len == 0x7FFF) {
		return 0;
	}

	uint16_t first = MIN(len, sizeof(shtp_buf));

	ret = i2c_read(i2c, shtp_buf, first, imu_addr);         /* then the whole packet */
	if (ret) {
		return ret;
	}

	if (len > sizeof(shtp_buf)) {
		/* Too big to use (e.g. the start-up advertisement): drain the rest.
		 * Each continuation read starts with its own 4-byte header. */
		int remaining = len - first;

		while (remaining > 0) {
			uint16_t chunk = MIN(remaining + 4, (int)sizeof(shtp_buf));

			if (i2c_read(i2c, shtp_buf, chunk, imu_addr)) {
				break;
			}
			remaining -= chunk - 4;
		}
		return 0;
	}

	*chan = shtp_buf[2];
	return first - 4;
}

/* Decode a sensor-report payload (timestamps are skipped). */
static void bno085_parse(const uint8_t *c, int n)
{
	int i = 0;

	while (i < n) {
		if (c[i] == SH2_BASE_TS) {
			i += 5;
			continue;
		}
		if (c[i] == SH2_ROTATION_VEC && i + 14 <= n) {
			int acc = c[i + 2] & 0x03;

			/* Quaternion in Q14 fixed point -> float */
			float x = (int16_t)sys_get_le16(&c[i + 4]) / 16384.0f;
			float y = (int16_t)sys_get_le16(&c[i + 6]) / 16384.0f;
			float z = (int16_t)sys_get_le16(&c[i + 8]) / 16384.0f;
			float w = (int16_t)sys_get_le16(&c[i + 10]) / 16384.0f;

			/* Quaternion -> roll, pitch, yaw */
			float sinp = 2.0f * (w * y - z * x);

			sinp = CLAMP(sinp, -1.0f, 1.0f);

			float roll = atan2f(2.0f * (w * x + y * z),
					    1.0f - 2.0f * (x * x + y * y)) * RAD2DEG;
			float pitch = asinf(sinp) * RAD2DEG;
			float yaw = atan2f(2.0f * (w * z + x * y),
					   1.0f - 2.0f * (y * y + z * z)) * RAD2DEG;

			/* Heading correction, then wrap into 0..360 */
#if HEADING_REVERSE
			yaw = -yaw;
#endif
			yaw = fmodf(yaw + HEADING_OFFSET, 360.0f);
			if (yaw < 0) {
				yaw += 360.0f;
			}

			imu_store(yaw, pitch, roll, acc);
			i += 14;
			continue;
		}
		break;   /* a report we did not ask for - ignore the rest */
	}
}

static void bno085_run(void)
{
	uint8_t chan;
	int64_t end = k_uptime_get() + 1000;

	/* Throw away the start-up messages for one second. */
	while (k_uptime_get() < end) {
		if (shtp_receive(&chan) <= 0) {
			k_msleep(10);
		}
	}

	/* Ask for rotation vectors every 50,000 us (20 Hz). */
	uint8_t cmd[17] = { 0 };

	cmd[0] = SH2_SET_FEATURE;
	cmd[1] = SH2_ROTATION_VEC;
	sys_put_le32(50000, &cmd[5]);

	if (shtp_send(SHTP_CH_CONTROL, cmd, sizeof(cmd))) {
		printk("IMU: failed to enable rotation vector\n");
		return;
	}

	int64_t enabled_at = k_uptime_get();
	uint32_t i2c_errors = 0;

	while (1) {
		/* Every 10 ms, read until the sensor has nothing left. */
		int n;

		while ((n = shtp_receive(&chan)) != 0) {
			if (n < 0) {
				if (++i2c_errors % 50 == 1) {
					printk("IMU: I2C read error %d (%u so far)\n", n, i2c_errors);
				}
				break;
			}
			if (chan == SHTP_CH_REPORTS) {
				bno085_parse(&shtp_buf[4], n);
			}
		}

		/* Watchdog: if the sensor reset itself it forgets the request. */
		struct imu_data d = imu_get();
		int64_t last = d.valid ? MAX(d.last_ms, enabled_at) : enabled_at;

		if (k_uptime_get() - last > 1000) {
			printk("IMU: no reports for 1 s - re-enabling rotation vector\n");
			shtp_send(SHTP_CH_CONTROL, cmd, sizeof(cmd));
			enabled_at = k_uptime_get();
		}

#if IMU_PRINT_LIVE
		imu_print_live();
#endif
		k_msleep(10);
	}
}

/* ===================== BNO055 (register-based sensor) ===================== */

#define BNO055_CHIP_ID     0x00
#define BNO055_EULER_H     0x1A
#define BNO055_CALIB_STAT  0x35
#define BNO055_OPR_MODE    0x3D
#define BNO055_PWR_MODE    0x3E
#define BNO055_PAGE_ID     0x07
#define BNO055_MODE_CONFIG 0x00
#define BNO055_MODE_NDOF   0x0C

static void bno055_run(void)
{
	i2c_reg_write_byte(i2c, imu_addr, BNO055_OPR_MODE, BNO055_MODE_CONFIG);
	k_msleep(25);
	i2c_reg_write_byte(i2c, imu_addr, BNO055_PAGE_ID, 0);
	i2c_reg_write_byte(i2c, imu_addr, BNO055_PWR_MODE, 0x00);   /* normal power */
	k_msleep(10);
	i2c_reg_write_byte(i2c, imu_addr, BNO055_OPR_MODE, BNO055_MODE_NDOF);
	k_msleep(25);

	while (1) {
		uint8_t e[6], cal;

		if (i2c_burst_read(i2c, imu_addr, BNO055_EULER_H, e, sizeof(e)) == 0 &&
		    i2c_reg_read_byte(i2c, imu_addr, BNO055_CALIB_STAT, &cal) == 0) {
			/* 16 counts per degree. Order: heading, roll, pitch */
			float heading = (int16_t)sys_get_le16(&e[0]) / 16.0f;
			float roll = (int16_t)sys_get_le16(&e[2]) / 16.0f;
			float pitch = (int16_t)sys_get_le16(&e[4]) / 16.0f;

			imu_store(heading, pitch, roll, (cal >> 6) & 0x03);
		}
		k_msleep(100);
	}
}

/* =============================== Thread =================================== */

static void imu_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	if (!device_is_ready(i2c) || !gpio_is_ready_dt(&imu_int) ||
	    !gpio_is_ready_dt(&imu_rst)) {
		printk("IMU: I2C or GPIO not ready\n");
		return;
	}

	gpio_pin_configure_dt(&imu_rst, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&imu_int, GPIO_INPUT);

	imu_hw_reset();
	k_msleep(800);   /* give the sensor time to boot */

	static const uint16_t bno085_addrs[] = { 0x4A, 0x4B };
	static const uint16_t bno055_addrs[] = { 0x28, 0x29 };
	uint8_t hdr[4], id;

	for (size_t i = 0; i < ARRAY_SIZE(bno085_addrs); i++) {
		if (i2c_read(i2c, hdr, sizeof(hdr), bno085_addrs[i]) == 0) {
			imu_addr = bno085_addrs[i];
			printk("IMU: BNO085 found at 0x%02X\n", imu_addr);
			bno085_run();
			return;
		}
	}

	for (size_t i = 0; i < ARRAY_SIZE(bno055_addrs); i++) {
		if (i2c_reg_read_byte(i2c, bno055_addrs[i], BNO055_CHIP_ID, &id) == 0 &&
		    id == 0xA0) {
			imu_addr = bno055_addrs[i];
			printk("IMU: BNO055 found at 0x%02X\n", imu_addr);
			bno055_run();
			return;
		}
	}

	printk("IMU: none found (tried 0x4A, 0x4B, 0x28, 0x29) - check SDA/SCL/power\n");
}

/* Start automatically at boot: 3 KB stack, priority 7. */
K_THREAD_DEFINE(imu_tid, 3072, imu_thread, NULL, NULL, NULL, 7, 0, 0);

#else /* USE_IMU == 0: IMU switched off in config.h */

/* No thread, no I2C. Readings are always "no data". */
struct imu_data imu_get(void)
{
	struct imu_data d = { 0 };

	d.snap_ms = k_uptime_get();
	return d;
}

bool imu_is_stale(const struct imu_data *d)
{
	ARG_UNUSED(d);
	return true;
}

#endif /* USE_IMU */
