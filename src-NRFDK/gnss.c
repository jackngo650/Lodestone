/*
 * gnss.c - GNSS module, NMEA sentences over UART (9600 baud)
 *
 * The UART interrupt collects characters into whole lines and passes them to
 * a thread through a queue. The thread parses the $xxGGA sentences and keeps
 * the latest position.
 *
 * Devicetree name used: alias gnss-uart.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "gnss.h"
#include "config.h"

#if USE_GNSS

/* 1 = print every NMEA sentence from the module (to see satellites in view). */
#define GNSS_ECHO 0

static const struct device *const gnss_uart = DEVICE_DT_GET(DT_ALIAS(gnss_uart));

#define NMEA_MAX_LEN 100

struct nmea_line {
	char text[NMEA_MAX_LEN];
};

/* Up to 8 complete lines waiting between the interrupt and the thread. */
K_MSGQ_DEFINE(nmea_q, sizeof(struct nmea_line), 8, 4);

static struct gnss_data gnss_latest;
static K_MUTEX_DEFINE(gnss_lock);

/* UART interrupt: build lines, hand each complete one to the thread. */
static void gnss_isr(const struct device *dev, void *user_data)
{
	static struct nmea_line line;
	static size_t idx;
	uint8_t c;

	ARG_UNUSED(user_data);

	if (!uart_irq_update(dev)) {
		return;
	}
	while (uart_irq_rx_ready(dev) && uart_fifo_read(dev, &c, 1) == 1) {
		if (c == '$') {
			idx = 0;                       /* start of a sentence */
		}
		if (c == '\n') {
			line.text[idx] = '\0';
			if (idx > 6) {
				k_msgq_put(&nmea_q, &line, K_NO_WAIT);   /* drop if full */
			}
			idx = 0;
		} else if (c != '\r' && idx < NMEA_MAX_LEN - 1) {
			line.text[idx++] = c;
		}
	}
}

static int hexval(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'A' && c <= 'F') {
		return c - 'A' + 10;
	}
	if (c >= 'a' && c <= 'f') {
		return c - 'a' + 10;
	}
	return -1;
}

/* XOR of every character between '$' and '*' must equal the hex after '*'. */
static bool nmea_checksum_ok(const char *s)
{
	uint8_t sum = 0;

	if (*s != '$') {
		return false;
	}
	for (s++; *s && *s != '*'; s++) {
		sum ^= (uint8_t)*s;
	}
	if (*s != '*' || hexval(s[1]) < 0 || hexval(s[2]) < 0) {
		return false;
	}
	return sum == (uint8_t)((hexval(s[1]) << 4) | hexval(s[2]));
}

/* Split a sentence into comma-separated fields, in place. Returns the count. */
static int nmea_split(char *s, char **fields, int max)
{
	int n = 0;
	char *star = strchr(s, '*');

	if (star) {
		*star = '\0';
	}
	fields[n++] = s;
	for (; *s && n < max; s++) {
		if (*s == ',') {
			*s = '\0';
			fields[n++] = s + 1;
		}
	}
	return n;
}

/* "ddmm.mmmm" / "dddmm.mmmm" + hemisphere -> millionths of a degree */
static bool nmea_coord(const char *val, const char *hemi, int deg_digits, int32_t *out)
{
	if (strlen(val) < (size_t)deg_digits + 2 || !hemi[0]) {
		return false;
	}

	char deg_str[4] = { 0 };

	memcpy(deg_str, val, deg_digits);

	double deg = atoi(deg_str);
	double min = strtod(val + deg_digits, NULL);
	double v = deg + min / 60.0;

	if (hemi[0] == 'S' || hemi[0] == 'W') {
		v = -v;
	}
	*out = (int32_t)llround(v * 1e6);
	return true;
}

/* $xxGGA,time,lat,N,lon,E,fix,sats,hdop,alt,M,... */
static void gnss_parse_gga(char *s)
{
	char *f[16];
	int n = nmea_split(s, f, ARRAY_SIZE(f));

	if (n < 10) {
		return;
	}

	struct gnss_data d;

	k_mutex_lock(&gnss_lock, K_FOREVER);
	d = gnss_latest;                  /* keep the last good position if no fix now */
	k_mutex_unlock(&gnss_lock);

	d.fix = atoi(f[6]);
	d.sats = atoi(f[7]);
	d.last_ms = k_uptime_get();

	if (d.fix > 0) {
		int32_t lat, lon;

		if (nmea_coord(f[2], f[3], 2, &lat) && nmea_coord(f[4], f[5], 3, &lon)) {
			d.lat_e6 = lat;
			d.lon_e6 = lon;
		}
		d.alt_m = (int32_t)lround(strtod(f[9], NULL));
	}

	k_mutex_lock(&gnss_lock, K_FOREVER);
	gnss_latest = d;
	k_mutex_unlock(&gnss_lock);
}

struct gnss_data gnss_get(void)
{
	struct gnss_data d;

	k_mutex_lock(&gnss_lock, K_FOREVER);
	d = gnss_latest;
	k_mutex_unlock(&gnss_lock);

	/* No sentences for 5 s: module missing or not talking */
	if (d.last_ms == 0 || k_uptime_get() - d.last_ms > 5000) {
		d.fix = -1;
		d.sats = 0;
	}
	return d;
}

static void gnss_thread(void *a, void *b, void *c)
{
	struct nmea_line line;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	if (!device_is_ready(gnss_uart)) {
		printk("GNSS: UART not ready\n");
		return;
	}

	uart_irq_callback_user_data_set(gnss_uart, gnss_isr, NULL);
	uart_irq_rx_enable(gnss_uart);

	while (1) {
		k_msgq_get(&nmea_q, &line, K_FOREVER);
#if GNSS_ECHO
		printk("%s\n", line.text);
#endif
		/* GGA from any constellation ($GPGGA, $GNGGA ...) with a good checksum */
		if (strlen(line.text) > 6 && strncmp(&line.text[3], "GGA", 3) == 0 &&
		    nmea_checksum_ok(line.text)) {
			gnss_parse_gga(line.text);
		}
	}
}

/* Start automatically at boot: 2 KB stack, priority 8. */
K_THREAD_DEFINE(gnss_tid, 2048, gnss_thread, NULL, NULL, NULL, 8, 0, 0);

#else /* USE_GNSS == 0: GNSS switched off in config.h */

/* No thread, no UART. Always "no data" (fix -1). */
struct gnss_data gnss_get(void)
{
	struct gnss_data d = { 0 };

	d.fix = -1;
	return d;
}

#endif /* USE_GNSS */
