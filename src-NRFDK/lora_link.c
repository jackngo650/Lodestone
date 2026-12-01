/*
 * lora_link.c - LoRa radio (SX1262 / LLCC68) over SPI
 *
 * lora_link_send() sends one TEL packet, then listens for the Heltec's
 * "OK <seq> <rssi> <snr>" reply. Acks for earlier packets (late replies)
 * are counted and do not end the wait.
 *
 * Devicetree name used: alias lora0 (and node label lora0 for the self-test).
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/printk.h>
#include <stdlib.h>
#include <string.h>

#include "lora_link.h"
#include "config.h"

#if USE_LORA

/* ======================== Radio settings ==================================
 * These MUST match the Heltec exactly (frequency, bandwidth, SF, CR,
 * preamble, private sync word). SF12 needs an SX1262 - an LLCC68 stops at SF9.
 */
static struct lora_modem_config cfg = {
	.frequency = 915000000,   /* 915 MHz, US ISM band   */
	.bandwidth = BW_125_KHZ,
	.datarate = SF_12,
	.preamble_len = 8,
	.coding_rate = CR_4_5,
	.iq_inverted = false,
	.public_network = false,  /* private sync word = RadioLib 0x12 on the Heltec */
	.tx_power = 12,           /* dBm. Use 4 if the module is not on 3.3 V */
	.tx = true,
};

static const struct device *const lora = DEVICE_DT_GET(DT_ALIAS(lora0));

static struct link_stats stats;

/* Switch the radio between transmit (true) and receive (false) settings. */
static int set_mode(bool tx)
{
	cfg.tx = tx;
	return lora_config(lora, &cfg);
}

/* Parse "OK <seq> <rssi> <snr>". Returns true if it matches. */
static bool parse_ok(const char *s, long *seq, long *rssi, long *snr)
{
	char *end;

	if (strncmp(s, "OK ", 3) != 0) {
		return false;
	}
	s += 3;
	*seq = strtol(s, &end, 10);
	if (end == s) {
		return false;
	}
	s = end;
	*rssi = strtol(s, &end, 10);
	if (end == s) {
		return false;
	}
	s = end;
	*snr = strtol(s, &end, 10);
	return end != s;
}

int lora_link_init(void)
{
	if (!device_is_ready(lora)) {
		printk("LoRa radio not ready - check wiring, power and BUSY/NRESET\n");
		return -ENODEV;
	}
	lora_link_selftest("start-up");
	return 0;
}

struct link_stats lora_link_stats(void)
{
	return stats;
}

struct link_info lora_link_send(uint32_t seq, const char *msg, int len)
{
	static bool tested;              /* self-test only after the first failure */
	struct link_info l = { .result = LINK_NO_ACK };
	uint8_t rx[64];
	int ret;

	/* ---- send ---- */
	ret = set_mode(true);
	if (ret == 0) {
		ret = lora_send(lora, (uint8_t *)msg, len);   /* blocks until sent */
	}
	if (ret < 0) {
		l.result = LINK_SEND_FAIL;
		if (!tested) {
			tested = true;
			lora_link_selftest("after failed send");
		}
		return l;
	}
	stats.sent++;

	/* ---- wait for the reply ---- */
	int64_t deadline = k_uptime_get() + ACK_TIMEOUT_MS;

	while (l.result != LINK_OK) {
		int64_t left = deadline - k_uptime_get();
		int16_t n_rssi = 0;
		int8_t n_snr = 0;
		long a_seq, h_rssi, h_snr;

		if (left <= 0) {
			break;                           /* window closed */
		}
		ret = set_mode(false);
		if (ret == 0) {
			ret = lora_recv(lora, rx, sizeof(rx) - 1, K_MSEC(left), &n_rssi, &n_snr);
		}
		if (ret < 0) {
			break;                           /* timed out */
		}
		rx[ret] = '\0';

		if (parse_ok((char *)rx, &a_seq, &h_rssi, &h_snr)) {
			if (a_seq == (long)seq) {
				/* the ack we were waiting for */
				l.result = LINK_OK;
				l.h_rssi = h_rssi;
				l.h_snr = h_snr;
				l.n_rssi = n_rssi;
				l.n_snr = n_snr;
				stats.acked++;
			} else {
				/* an ack for an older packet: count it, keep listening */
				l.late_acks++;
				l.late_seq = a_seq;
				stats.late++;
			}
		} else {
			/* not an ack at all: keep the text for the log */
			l.result = LINK_BAD_ACK;
			l.n_rssi = n_rssi;
			l.n_snr = n_snr;
			strncpy(l.raw, (char *)rx, sizeof(l.raw) - 1);
		}
	}
	return l;
}

/* ========================= Radio self-test ================================
 * Talks to the radio chip directly over SPI (bypassing the LoRa driver) and
 * reports whether it answers, a register with a known value, and its errors.
 */

static const struct spi_dt_spec radio_spi =
	SPI_DT_SPEC_GET(DT_NODELABEL(lora0), SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER);
static const struct gpio_dt_spec radio_busy =
	GPIO_DT_SPEC_GET(DT_NODELABEL(lora0), busy_gpios);

/* Wait up to 200 ms for BUSY to go low (the radio only accepts commands then). */
static bool radio_wait_busy(void)
{
	for (int i = 0; i < 200; i++) {
		if (gpio_pin_get_dt(&radio_busy) == 0) {
			return true;
		}
		k_msleep(1);
	}
	return false;
}

/* One SPI command: send tx, receive the same number of bytes into rx. */
static int radio_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
	struct spi_buf txb = { .buf = (void *)tx, .len = len };
	struct spi_buf rxb = { .buf = rx, .len = len };
	struct spi_buf_set txs = { .buffers = &txb, .count = 1 };
	struct spi_buf_set rxs = { .buffers = &rxb, .count = 1 };

	if (!radio_wait_busy()) {
		return -EBUSY;
	}
	return spi_transceive_dt(&radio_spi, &txs, &rxs);
}

void lora_link_selftest(const char *when)
{
	static const char *const modes[] = { "?", "?", "STBY_RC", "STBY_XOSC", "FS", "RX", "TX", "?" };
	uint8_t tx[6] = { 0 }, rx[6] = { 0 };
	int ret;

	printk("\n--- Radio self-test (%s) ---\n", when);

	if (!spi_is_ready_dt(&radio_spi) || !gpio_is_ready_dt(&radio_busy)) {
		printk(" SPI bus or BUSY pin not ready\n");
		return;
	}
	printk(" BUSY pin    : %s\n", gpio_pin_get_dt(&radio_busy) ? "HIGH" : "low");

	/* 1. Wake the radio: a command sent while it sleeps only wakes it up. */
	tx[0] = 0xC0;                                   /* GetStatus */
	radio_xfer(tx, rx, 2);
	k_msleep(5);

	/* 2. GetStatus */
	memset(tx, 0, sizeof(tx));
	tx[0] = 0xC0;
	ret = radio_xfer(tx, rx, 2);
	if (ret == -EBUSY) {
		printk(" BUSY stayed HIGH for 200 ms -> check BUSY and NRST wires, and 3.3 V on VCC\n");
		return;
	}
	if (ret) {
		printk(" SPI error %d\n", ret);
		return;
	}
	uint8_t st = rx[1];

	printk(" Status byte : 0x%02X  (mode %s)\n", st, modes[(st >> 4) & 7]);

	/* 3. Read the LoRa sync word registers 0x0740-0x0741 */
	memset(tx, 0, sizeof(tx));
	tx[0] = 0x1D;                                   /* ReadRegister */
	tx[1] = 0x07;
	tx[2] = 0x40;
	radio_xfer(tx, rx, 6);
	uint16_t sync = (uint16_t)((rx[4] << 8) | rx[5]);

	printk(" Sync word   : 0x%04X  (expect 0x1424)\n", sync);

	/* 4. GetDeviceErrors */
	memset(tx, 0, sizeof(tx));
	tx[0] = 0x17;
	radio_xfer(tx, rx, 4);
	uint16_t err = (uint16_t)((rx[2] << 8) | rx[3]);

	printk(" Error flags : 0x%04X\n", err);

	/* Verdict */
	if ((st == 0x00 || st == 0xFF) && (sync == 0x0000 || sync == 0xFFFF)) {
		printk(" >> NO REPLY over SPI: check MISO, SCK, MOSI, NSS wires, 3.3 V and GND\n");
		return;
	}
	if (sync == 0x1424 || sync == 0x3444) {
		printk(" >> SPI wiring OK - the radio is answering\n");
	} else {
		printk(" >> GARBLED reply: check MOSI/MISO aren't swapped, loose jumpers,\n"
		       "    or lower spi-max-frequency in the overlay\n");
	}
	if (err & 0x0020) {
		printk(" >> XOSC_START error: crystal/TCXO didn't start -> enable the\n"
		       "    dio3-tcxo-voltage lines in the overlay\n");
	}
	if (err & 0x0040) {
		printk(" >> PLL_LOCK error: can't lock on frequency -> usually the TCXO\n"
		       "    lines are needed, or the module is a 433 MHz version\n");
	}
	if (err & 0x001F) {
		printk(" >> CALIBRATION error: usually the TCXO lines are needed, or low supply voltage\n");
	}
	if (err & 0x0100) {
		printk(" >> PA_RAMP error: supply drops when transmitting -> check 3.3 V,\n"
		       "    the capacitor, or lower .tx_power\n");
	}
	if (err == 0 && (sync == 0x1424 || sync == 0x3444)) {
		printk(" >> No errors reported by the radio\n");
	}
}

#else /* USE_LORA == 0: radio switched off in config.h */

/* Nothing is sent. Every packet is reported as LINK_OFF. */
int lora_link_init(void)
{
	printk("LoRa: switched off (USE_LORA 0 in config.h) - nothing will be sent\n");
	return 0;
}

struct link_info lora_link_send(uint32_t seq, const char *msg, int len)
{
	struct link_info l = { .result = LINK_OFF };

	ARG_UNUSED(seq);
	ARG_UNUSED(msg);
	ARG_UNUSED(len);
	return l;
}

struct link_stats lora_link_stats(void)
{
	struct link_stats s = { 0 };

	return s;
}

void lora_link_selftest(const char *when)
{
	ARG_UNUSED(when);
}

#endif /* USE_LORA */
