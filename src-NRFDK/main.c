/*
 * main.c - nRF54L15 DK telemetry node: main loop and serial report
 *
 * Every SEND_PERIOD_MS:
 *   1. Takes the latest IMU and GNSS readings (imu.c, gnss.c run in the background)
 *   2. Sends "TEL <seq> <yaw> <pitch> <roll> <acc> <lat> <lon> <alt> <sats> <fix>"
 *      over LoRa and waits for the Heltec's ack (lora_link.c)
 *   3. Prints a readable report, or one CSV line with OUTPUT_CSV 1
 *
 * Modules on/off and the hardcoded location are set in config.h.
 *
 * TEL fields: yaw/pitch/roll in tenths of a degree, acc = IMU calibration 0-3
 * (-1 = no IMU or stale), lat/lon in millionths of a degree, alt in metres,
 * sats = satellites used, fix = 0 none / 1 GPS / 2 DGPS ... / 7 hardcoded location
 * (-1 = no GNSS data).
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <stdlib.h>

#include "config.h"
#include "imu.h"
#include "gnss.h"
#include "lora_link.h"

#define SEND_PERIOD_MS  2500   /* pause between one report and the next send */

/* 0 = readable report per packet, 1 = one CSV line per packet (spreadsheet).
 * CSV columns: seq, result, yaw, pitch, roll, acc, lat, lon, alt, sats, fix,
 *              h_rssi, h_snr, n_rssi, n_snr, sent, acked, pct */
#define OUTPUT_CSV 0

/* Fix code sent for the hardcoded location (NMEA GGA 7 = "manual input"). */
#define FIX_HARDCODED 7

/* ============================ Position source ============================= */

/* Decimal degrees -> millionths of a degree, rounded. */
#define DEG_TO_E6(x) ((int32_t)((x) * 1000000.0 + ((x) >= 0 ? 0.5 : -0.5)))

/* Current hardcoded position, in millionths of a degree. Starts at
 * FIXED_LAT / FIXED_LON from config.h and moves by FIXED_STEP_*_E6
 * every packet (see move_fixed_position). */
static int32_t fixed_lat_e6 = DEG_TO_E6(FIXED_LAT);
static int32_t fixed_lon_e6 = DEG_TO_E6(FIXED_LON);

/* Step the hardcoded position once (call once per packet). */
static void move_fixed_position(void)
{
	fixed_lat_e6 += FIXED_STEP_LAT_E6;
	fixed_lon_e6 += FIXED_STEP_LON_E6;
}

/* Latest GNSS reading, replaced by the hardcoded location from config.h
 * when FIXED_LOCATION says so. */
static struct gnss_data get_position(void)
{
	struct gnss_data g = gnss_get();

#if FIXED_LOCATION == 1
	bool use_fixed = true;                 /* always */
#elif FIXED_LOCATION == 2
	bool use_fixed = (g.fix <= 0);         /* only while GNSS has no fix */
#else
	bool use_fixed = false;                /* never */
#endif

	if (use_fixed) {
		g.lat_e6 = fixed_lat_e6;
		g.lon_e6 = fixed_lon_e6;
		g.alt_m = FIXED_ALT_M;
		g.fix = FIX_HARDCODED;
		/* g.sats keeps what the module reports (0 if GNSS is off) */
	}
	return g;
}

/* ========================== Number formatting ============================= */

/* Tenths of a degree -> "12.3" / "-12.3" (or "+12.3" when plus is set). */
static const char *tenths(char *buf, size_t n, int v, bool plus)
{
	snprintk(buf, n, "%s%d.%d", v < 0 ? "-" : (plus ? "+" : ""), abs(v) / 10, abs(v) % 10);
	return buf;
}

/* Millionths of a degree -> "-74.001234". */
static const char *micro_deg(char *buf, size_t n, int32_t v)
{
	uint32_t a = (uint32_t)(v < 0 ? -(int64_t)v : v);

	snprintk(buf, n, "%s%u.%06u", v < 0 ? "-" : "", a / 1000000U, a % 1000000U);
	return buf;
}

#if !OUTPUT_CSV

/* ============================ Readable report ============================= */

static const char *compass_point(int yaw10)
{
	static const char *const pts[] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };

	return pts[((yaw10 + 225) / 450) % 8];
}

static const char *imu_cal_text(int acc)
{
	switch (acc) {
	case 0:  return "unreliable - move the board in a figure 8";
	case 1:  return "low";
	case 2:  return "medium";
	case 3:  return "high";
	default: return "no IMU";
	}
}

static const char *fix_text(int fix)
{
	switch (fix) {
	case 1:  return "GPS fix";
	case 2:  return "DGPS fix";
	case 4:  return "RTK fix";
	case 5:  return "RTK float";
	case 6:  return "estimated";
	case FIX_HARDCODED: return "HARDCODED location (config.h)";
	default: return "fix";
	}
}

static void print_report(uint32_t seq, const struct imu_data *d, const struct gnss_data *g,
			 const struct link_info *l, struct link_stats s)
{
	char yb[16], pb[16], rb[16], lab[16], lob[16];

	printk("\n==== Packet %u ==========================================\n", seq);

	/* --- LoRa link --- */
	switch (l->result) {
	case LINK_OK:
		printk(" LoRa    : OK - acknowledged by Heltec\n");
		printk("           Heltec heard us : %ld dBm, SNR %ld dB\n", l->h_rssi, l->h_snr);
		printk("           we heard Heltec : %d dBm, SNR %d dB\n", l->n_rssi, l->n_snr);
		break;
	case LINK_NO_ACK:
		printk(" LoRa    : sent, but NO REPLY within %d ms\n", ACK_TIMEOUT_MS);
		break;
	case LINK_BAD_ACK:
		printk(" LoRa    : got a reply that is not our ack: \"%s\"\n", l->raw);
		printk("           (heard it at %d dBm, SNR %d dB)\n", l->n_rssi, l->n_snr);
		break;
	case LINK_SEND_FAIL:
		printk(" LoRa    : SEND FAILED - radio error\n");
		break;
	case LINK_OFF:
		printk(" LoRa    : off (USE_LORA 0 in config.h) - not sent\n");
		break;
	}
	if (l->late_acks) {
		printk("           also heard %d LATE ack(s), latest for packet %ld\n",
		       l->late_acks, l->late_seq);
	}
	if (l->result != LINK_OFF) {
		printk("           delivered %u of %u (%u%%), late acks so far %u\n", s.acked,
		       s.sent, s.sent ? s.acked * 100U / s.sent : 0U, s.late);
	}

	/* --- IMU --- */
	if (!USE_IMU) {
		printk(" IMU     : off (USE_IMU 0 in config.h)\n");
	} else if (d->valid) {
		printk(" Heading : %s deg (%s)   Pitch %s deg   Roll %s deg%s\n",
		       tenths(yb, sizeof(yb), d->yaw10, false), compass_point(d->yaw10),
		       tenths(pb, sizeof(pb), d->pitch10, true),
		       tenths(rb, sizeof(rb), d->roll10, true),
		       imu_is_stale(d) ? "   << STALE" : "");
		printk(" IMU     : cal %d/3 %s, last report %d ms ago, %u reports total\n",
		       d->accuracy, imu_cal_text(d->accuracy),
		       (int)(d->snap_ms - d->last_ms), d->updates);
	} else {
		printk(" IMU     : no data (no IMU found, or not started yet)\n");
	}

	/* --- GNSS --- */
	if (g->fix > 0) {
		printk(" GNSS    : %s, %s   alt %d m   %d sats   %s\n",
		       micro_deg(lab, sizeof(lab), g->lat_e6), micro_deg(lob, sizeof(lob), g->lon_e6),
		       g->alt_m, g->sats, fix_text(g->fix));
	} else if (!USE_GNSS) {
		printk(" GNSS    : off (USE_GNSS 0 in config.h)\n");
	} else if (g->fix == 0) {
		printk(" GNSS    : searching - module talking, no fix yet (%d sats in use)\n", g->sats);
	} else {
		printk(" GNSS    : NO DATA from module for 5 s - check UART wiring and power\n");
	}
}

#else /* OUTPUT_CSV */

/* ============================== CSV report ================================ */

static void print_report(uint32_t seq, const struct imu_data *d, const struct gnss_data *g,
			 const struct link_info *l, struct link_stats s)
{
	static const char *const result_names[] = { "SEND_FAIL", "NO_ACK", "BAD_ACK", "OK", "OFF" };
	char yb[16], pb[16], rb[16], lab[16], lob[16];
	int acc = imu_is_stale(d) ? -1 : d->accuracy;

	printk("%u,%s,%s,%s,%s,%d,", seq, result_names[l->result],
	       tenths(yb, sizeof(yb), d->yaw10, false), tenths(pb, sizeof(pb), d->pitch10, false),
	       tenths(rb, sizeof(rb), d->roll10, false), acc);

	if (g->fix > 0) {
		printk("%s,%s,%d,", micro_deg(lab, sizeof(lab), g->lat_e6),
		       micro_deg(lob, sizeof(lob), g->lon_e6), g->alt_m);
	} else {
		printk(",,,");
	}
	printk("%d,%d,", g->sats, g->fix);

	if (l->result == LINK_OK) {
		printk("%ld,%ld,", l->h_rssi, l->h_snr);
	} else {
		printk(",,");
	}
	if (l->result == LINK_OK || l->result == LINK_BAD_ACK) {
		printk("%d,%d,", l->n_rssi, l->n_snr);
	} else {
		printk(",,");
	}
	printk("%u,%u,%u\n", s.sent, s.acked, s.sent ? s.acked * 100U / s.sent : 0U);
}

#endif /* OUTPUT_CSV */

/* =============================== Main loop ================================ */

int main(void)
{
	char msg[96];
	uint32_t seq = 0;

	if (lora_link_init() != 0) {
		return 0;
	}

	printk("\nModules: IMU %s, GNSS %s, LoRa %s\n", USE_IMU ? "on" : "OFF",
	       USE_GNSS ? "on" : "OFF", USE_LORA ? "on" : "OFF");
	printk("Location: %s\n", FIXED_LOCATION == 1 ? "HARDCODED (config.h)" :
				 FIXED_LOCATION == 2 ? "GNSS, hardcoded while no fix" : "GNSS");
	printk("Reporting every %d ms.\n", SEND_PERIOD_MS);
#if OUTPUT_CSV
	printk("seq,result,yaw,pitch,roll,acc,lat,lon,alt,sats,fix,"
	       "h_rssi,h_snr,n_rssi,n_snr,sent,acked,pct\n");
#endif

	while (1) {
		/* Snapshot of the latest sensor values */
		struct imu_data d = imu_get();
		struct gnss_data g = get_position();   /* GNSS or hardcoded */
		move_fixed_position();                 /* next packet's hardcoded spot */
		int acc = imu_is_stale(&d) ? -1 : d.accuracy;   /* -1 = no IMU / stale */

		/* Build the TEL packet (position fields are 0 without a fix) */
		int len = snprintk(msg, sizeof(msg), "TEL %u %d %d %d %d %d %d %d %d %d",
				   seq, d.yaw10, d.pitch10, d.roll10, acc,
				   g.fix > 0 ? g.lat_e6 : 0, g.fix > 0 ? g.lon_e6 : 0,
				   g.fix > 0 ? g.alt_m : 0, g.sats, g.fix);

		/* Send it and wait for the ack */
		struct link_info l = lora_link_send(seq, msg, len);

		print_report(seq, &d, &g, &l, lora_link_stats());

		seq++;
		k_sleep(K_MSEC(SEND_PERIOD_MS));
	}

	return 0;
}