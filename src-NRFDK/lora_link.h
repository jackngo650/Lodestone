/*
 * lora_link.h - LoRa radio: send a packet and wait for the Heltec's ack
 *
 * Radio settings (frequency, spreading factor ...) are at the top of lora_link.c.
 * Pins are in the devicetree overlay (node "lora0").
 */
#ifndef LORA_LINK_H_
#define LORA_LINK_H_

#include <stdint.h>

/* How long to listen for the Heltec's "OK <seq> <rssi> <snr>" reply. */
#define ACK_TIMEOUT_MS  4000   /* SF12: the reply alone takes ~1.2 s on air */

/* What happened to one packet. */
enum link_result { LINK_SEND_FAIL, LINK_NO_ACK, LINK_BAD_ACK, LINK_OK,
		   LINK_OFF /* radio switched off in config.h */ };

/* Everything learned about the radio link for one packet. */
struct link_info {
	enum link_result result;
	long h_rssi;        /* how well the Heltec heard us (from its reply) */
	long h_snr;
	int n_rssi;         /* how well we heard the Heltec's reply          */
	int n_snr;
	char raw[64];       /* reply text, kept when it is not a valid ack   */
	int late_acks;      /* acks for EARLIER packets heard in this window */
	long late_seq;      /* the most recent of those                      */
};

/* Running totals since boot. */
struct link_stats {
	uint32_t sent;      /* packets that left the radio */
	uint32_t acked;     /* packets acknowledged in time */
	uint32_t late;      /* acks that arrived for an earlier packet */
};

/* Check the radio is ready and run the self-test. Returns 0 if ready. */
int lora_link_init(void);

/* Send msg (len bytes) as packet number seq, then wait for its ack. */
struct link_info lora_link_send(uint32_t seq, const char *msg, int len);

/* Get the running totals. */
struct link_stats lora_link_stats(void);

/* Talk to the radio chip directly over SPI and print what it reports. */
void lora_link_selftest(const char *when);

#endif /* LORA_LINK_H_ */
