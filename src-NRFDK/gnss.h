/*
 * gnss.h - GNSS module (NMEA sentences over UART)
 *
 * The GNSS thread starts by itself at boot (see gnss.c) and keeps the latest
 * position in memory. Other files read it with gnss_get().
 */
#ifndef GNSS_H_
#define GNSS_H_

#include <stdint.h>

/* One position reading. */
struct gnss_data {
	int32_t lat_e6;    /* latitude, millionths of a degree                 */
	int32_t lon_e6;    /* longitude, millionths of a degree                */
	int32_t alt_m;     /* altitude, metres above sea level                 */
	int sats;          /* satellites used in the fix                       */
	int fix;           /* 0 = no fix, 1 = GPS, 2 = DGPS ...,
	                    * -1 = no data from the module for 5 s             */
	int64_t last_ms;   /* uptime when the last valid GGA sentence arrived  */
};

/* Get a copy of the latest position. */
struct gnss_data gnss_get(void);

#endif /* GNSS_H_ */
