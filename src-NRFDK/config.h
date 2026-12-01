/*
 * config.h - switch modules on/off and set a hardcoded location
 *
 * This is the only file you need to edit to change what the board runs.
 * After changing anything here, rebuild and flash.
 */
#ifndef CONFIG_H_
#define CONFIG_H_

/* ============================ Modules on/off ==============================
 * 1 = module is used, 0 = module is switched off.
 * A module that is off is not started at all, so nothing needs to be wired to
 * its pins and it prints no errors. Its fields in the TEL packet are sent as
 * "no data" (IMU: yaw/pitch/roll 0, acc -1 / GNSS: fix -1).
 */
#define USE_IMU   0   /* BNO085 / BNO055 orientation sensor (I2C)     */
#define USE_GNSS  1   /* GNSS module (UART)                           */
#define USE_LORA  1   /* LoRa radio (SPI). 0 = just print the reports */

/* ========================== Hardcoded location ============================
 *   0 = off: always use the GNSS module
 *   1 = always use the location below (GNSS is ignored)
 *   2 = use the location below only while the GNSS has no fix
 *       (handy indoors: real position outside, fixed one at the desk)
 *
 * A hardcoded position is sent with fix = 7 in the TEL packet
 * (7 is the NMEA code for "manual input"), so the receiver can tell
 * it apart from a real GNSS fix.
 */
#define FIXED_LOCATION  1

/* Decimal degrees: north and east are positive, south and west negative.
 * 42°23'22.3"N 72°31'35.6"W  ->  42.389528, -72.526556
 * (degrees + minutes/60 + seconds/3600, negative for S and W)
 */
#define FIXED_LAT    42.389528
#define FIXED_LON   -72.526556
#define FIXED_ALT_M  90          /* metres above sea level (approximate) */

/* Make the hardcoded location move, to simulate someone walking.
 * Added to the position every packet, in millionths of a degree.
 * 0 = stays still. 1 millionth of a degree is about 0.11 m north-south
 * and about 0.08 m east-west here (42 deg N).
 * Example: 9 and 12 -> about 1 m north and 1 m east every packet.
 */
#define FIXED_STEP_LAT_E6  100     /* + = north, - = south */
#define FIXED_STEP_LON_E6  50     /* + = east,  - = west  */

#endif /* CONFIG_H_ */