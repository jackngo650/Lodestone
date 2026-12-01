/*
 * imu.h - BNO085 / BNO055 orientation sensor (I2C)
 *
 * The IMU thread starts by itself at boot (see imu.c), finds the sensor and
 * keeps the latest orientation in memory. Other files read it with imu_get().
 */
#ifndef IMU_H_
#define IMU_H_

#include <stdbool.h>
#include <stdint.h>

/* One orientation reading. */
struct imu_data {
	int yaw10;          /* heading, tenths of a degree, 0..3599          */
	int pitch10;        /* pitch, tenths of a degree                     */
	int roll10;         /* roll, tenths of a degree                      */
	int accuracy;       /* calibration 0 (unreliable) .. 3 (high)        */
	bool valid;         /* true once at least one reading has arrived    */
	uint32_t updates;   /* how many readings have arrived since boot     */
	int64_t last_ms;    /* uptime (ms) of the most recent reading        */
	int64_t snap_ms;    /* uptime (ms) when this copy was taken          */
};

/* Get a copy of the latest orientation. */
struct imu_data imu_get(void);

/* True if there is no reading yet, or it was over 1 s old when copied. */
bool imu_is_stale(const struct imu_data *d);

#endif /* IMU_H_ */
