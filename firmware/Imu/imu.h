/**
 * @file imu.h
 * @brief Driver for a BNO080/BNO085 IMU connected over I2C.
 *
 * Provides rotation (roll, pitch, yaw in radians) and angular rate
 * (rad/s). The sensor must be strapped for I2C mode (PS0 = PS1 = GND).
 */
#ifndef IMU_H
#define IMU_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialise I2C, reset the sensor and verify that it responds.
 * @param address 7-bit I2C address (0x4A or 0x4B).
 * @return true if the sensor responded, false otherwise.
 */
bool imu_begin(uint8_t address);

/**
 * @brief Enable the game rotation vector report.
 * @param interval_ms Report interval in milliseconds.
 * @return true if the request was sent, false otherwise.
 */
bool imu_enableGameRotationVector(uint16_t interval_ms);

/**
 * @brief Enable the calibrated gyroscope report.
 * @param interval_ms Report interval in milliseconds.
 * @return true if the request was sent, false otherwise.
 */
bool imu_enableGyro(uint16_t interval_ms);

/**
 * @brief Poll the sensor for a new report.
 *
 * Reads at most one packet. Call repeatedly until it returns false to drain
 * all pending packets.
 *
 * @return true if a rotation or gyro value was updated, false otherwise.
 */
bool imu_dataAvailable(void);

/** @brief Roll angle (rotation about X) in radians. */
float imu_getRoll(void);

/** @brief Pitch angle (rotation about Y) in radians. */
float imu_getPitch(void);

/** @brief Yaw angle (rotation about Z) in radians. Drifts: no magnetometer is used. */
float imu_getYaw(void);

/** @brief Angular rate about X in rad/s. */
float imu_getGyroX(void);

/** @brief Angular rate about Y in rad/s. */
float imu_getGyroY(void);

/** @brief Angular rate about Z in rad/s. */
float imu_getGyroZ(void);

#endif /* IMU_H */
