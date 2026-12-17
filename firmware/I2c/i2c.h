/**
 * @file i2c.h
 * @brief Polling I2C master for the ATmega328P (SDA = PC4, SCL = PC5).
 *
 * Blocking transfers with a timeout. No interrupts, no internal buffers.
 */
#ifndef I2C_H
#define I2C_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialise the I2C peripheral as bus master.
 * @param bus_hz Bus clock in Hz (for example 400000UL).
 */
void i2c_init(uint32_t bus_hz);

/**
 * @brief Write a block of bytes to a device.
 * @param addr 7-bit device address.
 * @param data Bytes to send.
 * @param len  Number of bytes to send.
 * @return true if every byte was acknowledged, false on NACK or timeout.
 */
bool i2c_write(uint8_t addr, const uint8_t *data, uint8_t len);

/**
 * @brief Read a block of bytes from a device.
 *
 * Exactly @p len bytes are read from the bus. Only the first @p cap bytes are
 * stored; any remainder is read and discarded.
 *
 * @param addr 7-bit device address.
 * @param data Destination buffer.
 * @param len  Number of bytes to read from the device.
 * @param cap  Capacity of @p data in bytes.
 * @return true on success, false on NACK or timeout.
 */
bool i2c_read(uint8_t addr, uint8_t *data, uint16_t len, uint16_t cap);

#endif /* I2C_H */
