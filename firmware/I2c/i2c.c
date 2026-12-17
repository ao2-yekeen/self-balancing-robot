#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include "i2c.h"

/*
 * Microseconds to wait for the bus before a transfer is abandoned. The sensor
 * stretches the clock while busy, so this is generous (Wire's 25 ms value).
 */
#define I2C_TIMEOUT_US 25000U

/* I2C status codes (TWSR with the prescaler bits masked off). */
#define ST_START        0x08
#define ST_REP_START    0x10
#define ST_W_ADDR_ACK   0x18
#define ST_W_DATA_ACK   0x28
#define ST_R_ADDR_ACK   0x40

/* Wait for the current operation to finish. Returns false on timeout. */
static bool waitDone(void)
{
	uint16_t us = I2C_TIMEOUT_US;

	while (!(TWCR & _BV(TWINT)))
	{
		if (--us == 0)
		{
			return false;
		}

		_delay_us(1);
	}

	return true;
}

/* Send a START or repeated START condition. */
static bool sendStart(void)
{
	TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);

	if (!waitDone())
	{
		return false;
	}

	uint8_t status = TWSR & 0xF8;

	return status == ST_START || status == ST_REP_START;
}

/*
 * Send a STOP condition and wait until it is on the bus. Writing TWCR again
 * before TWSTO clears would cancel the STOP.
 */
static void sendStop(void)
{
	uint16_t us = I2C_TIMEOUT_US;

	TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);

	while ((TWCR & _BV(TWSTO)) && --us)
	{
		_delay_us(1);
	}
}

/* Reset the I2C block after a failed transfer. */
static void recover(void)
{
	TWCR = 0;
	TWCR = _BV(TWEN);
}

/* Send one byte and check the resulting status against expectedStatus. */
static bool sendByte(uint8_t value, uint8_t expectedStatus)
{
	TWDR = value;
	TWCR = _BV(TWINT) | _BV(TWEN);

	if (!waitDone())
	{
		return false;
	}

	return (TWSR & 0xF8) == expectedStatus;
}

/*
 * Enable the internal pull-ups on SDA (PC4) and SCL (PC5), as the Arduino Wire
 * library does. Set the bus clock: SCL = F_CPU / (16 + 2 * TWBR) with
 * prescaler 1, then enable the I2C block.
 */
void i2c_init(uint32_t bus_hz)
{
	PORTC |= _BV(PORTC4) | _BV(PORTC5);

	TWSR = 0; /* prescaler 1 */
	TWBR = (uint8_t)(((F_CPU / bus_hz) - 16UL) / 2UL);
	TWCR = _BV(TWEN);
}

/* One transaction: START, address + W, data bytes, STOP. Resets the bus if anything fails. */
bool i2c_write(uint8_t addr, const uint8_t *data, uint8_t len)
{
	bool ok = sendStart() && sendByte((uint8_t)(addr << 1), ST_W_ADDR_ACK);

	for (uint8_t i = 0; ok && i < len; i++)
	{
		ok = sendByte(data[i], ST_W_DATA_ACK);
	}

	sendStop();

	if (!ok)
	{
		recover();
	}

	return ok;
}

/*
 * One transaction: START, address + R, data bytes, STOP. All len bytes are
 * clocked in, but only the first cap are stored, so an oversized packet
 * still leaves the sensor in a clean state.
 */
bool i2c_read(uint8_t addr, uint8_t *data, uint16_t len, uint16_t cap)
{
	if (len == 0)
	{
		return true;
	}

	if (!sendStart() || !sendByte((uint8_t)((addr << 1) | 1), ST_R_ADDR_ACK))
	{
		sendStop();
		recover();
		return false;
	}

	for (uint16_t i = 0; i < len; i++)
	{
		/* ACK every byte except the last one */
		TWCR = _BV(TWINT) | _BV(TWEN) | (i < len - 1 ? _BV(TWEA) : 0);

		if (!waitDone())
		{
			sendStop();
			recover();
			return false;
		}

		uint8_t value = TWDR;

		if (i < cap)
		{
			data[i] = value;
		}
	}

	sendStop();

	return true;
}
