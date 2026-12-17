/*
 * IMU driver for the BNO080/BNO085 over I2C (SHTP protocol).
 *
 * The initialization sequence, packet handling, report parsing and Euler
 * angle formulas are ported from the SparkFun BNO080 Arduino Library by
 * Nathan Seidle @ SparkFun Electronics (MIT License):
 * https://github.com/sparkfun/SparkFun_BNO080_Arduino_Library
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <math.h>
#include <util/delay.h>
#include "imu.h"
#include "../I2c/i2c.h"

/* SHTP channels */
#define CH_EXECUTABLE   1
#define CH_CONTROL      2
#define CH_SENSOR       3
#define CH_COUNT        6

/* Command and report ids */
#define ID_PRODUCT_ID_REQUEST   0xF9
#define ID_PRODUCT_ID_RESPONSE  0xF8
#define ID_SET_FEATURE          0xFD
#define ID_BASE_TIMESTAMP       0xFB
#define ID_TIMESTAMP_REBASE     0xFA
#define ID_GYROSCOPE            0x02
#define ID_GAME_ROTATION_VECTOR 0x08

#define HEADER_SIZE     4
#define MAX_TX_PAYLOAD  17      /* largest payload we send (set feature command) */
#define RX_MAX          40      /* bytes kept per packet; longer packets are read out and dropped */
#define CHUNK_SIZE      28      /* payload bytes fetched per read, as in the reference 32-byte transfers */
#define I2C_RETRY_MS    100     /* wait after a read the sensor did not answer */
#define Q14_SCALE       (1.0f / 16384.0f)   /* quaternion fixed-point scale */
#define Q9_SCALE        (1.0f / 512.0f)     /* gyro fixed-point scale (rad/s) */

static uint8_t imuAddress;       /* I2C address of the sensor */
static uint8_t txSeq[CH_COUNT];  /* next sequence number for each channel */
static uint8_t rx[RX_MAX];       /* last received packet, header included */

static float qi, qj, qk, qr = 1.0f;  /* latest rotation quaternion */
static float gx, gy, gz;             /* latest angular rate in rad/s */

/* Wrap a payload in an SHTP header and send it on the given channel. */
static bool sendPacket(uint8_t channel, const uint8_t *payload, uint8_t length)
{
	uint8_t packet[HEADER_SIZE + MAX_TX_PAYLOAD];
	uint8_t total = (uint8_t)(length + HEADER_SIZE);

	if (length > MAX_TX_PAYLOAD || channel >= CH_COUNT)
	{
		return false;
	}

	packet[0] = total;              /* length, low byte */
	packet[1] = 0;                  /* length, high byte */
	packet[2] = channel;
	packet[3] = txSeq[channel]++;

	for (uint8_t i = 0; i < length; i++)
	{
		packet[HEADER_SIZE + i] = payload[i];
	}

	return i2c_write(imuAddress, packet, total);
}

/* Read a little-endian signed 16-bit value. */
static int16_t readS16(const uint8_t *p)
{
	return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* Walk the reports in one sensor packet and store the ones we use. Returns true if any value was updated. */
static bool parseSensorReports(const uint8_t *p, uint8_t length)
{
	bool gotData = false;
	uint8_t i = 0;

	while (i < length)
	{
		switch (p[i])
		{
		case ID_BASE_TIMESTAMP:
		case ID_TIMESTAMP_REBASE:
			i += 5;                 /* timestamp reports carry no data we need */
			break;

		case ID_GAME_ROTATION_VECTOR:   /* 4 header bytes, then i, j, k, real as Q14 */
			if (i + 12 > length)
			{
				return gotData;
			}

			qi = readS16(p + i + 4) * Q14_SCALE;
			qj = readS16(p + i + 6) * Q14_SCALE;
			qk = readS16(p + i + 8) * Q14_SCALE;
			qr = readS16(p + i + 10) * Q14_SCALE;
			gotData = true;
			i += 12;
			break;

		case ID_GYROSCOPE:              /* 4 header bytes, then x, y, z as Q9 rad/s */
			if (i + 10 > length)
			{
				return gotData;
			}

			gx = readS16(p + i + 4) * Q9_SCALE;
			gy = readS16(p + i + 6) * Q9_SCALE;
			gz = readS16(p + i + 8) * Q9_SCALE;
			gotData = true;
			i += 10;
			break;

		default:
			return gotData;         /* unknown report: its size is not known, so stop here */
		}
	}

	return gotData;
}

/*
 * Read one packet if the sensor has one. Returns its channel, or -1 when
 * there is nothing or the read failed. The packet is left in rx.
 */
static int8_t receivePacket(uint8_t *payloadLength)
{
	uint8_t header[HEADER_SIZE];

	/*
	 * First read only the header to learn the packet length. The sensor does
	 * not answer while it is booting, so a failed read waits before giving up.
	 */
	if (!i2c_read(imuAddress, header, HEADER_SIZE, HEADER_SIZE))
	{
		_delay_ms(I2C_RETRY_MS);
		return -1;
	}

	uint16_t length = (uint16_t)(header[0] | ((uint16_t)header[1] << 8)) & 0x7FFF;

	if (length == 0)
	{
		return -1;                  /* no packet waiting */
	}

	rx[0] = header[0];
	rx[1] = header[1];
	rx[2] = header[2];
	rx[3] = header[3];

	/*
	 * The sensor hands out a packet in pieces: each read returns a fresh 4-byte
	 * header followed by the next CHUNK_SIZE bytes of payload. Anything beyond
	 * the rx buffer is read and dropped so the sensor's queue stays in step.
	 */
	uint16_t remaining = length > HEADER_SIZE ? length - HEADER_SIZE : 0;
	uint16_t stored = 0;

	while (remaining > 0)
	{
		uint8_t chunk[HEADER_SIZE + CHUNK_SIZE];
		uint8_t count = remaining > CHUNK_SIZE ? CHUNK_SIZE : (uint8_t)remaining;

		if (!i2c_read(imuAddress, chunk, (uint16_t)(count + HEADER_SIZE), sizeof(chunk)))
		{
			_delay_ms(I2C_RETRY_MS);
			return -1;
		}

		for (uint8_t i = 0; i < count; i++)
		{
			if (HEADER_SIZE + stored < RX_MAX)
			{
				rx[HEADER_SIZE + stored++] = chunk[HEADER_SIZE + i];
			}
		}

		remaining -= count;
	}

	*payloadLength = (uint8_t)stored;

	return (int8_t)(rx[2] & 0x0F);
}

/* Ask the sensor to send a report every intervalMs milliseconds. */
static bool setFeature(uint8_t reportId, uint16_t intervalMs)
{
	uint32_t us = (uint32_t)intervalMs * 1000UL;
	uint8_t cmd[MAX_TX_PAYLOAD] = { ID_SET_FEATURE, reportId, 0, 0, 0,
	                                (uint8_t)us, (uint8_t)(us >> 8), (uint8_t)(us >> 16), (uint8_t)(us >> 24),
	                                0, 0, 0, 0, 0, 0, 0, 0 };

	return sendPacket(CH_CONTROL, cmd, sizeof(cmd));
}

bool imu_begin(uint8_t address)
{
	uint8_t payloadLength;
	const uint8_t reset = 1;
	const uint8_t idRequest[2] = { ID_PRODUCT_ID_REQUEST, 0 };

	imuAddress = address;

	i2c_init(400000UL);

	/* Soft reset, then read and discard everything the sensor announces. */
	sendPacket(CH_EXECUTABLE, &reset, 1);

	_delay_ms(50);
	while (receivePacket(&payloadLength) >= 0)
	{
	}

	_delay_ms(50);
	while (receivePacket(&payloadLength) >= 0)
	{
	}

	/* Request the product id; the next packet must be the response. */
	sendPacket(CH_CONTROL, idRequest, 2);

	return receivePacket(&payloadLength) >= 0 && rx[HEADER_SIZE] == ID_PRODUCT_ID_RESPONSE;
}

bool imu_enableGameRotationVector(uint16_t interval_ms)
{
	return setFeature(ID_GAME_ROTATION_VECTOR, interval_ms);
}

bool imu_enableGyro(uint16_t interval_ms)
{
	return setFeature(ID_GYROSCOPE, interval_ms);
}

bool imu_dataAvailable(void)
{
	uint8_t payloadLength;

	if (receivePacket(&payloadLength) != CH_SENSOR)
	{
		return false;
	}

	return parseSensorReports(rx + HEADER_SIZE, payloadLength);
}

/* Return the stored quaternion scaled to unit length (identity if it is degenerate). */
static void normalised(float *x, float *y, float *z, float *w)
{
	float norm = sqrtf(qi * qi + qj * qj + qk * qk + qr * qr);

	if (norm < 1.0e-6f)
	{
		*x = 0;
		*y = 0;
		*z = 0;
		*w = 1.0f;
		return;
	}

	*x = qi / norm;
	*y = qj / norm;
	*z = qk / norm;
	*w = qr / norm;
}

float imu_getRoll(void)
{
	float x, y, z, w;
	normalised(&x, &y, &z, &w);

	return atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
}

float imu_getPitch(void)
{
	float x, y, z, w;
	normalised(&x, &y, &z, &w);

	float t = 2.0f * (w * y - z * x);

	/* Rounding can push t slightly outside [-1, 1], which asinf rejects. */
	if (t > 1.0f)
	{
		t = 1.0f;
	}

	if (t < -1.0f)
	{
		t = -1.0f;
	}

	return asinf(t);
}

float imu_getYaw(void)
{
	float x, y, z, w;
	normalised(&x, &y, &z, &w);

	return atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

float imu_getGyroX(void)
{
	return gx;
}

float imu_getGyroY(void)
{
	return gy;
}

float imu_getGyroZ(void)
{
	return gz;
}
