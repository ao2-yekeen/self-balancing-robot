/*
 * main.c
 *
 * Created: 22/11/2026 16:55:59
 * Author : abdul
 *
 * Balance controller for the ATmega328P
 * The tilt axis is pitch (gyro Y), and the drive direction and the safe stops
 * are settable over serial (9600 baud):
 *   DIR=1|-1   wheels drive toward the lean (1) or away from it (-1). Flip if the lean grows when the wheels push.
 *   CUT=20     tilt in degrees from upright that stops the motors, 0 = off.
 *   RUN=6      every run ends by itself after this many seconds, 0 = no limit (default).
 *              Works without the serial link.
 * Lines from the robot: G, X, Y, S, T and E.
 *
 * Wiring: motor A enable D5, forward D7, reverse D8; motor B enable D6,
 * forward D12, reverse D13; shunt on A0; IMU SDA A4, SCL A5.
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/power.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <util/delay.h>
#include "Clock/clock.h"
#include "Imu/imu.h"
#include "Oled/oled.h"
#include "Uart/uart.h"

#define YAW_SIGN -1.0f
#define INITIAL_KYP 0.5f
#define YAW_LIMIT 60.0f
#define YAW_RUNAWAY_DEG_PER_SECOND 15.0f
#define YAW_RUNAWAY_STEPS 100

#define SHUNT_ADC_CHANNEL 0 /* A0 */
#define SHUNT_RESISTANCE_OHMS 3.33f
#define ADC_REFERENCE_MILLIVOLTS 5000.0f
#define ADC_FULL_SCALE 1023.0f
#define CURRENT_FILTER_ALPHA 0.1f
#define CURRENT_MA_PER_COUNT (ADC_REFERENCE_MILLIVOLTS / ADC_FULL_SCALE / SHUNT_RESISTANCE_OHMS)

#define TIMER2_COMPARE_COUNTS 77
#define IMU_REPORT_MS 10
#define IMU_POLLS_PER_TICK 4
#define IMU_FRESH_WAIT_MS 30
#define IMU_MIN_FRESH_PACKETS 2
#define TELEMETRY_PERIOD_MS 100
#define MAX_STEP_SECONDS 0.02f

#define INITIAL_KP 14.0f
#define INITIAL_KD 1.0f
#define INITIAL_TARGET_DEG 3.0f /* TO=: balance this far forward of the saved upright. 3 = best on 2026-11-22 */
#define TARGET_MAX_DEG 10.0f
/* Dead band per wheel: the minimum push added once the command is past the dead zone. */
#define DEADBAND_A 54
#define DEADBAND_B 60
#define INITIAL_GAIN_A 0.60f
#define INITIAL_GAIN_B 0.60f
#define GAIN_MOTOR_MAX 2.0f
#define DRIVE_DEAD_ZONE 1.0f
#define PWM_MAX 255
#define GAIN_SCALE 100.0f
#define INV_GAIN_SCALE (1.0f / GAIN_SCALE)
#define INITIAL_CUT_DEG 60.0f

#define START_MAX_TILT_DEG 35.0f

#define EEPROM_ADDRESS 0
#define EEPROM_MAGIC 0xB31D

#define RADIANS_TO_DEGREES 57.29578f
#define HALF_TURN_DEGREES 180.0f
#define FULL_TURN_DEGREES 360.0f
#define LINE_BUFFER_SIZE 24
#define SERIAL_BAUD 9600UL

/* Send a flash string, with or without a line end. */
#define PRINT(s) uart_puts_P(PSTR(s))
#define PRINTLN(s)            \
	do                        \
	{                         \
		uart_puts_P(PSTR(s)); \
		uart_newline();       \
	} while (0)

typedef struct
{
	uint16_t magic;
	float uprightDeg;
} SavedUpright;

/*
 * One motor on the H-bridge. The enable pin is a Timer0 compare output, so
 * its speed is set like Arduino's analogWrite.
 */
typedef struct
{
	volatile uint8_t *pwmRegister; /* OCR0A or OCR0B */
	uint8_t pwmConnect;			   /* COM0x1 bit that routes the PWM to the pin */
	uint8_t enableBit;			   /* enable pin on PORTD */
	volatile uint8_t *forwardPort;
	uint8_t forwardBit;
	volatile uint8_t *reversePort;
	uint8_t reverseBit;
} Motor;

static const Motor motorA = {&OCR0B, _BV(COM0B1), _BV(PD5), &PORTD, _BV(PD7), &PORTB, _BV(PB0)}; /* D5, D7, D8 */
static const Motor motorB = {&OCR0A, _BV(COM0A1), _BV(PD6), &PORTB, _BV(PB4), &PORTB, _BV(PB5)}; /* D6, D12, D13 */

static float driveSign = 1.0f;
static float cutoffDeg = INITIAL_CUT_DEG;
static uint32_t runMaxMs = 0;
static uint32_t runStartMs = 0;

static float kp = INITIAL_KP;
static float kd = INITIAL_KD;
static float gainA = INITIAL_GAIN_A;
static float gainB = INITIAL_GAIN_B;

static float targetOffset = INITIAL_TARGET_DEG; /* degrees, + = balance further forward */

static float kyp = INITIAL_KYP;
static float yawSign = YAW_SIGN;

static float angleDeg = 0.0f;
static float rateDegPerSecond = 0.0f;
static float yawRateDegPerSecond = 0.0f;

static bool uprightValid = false;
static float uprightDeg = 0.0f;

static bool running = false;

static float originDeg = 0.0f;
static uint16_t yawRunawaySteps = 0;
static float lastErrorDeg = 0.0f;
static float lastYawCorrection = 0.0f;
static float currentMa = 0.0f;

static volatile bool tickPending = false;

static uint32_t lastStepUs = 0;
static uint32_t lastTelemetryMs = 0;

static char lineBuffer[LINE_BUFFER_SIZE];
static uint8_t lineLength = 0;

static float clampFloat(float value, float low, float high)
{
	if (value < low)
	{
		return low;
	}
	if (value > high)
	{
		return high;
	}
	return value;
}

static int16_t clampInt(int16_t value, int16_t low, int16_t high)
{
	if (value < low)
	{
		return low;
	}
	if (value > high)
	{
		return high;
	}
	return value;
}

static float wrapTo180(float angle)
{
	while (angle > HALF_TURN_DEGREES)
	{
		angle -= FULL_TURN_DEGREES;
	}
	while (angle < -HALF_TURN_DEGREES)
	{
		angle += FULL_TURN_DEGREES;
	}
	return angle;
}

/* ---- Motors ---- */

/* PWM on the enable pin. As in analogWrite, 0 and full scale drive the pin low or high directly. */
static void writeEnable(const Motor *motor, uint8_t value)
{
	if (value == 0)
	{
		TCCR0A &= (uint8_t)~motor->pwmConnect;
		PORTD &= (uint8_t)~motor->enableBit;
	}
	else if (value == PWM_MAX)
	{
		TCCR0A &= (uint8_t)~motor->pwmConnect;
		PORTD |= motor->enableBit;
	}
	else
	{
		TCCR0A |= motor->pwmConnect;
		*motor->pwmRegister = value;
	}
}

static void setMotor(const Motor *motor, int16_t speed)
{
	if (speed > 0)
	{
		*motor->reversePort &= (uint8_t)~motor->reverseBit;
		*motor->forwardPort |= motor->forwardBit;
	}
	else if (speed < 0)
	{
		*motor->forwardPort &= (uint8_t)~motor->forwardBit;
		*motor->reversePort |= motor->reverseBit;
		speed = -speed;
	}
	else
	{
		*motor->forwardPort &= (uint8_t)~motor->forwardBit;
		*motor->reversePort &= (uint8_t)~motor->reverseBit;
	}

	writeEnable(motor, (uint8_t)clampInt(speed, 0, PWM_MAX));
}

/* Scale by the motor gain first, then add the minimum push (dead band) for this wheel,
 * so both wheels start at the same lean. */
static int16_t motorPwm(float command, float gain, int16_t deadband)
{
	float scaled = command * gain;

	if (scaled > DRIVE_DEAD_ZONE)
	{
		return (int16_t)(scaled + deadband);
	}
	if (scaled < -DRIVE_DEAD_ZONE)
	{
		return (int16_t)(scaled - deadband);
	}
	return 0;
}

static void driveMotors(float output, float yawCorrection)
{
	float speed = output * driveSign;
	int16_t pwmA = motorPwm(speed + yawCorrection, gainA, DEADBAND_A);
	int16_t pwmB = motorPwm(speed - yawCorrection, gainB, DEADBAND_B);
	pwmA = clampInt(pwmA, -PWM_MAX, PWM_MAX);
	pwmB = clampInt(pwmB, -PWM_MAX, PWM_MAX);

	setMotor(&motorA, pwmA);
	setMotor(&motorB, pwmB);
}

/* ---- EEPROM ---- */

static void loadUpright(void)
{
	SavedUpright saved;

	eeprom_read_block(&saved, (const void *)EEPROM_ADDRESS, sizeof(saved));

	if (saved.magic == EEPROM_MAGIC && isfinite(saved.uprightDeg))
	{
		uprightValid = true;
		uprightDeg = saved.uprightDeg;
	}
}

static void saveUpright(float degrees)
{
	SavedUpright saved;

	saved.magic = EEPROM_MAGIC;
	saved.uprightDeg = degrees;
	eeprom_update_block(&saved, (void *)EEPROM_ADDRESS, sizeof(saved));
}

/* ---- Timer2 control tick, ADC and power ---- */

#define DISABLE_IDLE_LOW_POWER 0

ISR(TIMER2_COMPA_vect)
{
	tickPending = true;
}

static void startTimer2(void)
{
	TCCR2A = _BV(WGM21);
	TCCR2B = 0;
	TCNT2 = 0;
	OCR2A = TIMER2_COMPARE_COUNTS;
	TIFR2 = _BV(OCF2A);
	tickPending = false;
	TIMSK2 = _BV(OCIE2A);
	TCCR2B = _BV(CS22) | _BV(CS21) | _BV(CS20);
}

static void enterLowPower(void)
{
	TCCR2B = 0;
	TIMSK2 = 0;
	tickPending = false;
#if !DISABLE_IDLE_LOW_POWER
	ADCSRA &= (uint8_t)~_BV(ADEN);
	power_adc_disable();
	power_timer2_disable();
	TIMSK0 &= (uint8_t)~_BV(TOIE0);
#endif
}

static void enterRunPower(void)
{
	TIMSK0 |= _BV(TOIE0);
	power_timer2_enable();
	power_adc_enable();
	ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
}

/* One conversion on the shunt, AVcc reference, as analogRead(A0). */
static float sampleCurrentMa(void)
{
	ADMUX = _BV(REFS0) | SHUNT_ADC_CHANNEL;
	ADCSRA |= _BV(ADSC);

	while (ADCSRA & _BV(ADSC))
	{
	}

	return (float)ADC * CURRENT_MA_PER_COUNT;
}

static void sleepUntilWork(void)
{
#if DISABLE_IDLE_LOW_POWER
	return;
#endif
	set_sleep_mode(SLEEP_MODE_IDLE);
	cli();

	if (!tickPending && uart_available() == 0)
	{
		sleep_enable();
		sei();
		sleep_cpu();
		sleep_disable();
	}

	sei();
}

/* ---- Messages to the dashboard ---- */

static void sendGains(void)
{
	PRINT("G,");
	uart_putInt(lroundf(kp * GAIN_SCALE));
	PRINT(",0,"); /* Ki removed (never helped); 0 keeps the dashboard format */
	uart_putInt(lroundf(kd * GAIN_SCALE));
	uart_newline();
}

static void sendExtras(void)
{
	PRINT("X,");
	uart_putInt(lroundf(kyp * GAIN_SCALE));
	uart_putc(',');
	uart_putInt(yawSign > 0.0f ? 1 : -1);
	uart_putc(',');
	uart_putInt(lroundf(gainA * GAIN_SCALE));
	uart_putc(',');
	uart_putInt(lroundf(gainB * GAIN_SCALE));
	uart_newline();
}

static void sendSigns(void)
{
	PRINT("Y,");
	uart_putInt(driveSign > 0.0f ? 1 : -1);
	uart_putc(',');
	uart_putInt(lroundf(cutoffDeg));
	uart_putc(',');
	uart_putUint(runMaxMs / 1000UL);
	uart_newline();
}

static void sendState(void)
{
	if (running)
	{
		PRINTLN("S,1");
	}
	else
	{
		PRINTLN("S,0");
	}
}

static void sendTelemetry(void)
{
	if (clock_millis() - lastTelemetryMs < TELEMETRY_PERIOD_MS)
	{
		return;
	}

	lastTelemetryMs = clock_millis();

	PRINT("T,");
	uart_putInt(lroundf(lastErrorDeg * 10.0f));
	uart_putc(',');
	uart_putInt(lroundf(currentMa));
	PRINTLN(",1");
}

/* ---- OLED status display ---- */

#define DISPLAY_PERIOD_MS 500UL /* while running, how often the current figure may change on screen */
#define DISPLAY_LABEL_STATE_LINE 0
#define DISPLAY_STATE_LINE 1
#define DISPLAY_LABEL_CURRENT_LINE 2
#define DISPLAY_CURRENT_LINE 3
#define DISPLAY_CURRENT_DIGITS 4 /* the figure is cut at 9999 */

static bool shownRunning = false;
static uint16_t shownMa = 0;
static uint32_t shownMs = 0;

static void showState(void)
{
	oled_text(0, DISPLAY_STATE_LINE, running ? "RUNNING" : "IDLE", 10);
}

static void showCurrent(uint16_t ma)
{
	char text[DISPLAY_CURRENT_DIGITS + 1];

	utoa(ma > 9999U ? 9999U : ma, text, 10);
	oled_text(0, DISPLAY_CURRENT_LINE, text, DISPLAY_CURRENT_DIGITS);
}

/* Draw the fixed labels and the idle values. */
static void displayInit(void)
{
	if (!oled_begin(0x3C))
	{
		return;
	}

	oled_text(0, DISPLAY_LABEL_STATE_LINE, "STATE:", 6);
	oled_text(0, DISPLAY_LABEL_CURRENT_LINE, "CURRENT:", 8);
	oled_text(DISPLAY_CURRENT_DIGITS + 1, DISPLAY_CURRENT_LINE, "MA", 2);
	showState();
	showCurrent(0);
}

/*
 * Redraw only what changed. The state is drawn when it flips. The current is
 * drawn at most every DISPLAY_PERIOD_MS and is 0 while the robot is idle, so
 * the I2C bus stays free for the IMU during a run.
 */
static void updateDisplay(void)
{
	bool stateChanged = running != shownRunning;

	if (stateChanged)
	{
		shownRunning = running;
		showState();
	}

	uint16_t ma = running ? (uint16_t)lroundf(currentMa) : 0;

	if ((stateChanged || clock_millis() - shownMs >= DISPLAY_PERIOD_MS) && ma != shownMa)
	{
		shownMa = ma;
		shownMs = clock_millis();
		showCurrent(ma);
	}
}

/* ---- IMU ---- */

static void readImu(void)
{
	angleDeg = imu_getPitch() * RADIANS_TO_DEGREES;
	rateDegPerSecond = imu_getGyroY() * RADIANS_TO_DEGREES;
	yawRateDegPerSecond = yawSign * imu_getGyroZ() * RADIANS_TO_DEGREES;
}

static bool refreshImuAngle(void)
{
	uint8_t emptyReads = 0;

	for (uint8_t attempts = 0; attempts < 40 && emptyReads < 2; attempts++)
	{
		if (imu_dataAvailable())
		{
			emptyReads = 0;
		}
		else
		{
			emptyReads++;
		}
	}

	uint8_t freshPackets = 0;
	uint32_t startMs = clock_millis();

	while (clock_millis() - startMs < IMU_FRESH_WAIT_MS)
	{
		if (imu_dataAvailable())
		{
			readImu();
			freshPackets++;
		}
	}

	return freshPackets >= IMU_MIN_FRESH_PACKETS;
}

/* ---- Start, stop and calibration ---- */

static void stopRobot(void)
{
	running = false;
	driveMotors(0.0f, 0.0f);
	wdt_disable();
	enterLowPower();
	sendState();
}

static void startRobot(void)
{
	enterRunPower();

	if (!refreshImuAngle())
	{
		PRINTLN("E,no IMU data, not starting");
		if (!running)
		{
			enterLowPower();
		}
		return;
	}

	if (uprightValid)
	{
		float away = wrapTo180(angleDeg - uprightDeg);

		if (fabsf(away) > START_MAX_TILT_DEG)
		{
			PRINT("E,tilted ");
			uart_putFloat(away, 1);
			PRINTLN(" deg from upright, not starting");
			if (!running)
			{
				enterLowPower();
			}
			return;
		}

		originDeg = uprightDeg;
	}
	else
	{
		originDeg = angleDeg;
		PRINTLN("E,no CAL saved, the angle now is upright");
	}

	runStartMs = clock_millis();
	yawRunawaySteps = 0;
	lastYawCorrection = 0.0f;
	lastErrorDeg = 0.0f;
	currentMa = sampleCurrentMa();
	lastStepUs = clock_micros();
	lastTelemetryMs = clock_millis();
	running = true;
	startTimer2();
	wdt_enable(WDTO_250MS); /* watchdog: if the loop hangs for 250 ms the board resets and the motors go off */
	sendState();
}

static void calibrateUpright(void)
{
	if (running)
	{
		PRINTLN("E,stop first, then hold the robot upright and still, then CAL");
		return;
	}

	enterRunPower();

	if (!refreshImuAngle())
	{
		PRINTLN("E,no IMU data, try CAL again");
		enterLowPower();
		return;
	}

	uprightDeg = angleDeg;
	uprightValid = true;
	saveUpright(uprightDeg);
	PRINT("E,upright saved: ");
	uart_putFloat(uprightDeg, 2);
	PRINTLN(" deg");
	enterLowPower();
}

/* ---- Control ---- */

static float yawStep(void)
{
	if (kyp <= 0.0f)
	{
		return 0.0f;
	}

	bool atLimit = fabsf(lastYawCorrection) >= YAW_LIMIT - 0.5f;

	if (atLimit && fabsf(yawRateDegPerSecond) > YAW_RUNAWAY_DEG_PER_SECOND)
	{
		yawRunawaySteps++;
	}
	else
	{
		yawRunawaySteps = 0;
	}

	if (yawRunawaySteps > YAW_RUNAWAY_STEPS)
	{
		kyp = 0.0f;
		yawRunawaySteps = 0;
		lastYawCorrection = 0.0f;
		PRINTLN("E,yaw correction off: at its limit and still turning, try YAWSIGN=1");
		sendExtras();
		return 0.0f;
	}

	return clampFloat(kyp * -yawRateDegPerSecond, -YAW_LIMIT, YAW_LIMIT);
}

static void controlStep(float dt)
{
	(void)dt; /* kept from the sketch: the PD law does not use the step time */

	float error = wrapTo180(angleDeg - (originDeg + targetOffset));
	float tiltFromOrigin = wrapTo180(angleDeg - originDeg);

	/* A fall never leaves the wheels spinning. */
	if (cutoffDeg > 0.0f && fabsf(tiltFromOrigin) > cutoffDeg)
	{
		PRINT("E,fell, tilt ");
		uart_putFloat(tiltFromOrigin, 1);
		PRINTLN(" deg, motors off");
		stopRobot();
		return;
	}

	/* Hard time limit: works even when the serial link is gone. */
	if (runMaxMs > 0 && clock_millis() - runStartMs > runMaxMs)
	{
		PRINTLN("E,run time limit, motors off");
		stopRobot();
		return;
	}

	float output = kp * error + kd * rateDegPerSecond;
	output = clampFloat(output, -(float)PWM_MAX, (float)PWM_MAX);

	float yawCorrection = yawStep();

	lastErrorDeg = error;
	lastYawCorrection = yawCorrection;
	driveMotors(output, yawCorrection);

	currentMa += (sampleCurrentMa() - currentMa) * CURRENT_FILTER_ALPHA;
}

static void controlTick(void)
{
	uint32_t nowUs = clock_micros();
	float dt = (float)(nowUs - lastStepUs) * 1.0e-6f;
	lastStepUs = nowUs;

	for (uint8_t polls = 0; polls < IMU_POLLS_PER_TICK; polls++)
	{
		if (!imu_dataAvailable())
		{
			break;
		}
		readImu();
	}

	controlStep(fminf(dt, MAX_STEP_SECONDS));
}

/* ---- Serial commands ---- */

static void handleLine(const char *line)
{
	if (strcmp_P(line, PSTR("START")) == 0)
	{
		startRobot();
		return;
	}
	if (strcmp_P(line, PSTR("STOP")) == 0)
	{
		stopRobot();
		return;
	}
	if (strcmp_P(line, PSTR("CAL")) == 0)
	{
		calibrateUpright();
		return;
	}

	if (strcmp_P(line, PSTR("?")) == 0)
	{
		sendGains();
		sendExtras();
		sendSigns();
		sendState();
		PRINT("E,TO=");
		uart_putFloat(targetOffset, 2);
		uart_newline();
		return;
	}

	if (strncmp_P(line, PSTR("RUN="), 4) == 0)
	{
		runMaxMs = (uint32_t)(fmaxf((float)atof(line + 4), 0.0f) * 1000.0f);
		sendSigns();
		return;
	}
	if (strncmp_P(line, PSTR("DIR="), 4) == 0)
	{
		driveSign = atof(line + 4) < 0.0 ? -1.0f : 1.0f;
		sendSigns();
		return;
	}
	if (strncmp_P(line, PSTR("CUT="), 4) == 0)
	{
		cutoffDeg = fmaxf((float)atof(line + 4), 0.0f);
		sendSigns();
		return;
	}

	if (strncmp_P(line, PSTR("KP="), 3) == 0)
	{
		kp = fmaxf((float)atof(line + 3) * INV_GAIN_SCALE, 0.0f);
	}
	else if (strncmp_P(line, PSTR("KD="), 3) == 0)
	{
		kd = fmaxf((float)atof(line + 3) * INV_GAIN_SCALE, 0.0f);
	}
	else if (strncmp_P(line, PSTR("GA="), 3) == 0)
	{
		gainA = clampFloat((float)atof(line + 3) * INV_GAIN_SCALE, 0.0f, GAIN_MOTOR_MAX);
	}
	else if (strncmp_P(line, PSTR("GB="), 3) == 0)
	{
		gainB = clampFloat((float)atof(line + 3) * INV_GAIN_SCALE, 0.0f, GAIN_MOTOR_MAX);
	}
	else if (strncmp_P(line, PSTR("TO="), 3) == 0)
	{
		targetOffset = clampFloat((float)atof(line + 3) * INV_GAIN_SCALE, -TARGET_MAX_DEG, TARGET_MAX_DEG);
		PRINT("E,TO=");
		uart_putFloat(targetOffset, 2);
		uart_newline();
		return;
	}
	else if (strncmp_P(line, PSTR("YP="), 3) == 0)
	{
		kyp = fmaxf((float)atof(line + 3) * INV_GAIN_SCALE, 0.0f);
	}
	else if (strncmp_P(line, PSTR("YAWSIGN="), 8) == 0)
	{
		yawSign = atof(line + 8) < 0.0 ? -1.0f : 1.0f;
	}
	else
	{
		return;
	}

	sendGains();
	sendExtras();
}

static void readSerial(void)
{
	while (uart_available())
	{
		char received = (char)uart_read();

		if (received == '\r')
		{
			continue;
		}

		if (received == '\n')
		{
			lineBuffer[lineLength] = '\0';

			if (lineLength > 0)
			{
				handleLine(lineBuffer);
			}

			lineLength = 0;
		}
		else if (lineLength < LINE_BUFFER_SIZE - 1)
		{
			lineBuffer[lineLength++] = (char)toupper((unsigned char)received);
		}
	}
}

/* ---- Startup and main loop ---- */

int main(void)
{
	wdt_disable();

	clock_init(); /* Timer0: millis/micros time base and motor PWM */
	DDRD |= _BV(PD5) | _BV(PD6) | _BV(PD7); /* D5, D6, D7 */
	DDRB |= _BV(PB0) | _BV(PB4) | _BV(PB5); /* D8, D12, D13 */
	driveMotors(0.0f, 0.0f);

	uart_init(SERIAL_BAUD);
	loadUpright();

	if (!imu_begin(0x4B))
	{
		while (1)
		{
			PRINTLN("E,BNO085 not found at 0x4B. Check SDA, SCL, power, PS0 and PS1 = GND");
			_delay_ms(1000);
		}
	}

	imu_enableGameRotationVector(IMU_REPORT_MS);
	imu_enableGyro(IMU_REPORT_MS);

	displayInit();

	power_spi_disable();
	power_timer1_disable();

	sendGains();
	sendExtras();
	sendSigns();
	stopRobot();

	while (1)
	{
		readSerial();

		if (running)
		{
			wdt_reset();

			if (tickPending)
			{
				tickPending = false;
				controlTick();
			}

			sendTelemetry();
		}

		updateDisplay();
		sleepUntilWork();
	}
}
