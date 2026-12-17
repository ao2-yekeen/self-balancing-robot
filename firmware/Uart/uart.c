/*
 * UART0 driver following the Arduino core (HardwareSerial): 64-byte ring
 * buffers, a receive interrupt that fills one and a data-register-empty
 * interrupt that drains the other.
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdlib.h>
#include <util/atomic.h>
#include "uart.h"

#define RX_SIZE 64
#define TX_SIZE 64
#define FLOAT_PRINT_MAX 4294967040.0f   /* largest float that fits an unsigned long */

static volatile uint8_t rxBuffer[RX_SIZE];
static volatile uint8_t rxHead;
static volatile uint8_t rxTail;

static volatile uint8_t txBuffer[TX_SIZE];
static volatile uint8_t txHead;
static volatile uint8_t txTail;

ISR(USART_RX_vect)
{
	if (UCSR0A & _BV(UPE0))
	{
		(void)UDR0;                 /* parity error: read and drop the byte */
		return;
	}

	uint8_t c = UDR0;
	uint8_t next = (uint8_t)((rxHead + 1) % RX_SIZE);

	/* When the buffer is full the byte is lost. */
	if (next != rxTail)
	{
		rxBuffer[rxHead] = c;
		rxHead = next;
	}
}

ISR(USART_UDRE_vect)
{
	UDR0 = txBuffer[txTail];
	txTail = (uint8_t)((txTail + 1) % TX_SIZE);

	if (txHead == txTail)
	{
		UCSR0B &= (uint8_t)~_BV(UDRIE0);  /* nothing left to send */
	}
}

/* Double speed mode, as the Arduino core uses: UBRR = (F_CPU / 4 / baud - 1) / 2. */
void uart_init(uint32_t baud)
{
	UCSR0A = _BV(U2X0);
	UBRR0 = (uint16_t)((F_CPU / 4UL / baud - 1UL) / 2UL);
	UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
	UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
}

uint8_t uart_available(void)
{
	return (uint8_t)((RX_SIZE + rxHead - rxTail) % RX_SIZE);
}

int16_t uart_read(void)
{
	if (rxHead == rxTail)
	{
		return -1;
	}

	uint8_t c = rxBuffer[rxTail];
	rxTail = (uint8_t)((rxTail + 1) % RX_SIZE);

	return c;
}

void uart_putc(char c)
{
	uint8_t next = (uint8_t)((txHead + 1) % TX_SIZE);

	while (next == txTail)
	{
		/* buffer full: the interrupt makes room */
	}

	txBuffer[txHead] = (uint8_t)c;

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
	{
		txHead = next;
		UCSR0B |= _BV(UDRIE0);
	}
}

void uart_puts(const char *s)
{
	while (*s)
	{
		uart_putc(*s++);
	}
}

void uart_puts_P(const char *s)
{
	char c;

	while ((c = (char)pgm_read_byte(s++)) != '\0')
	{
		uart_putc(c);
	}
}

void uart_newline(void)
{
	uart_putc('\r');
	uart_putc('\n');
}

void uart_putInt(int32_t value)
{
	char buf[12];

	ltoa(value, buf, 10);
	uart_puts(buf);
}

void uart_putUint(uint32_t value)
{
	char buf[11];

	ultoa(value, buf, 10);
	uart_puts(buf);
}

/* Same method as Arduino's Print::printFloat: round, print the whole part, then one decimal at a time. */
void uart_putFloat(float value, uint8_t digits)
{
	if (isnan(value))
	{
		uart_puts_P(PSTR("nan"));
		return;
	}

	if (isinf(value))
	{
		uart_puts_P(PSTR("inf"));
		return;
	}

	if (value > FLOAT_PRINT_MAX || value < -FLOAT_PRINT_MAX)
	{
		uart_puts_P(PSTR("ovf"));
		return;
	}

	if (value < 0.0f)
	{
		uart_putc('-');
		value = -value;
	}

	float rounding = 0.5f;

	for (uint8_t i = 0; i < digits; i++)
	{
		rounding /= 10.0f;
	}

	value += rounding;

	uint32_t whole = (uint32_t)value;
	float remainder = value - (float)whole;

	uart_putUint(whole);

	if (digits > 0)
	{
		uart_putc('.');
	}

	while (digits-- > 0)
	{
		remainder *= 10.0f;
		uint8_t digit = (uint8_t)remainder;
		uart_putc((char)('0' + digit));
		remainder -= digit;
	}
}
