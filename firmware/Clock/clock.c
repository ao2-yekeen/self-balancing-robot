/*
 * Time base on Timer0, following the Arduino core (wiring.c): Timer0 overflows
 * every 64 * 256 cycles, and the leftover microseconds of each overflow are
 * accumulated so millis stays exact.
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>
#include "clock.h"

#define PRESCALER          64UL
#define CYCLES_PER_US      (F_CPU / 1000000UL)
#define US_PER_OVERFLOW    (PRESCALER * 256UL / CYCLES_PER_US)   /* 1024 us at 16 MHz */
#define MILLIS_INC         (US_PER_OVERFLOW / 1000UL)            /* whole ms per overflow */
#define FRACT_INC          ((US_PER_OVERFLOW % 1000UL) >> 3)     /* leftover, in 8 us units */
#define FRACT_MAX          (1000UL >> 3)

static volatile uint32_t overflowCount;
static volatile uint32_t millisCount;
static volatile uint8_t  millisFraction;

ISR(TIMER0_OVF_vect)
{
	uint32_t m = millisCount;
	uint8_t f = millisFraction;

	m += MILLIS_INC;
	f += FRACT_INC;

	if (f >= FRACT_MAX)
	{
		f -= FRACT_MAX;
		m += 1;
	}

	millisFraction = f;
	millisCount = m;
	overflowCount++;
}

void clock_init(void)
{
	TCCR0A = _BV(WGM01) | _BV(WGM00);   /* fast PWM, outputs not connected yet */
	TCCR0B = _BV(CS01) | _BV(CS00);     /* prescaler 64 */
	TIMSK0 = _BV(TOIE0);
	sei();
}

uint32_t clock_millis(void)
{
	uint32_t m;

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
	{
		m = millisCount;
	}

	return m;
}

uint32_t clock_micros(void)
{
	uint32_t m;
	uint8_t t;

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
	{
		m = overflowCount;
		t = TCNT0;

		/* An overflow that happened while interrupts were off is not counted yet. */
		if ((TIFR0 & _BV(TOV0)) && t < 255)
		{
			m++;
		}
	}

	return ((m << 8) + t) * (PRESCALER / CYCLES_PER_US);
}
