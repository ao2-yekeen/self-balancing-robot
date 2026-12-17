/**
 * @file clock.h
 * @brief Millisecond and microsecond time base on Timer0.
 *
 * Timer0 runs in fast PWM mode with a prescaler of 64, the same setup as the
 * Arduino core. Its compare outputs OC0A (PD6) and OC0B (PD5) can therefore
 * also produce PWM at about 976 Hz.
 *
 * Time only advances while the Timer0 overflow interrupt (TOIE0) is enabled.
 */
#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>

/** @brief Start Timer0 with its overflow interrupt and enable interrupts globally. */
void clock_init(void);

/** @brief Milliseconds since clock_init(). Wraps after about 49 days. */
uint32_t clock_millis(void);

/** @brief Microseconds since clock_init(), in 4 µs steps. Wraps after about 71 minutes. */
uint32_t clock_micros(void);

#endif /* CLOCK_H */
