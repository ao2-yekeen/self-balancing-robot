/**
 * @file uart.h
 * @brief Interrupt-driven UART0 with receive and transmit buffers.
 *
 * Works like the Arduino Serial object: received bytes are buffered by an
 * interrupt, and sent bytes are queued so printing rarely blocks. Frame
 * format is 8 data bits, no parity, 1 stop bit. Lines end with "\r\n".
 *
 * The send functions must be called with interrupts enabled.
 */
#ifndef UART_H
#define UART_H

#include <stdint.h>

/**
 * @brief Configure UART0 and enable receive and transmit.
 * @param baud Baud rate, for example 9600.
 */
void uart_init(uint32_t baud);

/** @brief Number of received bytes waiting to be read. */
uint8_t uart_available(void);

/**
 * @brief Take the next received byte.
 * @return The byte (0 to 255), or -1 if nothing is waiting.
 */
int16_t uart_read(void);

/** @brief Queue one character for sending. Waits if the send buffer is full. */
void uart_putc(char c);

/** @brief Send a string from RAM. */
void uart_puts(const char *s);

/** @brief Send a string from flash, written as uart_puts_P(PSTR("text")). */
void uart_puts_P(const char *s);

/** @brief Send "\r\n". */
void uart_newline(void);

/** @brief Send a signed integer in decimal. */
void uart_putInt(int32_t value);

/** @brief Send an unsigned integer in decimal. */
void uart_putUint(uint32_t value);

/**
 * @brief Send a float with a fixed number of decimals, rounded.
 *
 * Prints "nan", "inf" or "ovf" for values that cannot be shown.
 *
 * @param value  Value to send.
 * @param digits Digits after the decimal point.
 */
void uart_putFloat(float value, uint8_t digits);

#endif /* UART_H */
