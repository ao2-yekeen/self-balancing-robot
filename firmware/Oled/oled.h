/**
 * @file oled.h
 * @brief Text driver for a 128x64 SSD1306 OLED on the I2C bus.
 *
 * The screen holds 4 lines of 10 characters. The font is 5x7 pixels, drawn at
 * twice the size (12x16 pixels per character). It covers A-Z, 0-9, space and . - : = (lowercase letters are shown as
 * uppercase, anything else as a space).
 *
 * The display is optional. If it is not found, or stops answering, every
 * call does nothing, so the rest of the program is not affected.
 */
#ifndef OLED_H
#define OLED_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialise the display and clear it.
 *
 * The I2C bus must already be initialised (imu_begin does this).
 *
 * @param address 7-bit I2C address of the display (0x3C).
 * @return true if the display answered, false otherwise.
 */
bool oled_begin(uint8_t address);

/**
 * @brief Draw text on one line, padding the field with spaces.
 *
 * Characters beyond @p width are cut off. A shorter string is followed by
 * spaces, so the previous text in the field is fully overwritten.
 *
 * @param x     First character column (0 to 9).
 * @param line  Text line (0 to 3).
 * @param text  Zero-terminated string.
 * @param width Field width in characters.
 */
void oled_text(uint8_t x, uint8_t line, const char *text, uint8_t width);

#endif /* OLED_H */
