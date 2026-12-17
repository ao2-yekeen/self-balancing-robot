#include <avr/pgmspace.h>
#include "../I2c/i2c.h"
#include "oled.h"

/* Each font pixel is drawn as a 2x2 block, so a character is 12 pixels wide and 16 high. */
#define OLED_COLUMNS    10U /* characters per line */
#define OLED_LINES      4U
#define CHAR_WIDTH      12U /* (5 glyph columns plus 1 gap) x 2 */
#define GLYPH_COLUMNS   5U

#define CONTROL_COMMAND 0x00
#define CONTROL_DATA    0x40

static bool present = false;
static uint8_t oledAddr = 0;

/* Characters in the same order as the font table below. */
static const char FONT_CHARS[] PROGMEM = " .-:=0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";

/* 5 column bytes per character, bit 0 is the top pixel. */
static const uint8_t FONT[][GLYPH_COLUMNS] PROGMEM = {
	{0x00, 0x00, 0x00, 0x00, 0x00}, /* space */
	{0x00, 0x60, 0x60, 0x00, 0x00}, /* . */
	{0x08, 0x08, 0x08, 0x08, 0x08}, /* - */
	{0x00, 0x36, 0x36, 0x00, 0x00}, /* : */
	{0x14, 0x14, 0x14, 0x14, 0x14}, /* = */
	{0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 */
	{0x00, 0x42, 0x7F, 0x40, 0x00}, /* 1 */
	{0x42, 0x61, 0x51, 0x49, 0x46}, /* 2 */
	{0x21, 0x41, 0x45, 0x4B, 0x31}, /* 3 */
	{0x18, 0x14, 0x12, 0x7F, 0x10}, /* 4 */
	{0x27, 0x45, 0x45, 0x45, 0x39}, /* 5 */
	{0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 6 */
	{0x01, 0x71, 0x09, 0x05, 0x03}, /* 7 */
	{0x36, 0x49, 0x49, 0x49, 0x36}, /* 8 */
	{0x06, 0x49, 0x49, 0x29, 0x1E}, /* 9 */
	{0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A */
	{0x7F, 0x49, 0x49, 0x49, 0x36}, /* B */
	{0x3E, 0x41, 0x41, 0x41, 0x22}, /* C */
	{0x7F, 0x41, 0x41, 0x22, 0x1C}, /* D */
	{0x7F, 0x49, 0x49, 0x49, 0x41}, /* E */
	{0x7F, 0x09, 0x09, 0x09, 0x01}, /* F */
	{0x3E, 0x41, 0x49, 0x49, 0x7A}, /* G */
	{0x7F, 0x08, 0x08, 0x08, 0x7F}, /* H */
	{0x00, 0x41, 0x7F, 0x41, 0x00}, /* I */
	{0x20, 0x40, 0x41, 0x3F, 0x01}, /* J */
	{0x7F, 0x08, 0x14, 0x22, 0x41}, /* K */
	{0x7F, 0x40, 0x40, 0x40, 0x40}, /* L */
	{0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* M */
	{0x7F, 0x04, 0x08, 0x10, 0x7F}, /* N */
	{0x3E, 0x41, 0x41, 0x41, 0x3E}, /* O */
	{0x7F, 0x09, 0x09, 0x09, 0x06}, /* P */
	{0x3E, 0x41, 0x51, 0x21, 0x5E}, /* Q */
	{0x7F, 0x09, 0x19, 0x29, 0x46}, /* R */
	{0x46, 0x49, 0x49, 0x49, 0x31}, /* S */
	{0x01, 0x01, 0x7F, 0x01, 0x01}, /* T */
	{0x3F, 0x40, 0x40, 0x40, 0x3F}, /* U */
	{0x1F, 0x20, 0x40, 0x20, 0x1F}, /* V */
	{0x3F, 0x40, 0x38, 0x40, 0x3F}, /* W */
	{0x63, 0x14, 0x08, 0x14, 0x63}, /* X */
	{0x07, 0x08, 0x70, 0x08, 0x07}, /* Y */
	{0x61, 0x51, 0x49, 0x45, 0x43}  /* Z */
};

/* Send a write to the display. A failed write switches the display off for good. */
static bool send(const uint8_t *data, uint8_t len)
{
	if (!i2c_write(oledAddr, data, len))
	{
		present = false;
		return false;
	}

	return true;
}

static void command(uint8_t c)
{
	uint8_t frame[2] = {CONTROL_COMMAND, c};

	send(frame, sizeof(frame));
}

static void clearScreen(void)
{
	static const uint8_t window[] = {CONTROL_COMMAND, 0x21, 0, 127, 0x22, 0, 7};
	uint8_t chunk[17] = {CONTROL_DATA}; /* control byte followed by 16 zero bytes */

	send(window, sizeof(window));

	for (uint8_t i = 0; i < 64; i++)
	{
		send(chunk, sizeof(chunk));
	}
}

/* Position in the font table of a character. Unknown characters give the space. */
static uint8_t fontIndex(char c)
{
	if (c >= 'a' && c <= 'z')
	{
		c -= 32; /* lowercase -> uppercase */
	}

	for (uint8_t i = 0; i < sizeof(FONT_CHARS) - 1; i++)
	{
		if ((char)pgm_read_byte(&FONT_CHARS[i]) == c)
		{
			return i;
		}
	}

	return 0;
}

bool oled_begin(uint8_t address)
{
	static const uint8_t init[] = {
		0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
		0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
		0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
	};

	if (!i2c_write(address, 0, 0))
	{
		return false;
	}

	oledAddr = address;
	present = true;

	for (uint8_t i = 0; i < sizeof(init); i++)
	{
		command(init[i]);
	}

	clearScreen();

	return present;
}

/* Stretch the 4 low bits of a value to 8 bits, each bit twice as tall. */
static uint8_t doubleBits(uint8_t nibble)
{
	uint8_t result = 0;

	for (uint8_t i = 0; i < 4; i++)
	{
		if (nibble & _BV(i))
		{
			result |= (uint8_t)(3U << (2 * i));
		}
	}

	return result;
}

/*
 * A line is two display pages (top and bottom half). For each page, one
 * transaction selects the window and a second sends every glyph column of the
 * field, each column twice.
 */
void oled_text(uint8_t x, uint8_t line, const char *text, uint8_t width)
{
	if (!present || x >= OLED_COLUMNS || line >= OLED_LINES)
	{
		return;
	}

	if (width > OLED_COLUMNS - x)
	{
		width = OLED_COLUMNS - x;
	}

	if (width == 0)
	{
		return;
	}

	uint8_t firstColumn = x * CHAR_WIDTH;
	uint8_t data[1 + OLED_COLUMNS * CHAR_WIDTH];
	uint8_t indexes[OLED_COLUMNS];

	for (uint8_t i = 0; i < width; i++)
	{
		indexes[i] = *text ? fontIndex(*text++) : 0;
	}

	for (uint8_t half = 0; half < 2; half++)
	{
		uint8_t page = (uint8_t)(line * 2 + half);
		uint8_t window[] = {
			CONTROL_COMMAND,
			0x21, firstColumn, (uint8_t)(firstColumn + width * CHAR_WIDTH - 1),
			0x22, page, page
		};
		uint8_t n = 0;

		data[n++] = CONTROL_DATA;

		for (uint8_t i = 0; i < width; i++)
		{
			for (uint8_t col = 0; col < GLYPH_COLUMNS + 1; col++)
			{
				uint8_t bits = col < GLYPH_COLUMNS ? pgm_read_byte(&FONT[indexes[i]][col]) : 0; /* last column is the gap */
				uint8_t stretched = doubleBits(half ? (uint8_t)(bits >> 4) : (uint8_t)(bits & 0x0F));

				data[n++] = stretched;
				data[n++] = stretched;
			}
		}

		if (!send(window, sizeof(window)) || !send(data, n))
		{
			return;
		}
	}
}
