/**
 *******************************************************************************
 * @file:  ws2812b_hal_pwm.h
 * @brief: WS2812B functions: abstracting STM32 HAL: PWM.
 *******************************************************************************
 * @note:
 * Based on Phil's Lab "STM32 + RGB LEDs Firmware Tutorial (TIM + DMA) - Phil's
 * Lab #136" (https://youtu.be/MqbJTj0Cw6o).
 *******************************************************************************
 */

#ifndef MOMENTUM__WS2812B_HAL_PWM_H
#define MOMENTUM__WS2812B_HAL_PWM_H

/** Includes. *****************************************************************/

#include "stm32l4xx_hal.h"

/** STM32 port and pin configs. ***********************************************/

extern TIM_HandleTypeDef htim1;

// PWM timer channel.
#define WS2812B_TIM_INSTANCE TIM1
#define WS2812B_TIM htim1
#define WS2812B_TIM_CHANNEL TIM_CHANNEL_1

/** Definitions. **************************************************************/

#define LED_COUNT 1

// Based on 80 MHz peripheral clock at 3-1 prescaler and 25-1 ARR:
// 80 MHz / (3 * 25) = ~1.067 MHz, 0.9375 us bit period (37.5 ns per tick).
// See README.md calculations.
#define WS2812B_LO_VAL_DUTY 8      // 0.3 us.
#define WS2812B_HI_VAL_DUTY 16     // 0.6 us.
#define WS2812B_RST_VAL_PERIODS 40 // 37.5 us.
#define WS2812B_BITS_PER_LED 24    // (8 * 3 = 24) 1 byte per R, G and B value.

#define WS2812B_DMA_BUF_LEN                                                    \
  ((uint16_t)((LED_COUNT * WS2812B_BITS_PER_LED) + WS2812B_RST_VAL_PERIODS))

/** Public types. *************************************************************/

/**
 * @brief  Union for representing WS2812B LED color data.
 *
 * This union is designed to store and manipulate the color data for a single
 * WS2812B LED. The color data can be accessed either as individual RGB
 * components (red, green, blue) or as a combined 32-bit value.
 *
 * The structure within the union allows for easy manipulation of the red,
 * green, and blue color channels individually, while the `data` field provides
 * a way to handle the entire 24-bit color value as a single unit.
 *
 * The byte layout of the `data` field (little-endian) is `0x00BBRRGG`:
 * - Bits [7:0]: G (Green channel).
 * - Bits [15:8]: R (Red channel).
 * - Bits [23:16]: B (Blue channel).
 *
 * Each channel is sent to the WS2812B most to least significant bit, in the
 * order G7..G0, R7..R0, B7..B0.
 *
 * Usage example:
 * @code
 * ws2812b_led_data_t led;
 *
 * // Set individual color components.
 * led.colour.r = 255; // Max red intensity.
 * led.colour.g = 128; // Half green intensity.
 * led.colour.b = 64;  // Quarter blue intensity.
 *
 * // Alternatively, set the entire color using the data field.
 * led.data = 0x40FF80; // 0x00BBRRGG, RGB color: (255, 128, 64).
 * @endcode
 */
typedef union {
  struct {
    uint8_t g;
    uint8_t r;
    uint8_t b;
  } colour;

  uint32_t data;

} ws2812b_led_data_t;

/** Public variables. *********************************************************/

extern ws2812b_led_data_t led_data[LED_COUNT];   // Stores individual LED data.
extern uint16_t dma_buffer[WS2812B_DMA_BUF_LEN]; // Stores duty cycle values.
extern volatile uint8_t dma_complete_flag;       // Flag for DMA send complete.

/** Public functions. *********************************************************/

/**
 * @brief  Initializes the WS2812B LED control system.
 *
 * @return HAL_StatusTypeDef: status of initialization.
 */
HAL_StatusTypeDef ws2812b_init(void);

/**
 * @brief  Sets the color of a specific WS2812B LED.
 *
 * @param index The index of the LED in the array (0-based index).
 * @param r The red component of the color (0-255).
 * @param g The green component of the color (0-255).
 * @param b The blue component of the color (0-255).
 *
 * Example Usage:
 * @code
 * // Set the first LED to bright red.
 * ws2812b_set_colour(0, 255, 0, 0);
 *
 * // Set the second LED to green.
 * ws2812b_set_colour(1, 0, 255, 0);
 * @endcode
 */
void ws2812b_set_colour(uint8_t index, uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief  Updates the WS2812B LEDs with the latest color data.
 *
 * @return HAL_StatusTypeDef: status of the operation.
 */
HAL_StatusTypeDef ws2812b_update(void);

/**
 * @brief  Callback function to handle the completion of WS2812B data transfer.
 *
 * Example usage within `HAL_TIM_PWM_PulseFinishedCallback()`:
 * @code
 * void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {
 *   ws2812b_callback();
 * }
 * @endcode
 */
void ws2812b_callback(void);

#endif
