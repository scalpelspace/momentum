/*******************************************************************************
 * @file can_handlers.c
 * @brief Custom CAN handlers.
 *******************************************************************************
 */

/** Includes. *****************************************************************/

#include "can.h"
#include "configuration.h"
#include "rtc.h"
#include "ublox_hal_uart.h"
#include "ws2812b_hal_pwm.h"

/** Private functions. ********************************************************/

static void can_rx_datetime_get(const can_header_t *header,
                                const uint8_t *data) {
  RTC_DateTypeDef sDate = {0};
  RTC_TimeTypeDef sTime = {0};

  // NOTE: Time must be read before date on STM32 HAL to unlock the shadow
  // registers correctly - reading date first can latch stale values.
  HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
  HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

  const can_message_t *msg =
      &mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_DATETIME_RESPONSE];
  const uint32_t values[] = {
      sDate.Year,  sDate.Month,   sDate.Date,    sDate.WeekDay,
      sTime.Hours, sTime.Minutes, sTime.Seconds,
  };

  can_send_message_raw32(&HCAN, msg, values);
}

static void can_rx_gnss_utc_get(const can_header_t *header,
                                const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_GNSS_UTC_RESPONSE];
  const uint32_t values[] = {
      gnss_data.year, gnss_data.month,  gnss_data.day,
      gnss_data.hour, gnss_data.minute, gnss_data.second,
  };

  can_send_message_raw32(&HCAN, msg, values);
}

static void can_rx_rgb_led_set(const can_header_t *header,
                               const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_RGB_LED_SET];
  const uint8_t r = (uint8_t)decode_signal(&msg->signals[0], data);
  const uint8_t g = (uint8_t)decode_signal(&msg->signals[1], data);
  const uint8_t b = (uint8_t)decode_signal(&msg->signals[2], data);
  ws2812b_set_colour(0, r, g, b);
  ws2812b_update();
}

static void can_rx_version_get(const can_header_t *header,
                               const uint8_t *data) {
  const can_message_t *msg =
      &mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_VERSION_RESPONSE];
  const uint32_t values[] = {
      MOMENTUM_VERSION_MAJOR,
      MOMENTUM_VERSION_MINOR,
      MOMENTUM_VERSION_PATCH,
      MOMENTUM_VERSION_IDENTIFIER,
  };

  can_send_message_raw32(&HCAN, msg, values);
}

/** Public functions. *********************************************************/

void can_handlers_register(void) {
  mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_DATETIME_GET].rx_handler =
      can_rx_datetime_get;
  mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_GNSS_UTC_GET].rx_handler =
      can_rx_gnss_utc_get;
  mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_RGB_LED_SET].rx_handler =
      can_rx_rgb_led_set;
  mod_dbc_messages[MOMENTUM_CAN_DBC_IDX_VERSION_GET].rx_handler =
      can_rx_version_get;
}
