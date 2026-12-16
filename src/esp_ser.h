/* esp_ser.h - UART0 ESP8285 AT tap: first 64 bytes per command, split IN/OUT */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ESP_SER_IN
#define ESP_SER_IN  0
#endif
#ifndef ESP_SER_OUT
#define ESP_SER_OUT 1
#endif

void esp_ser_init(void);
void esp_ser_log_out(const uint8_t *data, size_t len); /* RP -> ESP */
void esp_ser_log_in(const uint8_t *data, size_t len);  /* ESP -> RP */
void esp_ser_poll(uint32_t now_ms); /* flush pending line after idle, call from main loop */

uint32_t esp_ser_last_seq(int dir);
size_t esp_ser_get(int dir, uint32_t want_seq, char *out, size_t out_size);
uint32_t esp_ser_bps(int dir);
uint32_t esp_ser_total(int dir);
float esp_ser_pct(int dir);
uint32_t esp_ser_ok_cnt(void);
uint32_t esp_ser_err_cnt(void);
float esp_ser_err_pct(void);

#ifdef __cplusplus
}
#endif
