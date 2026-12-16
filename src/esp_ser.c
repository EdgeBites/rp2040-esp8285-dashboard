/* esp_ser.c - UART0 AT tap with 2 rings (IN/OUT), first 64 bytes per command.
 * Line-oriented: accumulates bytes until \n, truncates to 64, sanitizes.
 * Also emits on overflow (>64 before \n) and on idle timeout for binary payloads.
 */
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include "dash_api.h"
#include "esp_ser.h"

#define ESP_SER_CAP 64
#define ESP_SER_LINE_MAX 96
#define ESP_SER_IDLE_MS 10

#include <pico/sync.h>

typedef struct {
    uint32_t seq;
    char text[ESP_SER_LINE_MAX + 1];
    uint8_t len;
    bool valid;
} esp_slot_t;

static esp_slot_t s_in_slots[ESP_SER_CAP];
static esp_slot_t s_out_slots[ESP_SER_CAP];
static volatile uint32_t s_in_next_seq = 1;
static volatile uint32_t s_out_next_seq = 1;

/* Single core, single context: tap writers (esp_ser_poll, esp_at_send) and
 * readers (HTTP handlers) all run on the main loop — no locking needed.
 * (The former save_and_disable_interrupts lock with a shared save slot
 * deadlocked under nesting and starved USB.) */
static inline void esp_lock(void) {}
static inline void esp_unlock(void) {}

/* line assembly buffers */
static char s_in_buf[ESP_SER_LINE_MAX + 1];
static int s_in_pos = 0;
static bool s_in_overflow = false;
static uint32_t s_in_last_ms = 0;

static char s_out_buf[ESP_SER_LINE_MAX + 1];
static int s_out_pos = 0;
static bool s_out_overflow = false;
static uint32_t s_out_last_ms = 0;

/* stats: total bytes and B/s window */
static volatile uint32_t s_in_bytes_total = 0;
static volatile uint32_t s_out_bytes_total = 0;
static volatile uint32_t s_in_win_bytes = 0;
static volatile uint32_t s_out_win_bytes = 0;
static uint32_t s_win_start_ms = 0;
static volatile uint32_t s_in_bps = 0;
static volatile uint32_t s_out_bps = 0;
/* AT response counters (IN direction = ESP -> RP) */
static volatile uint32_t s_in_ok_cnt = 0;
static volatile uint32_t s_in_err_cnt = 0;
/* per-boot dedup for unique ERROR causes (once per distinct AT command) */
static char seen_err[8][64];
static uint8_t seen_n = 0;

void esp_ser_init(void) {
    memset(s_in_slots, 0, sizeof(s_in_slots));
    memset(s_out_slots, 0, sizeof(s_out_slots));
    s_in_next_seq = 1;
    s_out_next_seq = 1;
    s_in_pos = 0;
    s_out_pos = 0;
    s_in_overflow = false;
    s_out_overflow = false;
    s_in_last_ms = 0;
    s_out_last_ms = 0;
    s_in_bytes_total = 0;
    s_out_bytes_total = 0;
    s_in_win_bytes = 0;
    s_out_win_bytes = 0;
    s_win_start_ms = br_millis();
    s_in_bps = 0;
    s_out_bps = 0;
    s_in_ok_cnt = 0;
    s_in_err_cnt = 0;
    memset(seen_err, 0, sizeof(seen_err));
    seen_n = 0;
}

static inline char sanitize_byte(uint8_t b) {
    if (b >= 32 && b <= 126) return (char)b;
    if (b == 9) return ' '; /* tab -> space */
    return '.';
}

/* ------------------------------------------------------------------ */
/* Ring buffer for AT lines                                            */
/* ------------------------------------------------------------------ */

static void ring_append(int dir, const char *line, size_t len) {
    if (len == 0) return;
    if (len > ESP_SER_LINE_MAX) len = ESP_SER_LINE_MAX;
    // count exact AT responses "OK"/"ERROR" on IN (ESP -> RP) for error %
    if (dir == ESP_SER_IN) {
        if (len == 2 && line[0] == 'O' && line[1] == 'K') {
            esp_lock(); s_in_ok_cnt++; esp_unlock();
        } else if (len == 5 && memcmp(line, "ERROR", 5) == 0) {
            // CIPCLOSE when the link is already closed returns ERROR
            // ("link is not valid") — not a real AT error, ignore it.
            char last_out_txt[ESP_SER_LINE_MAX + 1] = "";
            uint32_t last_out = s_out_next_seq ? s_out_next_seq - 1 : 0;
            if (last_out) {
                for (int i = 0; i < ESP_SER_CAP; i++) {
                    if (s_out_slots[i].valid && s_out_slots[i].seq == last_out) {
                        strncpy(last_out_txt, s_out_slots[i].text, sizeof(last_out_txt)-1);
                        last_out_txt[sizeof(last_out_txt)-1] = '\0';
                        if (!strncmp(s_out_slots[i].text, "AT+CIPCLOSE", 11))
                            return; // expected, never count or log
                        break;
                    }
                }
            }
            // per-boot deduplication: only first occurrence of each distinct
            // failing AT command is counted and logged to normal log
            for (uint8_t i = 0; i < seen_n; i++) {
                if (!strncmp(seen_err[i], last_out_txt, sizeof(seen_err[i])-1))
                    return;
            }
            if (seen_n < 8) {
                strncpy(seen_err[seen_n], last_out_txt, sizeof(seen_err[0])-1);
                seen_err[seen_n][sizeof(seen_err[0])-1] = '\0';
                seen_n++;
            }
            extern void dash_vlog(char level, const char *tag, const char *fmt, ...);
            dash_vlog('W', "esp", "AT ERROR after: %s", last_out_txt[0] ? last_out_txt : "<no out>");
            esp_lock(); s_in_err_cnt++; esp_unlock();
        }
    }
    // Optional gate: if s_cfg.esp_ser disabled, still record? We respect flag at log entry, but keep this as unconditional if called.
    esp_slot_t *slots = (dir == ESP_SER_IN) ? s_in_slots : s_out_slots;
    volatile uint32_t *nextp = (dir == ESP_SER_IN) ? &s_in_next_seq : &s_out_next_seq;

    esp_lock();
    uint32_t seq = *nextp;
    int slot = -1;
    for (int i = 0; i < ESP_SER_CAP; i++) {
        if (!slots[i].valid) { slot = i; break; }
    }
    if (slot < 0) {
        uint32_t oldest = UINT32_MAX;
        for (int i = 0; i < ESP_SER_CAP; i++) {
            if (slots[i].valid && slots[i].seq < oldest) {
                oldest = slots[i].seq;
                slot = i;
            }
        }
    }
    if (slot >= 0) {
        slots[slot].seq = seq;
        memcpy(slots[slot].text, line, len);
        slots[slot].text[len] = '\0';
        slots[slot].len = (uint8_t)len;
        slots[slot].valid = true;
        (*nextp)++;
    }
    esp_unlock();
}

/* internal: process a single byte for given dir */
static void process_byte(int dir, uint8_t b) {
    char *buf;
    int *pos;
    bool *overflow;
    uint32_t *last;
    if (dir == ESP_SER_IN) {
        buf = s_in_buf; pos = &s_in_pos; overflow = &s_in_overflow; last = &s_in_last_ms;
    } else {
        buf = s_out_buf; pos = &s_out_pos; overflow = &s_out_overflow; last = &s_out_last_ms;
    }
    *last = br_millis();

    if (b == '\r') return;
    if (b == '\n') {
        if (*overflow) {
            /* truncated line already emitted on overflow, just reset */
            *pos = 0;
            *overflow = false;
            return;
        }
        if (*pos > 0) {
            ring_append(dir, buf, (size_t)*pos);
        }
        *pos = 0;
        *overflow = false;
        return;
    }
    if (*overflow) {
        /* ignore until next newline */
        return;
    }
    if (*pos < ESP_SER_LINE_MAX) {
        buf[*pos] = sanitize_byte(b);
        (*pos)++;
        /* don't emit yet; wait to see if more bytes come before newline */
    } else {
        /* pos == 64 and we got another byte before newline -> truncated */
        /* emit first 64 now */
        ring_append(dir, buf, ESP_SER_LINE_MAX);
        *overflow = true;
        /* keep pos at 64, will be reset on newline */
    }
}

void esp_ser_log_out(const uint8_t *data, size_t len) {
    if (!data || len == 0) return;
    if (!s_cfg.esp_ser) return;
    esp_lock();
    s_out_bytes_total += (uint32_t)len;
    s_out_win_bytes += (uint32_t)len;
    esp_unlock();
    for (size_t i = 0; i < len; i++) {
        process_byte(ESP_SER_OUT, data[i]);
    }
}

void esp_ser_log_in(const uint8_t *data, size_t len) {
    if (!data || len == 0) return;
    if (!s_cfg.esp_ser) return;
    esp_lock();
    s_in_bytes_total += (uint32_t)len;
    s_in_win_bytes += (uint32_t)len;
    esp_unlock();
    for (size_t i = 0; i < len; i++) {
        process_byte(ESP_SER_IN, data[i]);
    }
}

void esp_ser_poll(uint32_t now_ms) {
    if (!s_cfg.esp_ser) {
        s_in_bps = 0;
        s_out_bps = 0;
        return;
    }
    // 1s window B/s calc
    if (now_ms - s_win_start_ms >= 1000) {
        uint32_t dt = now_ms - s_win_start_ms;
        if (dt == 0) dt = 1;
        esp_lock();
        uint32_t in_win = s_in_win_bytes;
        uint32_t out_win = s_out_win_bytes;
        s_in_win_bytes = 0;
        s_out_win_bytes = 0;
        esp_unlock();
        s_in_bps = in_win * 1000u / dt;
        s_out_bps = out_win * 1000u / dt;
        s_win_start_ms = now_ms;
    }
    // flush pending partial lines after idle timeout (for binary payloads without newline)
    if (s_out_pos > 0 && !s_out_overflow && (now_ms - s_out_last_ms > ESP_SER_IDLE_MS)) {
        // emit pending as one entry (already truncated to 64)
        ring_append(ESP_SER_OUT, s_out_buf, (size_t)s_out_pos);
        s_out_pos = 0;
        s_out_last_ms = 0;
    }
    if (s_in_pos > 0 && !s_in_overflow && (now_ms - s_in_last_ms > ESP_SER_IDLE_MS)) {
        ring_append(ESP_SER_IN, s_in_buf, (size_t)s_in_pos);
        s_in_pos = 0;
        s_in_last_ms = 0;
    }
}

uint32_t esp_ser_last_seq(int dir) {
    if (dir == ESP_SER_IN) {
        return s_in_next_seq ? s_in_next_seq - 1 : 0;
    } else {
        return s_out_next_seq ? s_out_next_seq - 1 : 0;
    }
}

size_t esp_ser_get(int dir, uint32_t want_seq, char *out, size_t out_size) {
    if (!out || out_size == 0) return 0;
    esp_slot_t *slots = (dir == ESP_SER_IN) ? s_in_slots : s_out_slots;
    esp_lock();
    for (int i = 0; i < ESP_SER_CAP; i++) {
        if (slots[i].valid && slots[i].seq == want_seq) {
            size_t n = slots[i].len < out_size - 1 ? slots[i].len : out_size - 1;
            memcpy(out, slots[i].text, n);
            out[n] = '\0';
            esp_unlock();
            return n;
        }
    }
    esp_unlock();
    return 0;
}

uint32_t esp_ser_bps(int dir) {
    return dir == ESP_SER_IN ? s_in_bps : s_out_bps;
}
uint32_t esp_ser_total(int dir) {
    return dir == ESP_SER_IN ? s_in_bytes_total : s_out_bytes_total;
}
float esp_ser_pct(int dir) {
    uint32_t bps = esp_ser_bps(dir);
    uint32_t base = br_uart_current_baud();
    if (!base) base = 921600;
    return (float)bps * 100.0f / (float)base;
}

uint32_t esp_ser_ok_cnt(void) {
    return s_in_ok_cnt;
}
uint32_t esp_ser_err_cnt(void) {
    return s_in_err_cnt;
}
float esp_ser_err_pct(void) {
    uint32_t ok = s_in_ok_cnt;
    uint32_t err = s_in_err_cnt;
    uint32_t tot = ok + err;
    if (tot == 0) return 0.0f;
    return (float)err * 100.0f / (float)tot;
}
