#include "mbus.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include <math.h>
#include <string.h>

// --- Wiring / UART configuration -------------------------------------------
// The DYBKRADIO adapter does the M-Bus <-> TTL level conversion, so the ESP32
// just drives a plain UART. M-Bus uses 2400 baud, 8 data bits, EVEN parity,
// 1 stop bit. Pins below avoid the C6 strapping/USB-JTAG pins.
#define MBUS_UART   UART_NUM_1
#define MBUS_TXD_PIN ((gpio_num_t)23)  // ESP TX -> adapter RX
#define MBUS_RXD_PIN ((gpio_num_t)22)  // ESP RX <- adapter TX

// M-Bus frame markers / control fields (EN 13757-2)
#define MBUS_START_SHORT 0x10
#define MBUS_START_LONG  0x68
#define MBUS_STOP        0x16
#define MBUS_C_SND_NKE   0x40  // link reset
#define MBUS_C_REQ_UD2   0x5B  // request user data (class 2), FCB=0
#define MBUS_ACK         0xE5  // single-byte acknowledge

#define MBUS_RX_BUF_SIZE 512
#define MBUS_EVENT_QUEUE_LEN 32

// Timeouts. uart_read_bytes() does NOT decrement its ticks_to_wait between
// ring-buffer chunks (esp_driver_uart/src/uart.c), so one call bounds the gap
// between chunks, never the whole read. Treat it as a character-gap timer and
// do the framing here.
#define MBUS_RESP_TIMEOUT_MS 1500  // silence after REQ_UD2 before we give up
#define MBUS_CHAR_TIMEOUT_MS  250  // gap between characters *within* a frame.
                                   // One byte at 2400 8E1 is 4.6 ms and EN
                                   // 13757-2 allows 11 bit times between
                                   // characters, so this is ~50x generous -
                                   // but short enough that a slave that dies
                                   // mid-telegram is reported as a stall
                                   // rather than as a mystery short read.

// Hex-dump the whole RX burst before any framing checks. Without this every
// early return below (bad L/L, missing stop byte, checksum mismatch) throws
// away the only evidence of what the meter actually sent. Set to 0 in
// production.
#define MBUS_LOG_RAW_RX 1

static const char *TAG = "MBus";

// UART event queue. Installed purely for diagnosis: it is the only way to see
// the hardware's framing and parity verdicts, and on this bus those are the
// tell for a character that arrived with its bits distorted rather than one
// that was never sent. The RX data is unaffected either way - esp_driver_uart
// resets the RX FIFO only on overflow and in RS485 modes, never on a framing or
// parity error - so nothing here changes what mbus_read_exact() sees.
static QueueHandle_t s_uart_events = NULL;

typedef struct {
    int framing;
    int parity;
    int overflow;
    int brk;
} mbus_uart_errs_t;

// Drain the event queue, tallying into `out` when given. uart_flush_input()
// does NOT clear this queue, so it has to be drained explicitly before a poll
// or the previous telegram's errors are still sitting in it.
static void mbus_collect_uart_errors(mbus_uart_errs_t *out)
{
    if (s_uart_events == NULL) {
        return;
    }
    uart_event_t ev;
    while (xQueueReceive(s_uart_events, &ev, 0) == pdTRUE) {
        if (out == NULL) {
            continue;
        }
        switch (ev.type) {
        case UART_FRAME_ERR:  out->framing++;  break;
        case UART_PARITY_ERR: out->parity++;   break;
        case UART_FIFO_OVF:   out->overflow++; break;
        case UART_BREAK:      out->brk++;      break;
        default:                               break;
        }
    }
}

static uint8_t mbus_checksum(const uint8_t *data, size_t len)
{
    uint8_t cs = 0;
    for (size_t i = 0; i < len; i++) {
        cs = (uint8_t)(cs + data[i]);
    }
    return cs;
}

// Read exactly `want` bytes, tolerating the burst arriving in chunks.
// Returns the number actually read; < want means `timeout_ms` elapsed with the
// bus idle.
static int mbus_read_exact(uint8_t *dst, int want, int timeout_ms)
{
    int got = 0;
    while (got < want) {
        int n = uart_read_bytes(MBUS_UART, dst + got, want - got, pdMS_TO_TICKS(timeout_ms));
        if (n <= 0) {
            break;
        }
        got += n;
    }
    return got;
}

static void mbus_send_short_frame(uint8_t c, uint8_t addr)
{
    uint8_t frame[5];
    frame[0] = MBUS_START_SHORT;
    frame[1] = c;
    frame[2] = addr;
    frame[3] = (uint8_t)(c + addr); // checksum over C + A
    frame[4] = MBUS_STOP;

    uart_write_bytes(MBUS_UART, (const char *)frame, sizeof(frame));
    uart_wait_tx_done(MBUS_UART, pdMS_TO_TICKS(100));
}

#if CONFIG_MBUS_SIMULATE_METER

// Software stand-in for a MULTICAL 403, exercised in place of the real UART
// exchange. Same model as tools/kamstrup-403-sim: flow, dT and return
// temperature are slow independent sines, everything else is derived from
// them, so a real decoder can self-check (power == flow * dT * 1.163) the
// same way it would against the hardware simulator or a real meter.
#define SIM_WATER_KWH_PER_M3_K 1.163
#define SIM_SEED_ENERGY_WH     4200000.0 // 4200 kWh
#define SIM_SEED_VOLUME_L       180000.0 // 180 m3
#define SIM_SEED_ON_TIME_H       21500.0 // ~2.5 y

#define SIM_CI_RSP_LONG  0x72
#define SIM_DIF_INT16    0x02
#define SIM_DIF_INT32    0x04
#define SIM_VIF_ENERGY_KWH  0x06
#define SIM_VIF_VOLUME_10L  0x14
#define SIM_VIF_ON_TIME_H   0x22
#define SIM_VIF_POWER_100W  0x2D
#define SIM_VIF_FLOW_LPH    0x3B
#define SIM_VIF_FLOW_TEMP   0x59
#define SIM_VIF_RETURN_TEMP 0x5D
#define SIM_VIF_TEMP_DIFF   0x61

// "KAM" packed per EN 13757-3, matching tools/kamstrup-403-sim/mbusslave.h.
#define SIM_MANUFACTURER 0x2C2D
#define SIM_VERSION      0x34
#define SIM_MEDIUM       0x04
#define SIM_IDENTIFICATION 12345678UL // BCD, LSB first

typedef struct {
    double energy_wh;
    double volume_l;
    double on_time_h;
    double flow_lph;
    double delta_k;
    double t_return_c;
    double t_flow_c;
    double power_w;
} mbus_sim_state_t;

static mbus_sim_state_t s_sim;
static double s_sim_t_s = 0.0;
static int64_t s_sim_last_us = 0;
static bool s_sim_initialized = false;
static uint8_t s_sim_access_no = 0;

static void mbus_sim_derive(void)
{
    s_sim.flow_lph   = 700.0 + 250.0 * sin(s_sim_t_s / 180.0); // ~450..950 l/h
    s_sim.delta_k    =   5.0 +   2.0 * sin(s_sim_t_s /  97.0); // ~3..7 K
    s_sim.t_return_c =  38.0 +   3.0 * sin(s_sim_t_s / 240.0); // ~35..41 degC
    s_sim.t_flow_c   = s_sim.t_return_c + s_sim.delta_k;
    s_sim.power_w    = (s_sim.flow_lph / 1000.0) * s_sim.delta_k *
                       SIM_WATER_KWH_PER_M3_K * 1000.0;
}

// Advances the model off the wall clock, independent of polling, like the
// hardware simulator's millis()-driven tick -- values move whether or not a
// request comes in, and two requests close together do not double-count.
static void mbus_sim_tick(void)
{
    int64_t now_us = esp_timer_get_time();

    if (!s_sim_initialized) {
        s_sim.energy_wh = SIM_SEED_ENERGY_WH;
        s_sim.volume_l  = SIM_SEED_VOLUME_L;
        s_sim.on_time_h = SIM_SEED_ON_TIME_H;
        s_sim_t_s = 0.0;
        s_sim_last_us = now_us;
        s_sim_initialized = true;
        mbus_sim_derive();
        return;
    }

    double dt = (double)(now_us - s_sim_last_us) / 1e6;
    if (dt <= 0.0) {
        return;
    }
    s_sim_last_us = now_us;
    s_sim_t_s += dt;

    mbus_sim_derive();
    s_sim.energy_wh += s_sim.power_w * dt / 3600.0;
    s_sim.volume_l  += s_sim.flow_lph * dt / 3600.0;
    s_sim.on_time_h += dt / 3600.0;
}

static uint8_t mbus_sim_put_u32(uint8_t *p, uint8_t dif, uint8_t vif, uint32_t v)
{
    p[0] = dif;
    p[1] = vif;
    p[2] = (uint8_t)(v);
    p[3] = (uint8_t)(v >> 8);
    p[4] = (uint8_t)(v >> 16);
    p[5] = (uint8_t)(v >> 24);
    return 6;
}

static uint8_t mbus_sim_put_i16(uint8_t *p, uint8_t dif, uint8_t vif, int16_t v)
{
    p[0] = dif;
    p[1] = vif;
    p[2] = (uint8_t)((uint16_t)v);
    p[3] = (uint8_t)((uint16_t)v >> 8);
    return 4;
}

// Builds the same C,A,CI,<12-byte header>,<records> layout mbus_parse()
// expects -- see mbus_parser.h -- entirely in software.
static esp_err_t mbus_sim_request_data(uint8_t primary_addr, uint8_t *buf, size_t buflen, size_t *out_len)
{
    mbus_sim_tick();

    uint8_t frame[3 + 12 + 8 * 6]; // header + the 8 widest-case records
    size_t i = 0;

    frame[i++] = 0x08; // C = RSP_UD
    frame[i++] = primary_addr;
    frame[i++] = SIM_CI_RSP_LONG;

    uint32_t id = SIM_IDENTIFICATION;
    for (int b = 0; b < 4; b++) {
        frame[i++] = (uint8_t)((id % 10) | (((id / 10) % 10) << 4));
        id /= 100;
    }
    frame[i++] = (uint8_t)(SIM_MANUFACTURER & 0xFF);
    frame[i++] = (uint8_t)(SIM_MANUFACTURER >> 8);
    frame[i++] = SIM_VERSION;
    frame[i++] = SIM_MEDIUM;
    frame[i++] = s_sim_access_no++;
    frame[i++] = 0x00; // status: no alarm, no error
    frame[i++] = 0x00; // signature (unused)
    frame[i++] = 0x00;

    i += mbus_sim_put_u32(&frame[i], SIM_DIF_INT32, SIM_VIF_ENERGY_KWH,
                           (uint32_t)(s_sim.energy_wh / 1000.0));
    i += mbus_sim_put_u32(&frame[i], SIM_DIF_INT32, SIM_VIF_VOLUME_10L,
                           (uint32_t)(s_sim.volume_l / 10.0));
    i += mbus_sim_put_u32(&frame[i], SIM_DIF_INT32, SIM_VIF_ON_TIME_H,
                           (uint32_t)s_sim.on_time_h);
    i += mbus_sim_put_u32(&frame[i], SIM_DIF_INT32, SIM_VIF_POWER_100W,
                           (uint32_t)lround(s_sim.power_w / 100.0));
    i += mbus_sim_put_u32(&frame[i], SIM_DIF_INT32, SIM_VIF_FLOW_LPH,
                           (uint32_t)lround(s_sim.flow_lph));
    i += mbus_sim_put_i16(&frame[i], SIM_DIF_INT16, SIM_VIF_FLOW_TEMP,
                           (int16_t)lround(s_sim.t_flow_c * 100.0));
    i += mbus_sim_put_i16(&frame[i], SIM_DIF_INT16, SIM_VIF_RETURN_TEMP,
                           (int16_t)lround(s_sim.t_return_c * 100.0));
    i += mbus_sim_put_i16(&frame[i], SIM_DIF_INT16, SIM_VIF_TEMP_DIFF,
                           (int16_t)lround(s_sim.delta_k * 100.0));

    if (i > buflen) {
        ESP_LOGE(TAG, "Simulated user data (%u) exceeds buffer (%u)", (unsigned)i, (unsigned)buflen);
        return ESP_ERR_NO_MEM;
    }

    memcpy(buf, frame, i);
    *out_len = i;

    ESP_LOGI(TAG, "SIM flow=%.0f l/h dT=%.2f K Tret=%.2f Tflow=%.2f power=%.1f W "
                  "energy=%.3f kWh volume=%.3f m3",
             s_sim.flow_lph, s_sim.delta_k, s_sim.t_return_c, s_sim.t_flow_c, s_sim.power_w,
             s_sim.energy_wh / 1000.0, s_sim.volume_l / 1000.0);

    return ESP_OK;
}

#endif // CONFIG_MBUS_SIMULATE_METER

void mbus_uart_init(void)
{
#if CONFIG_MBUS_SIMULATE_METER
    ESP_LOGW(TAG, "MBUS_SIMULATE_METER enabled: no real M-Bus UART, synthesizing telegrams in software");
#else
    uart_config_t uart_config = {
        .baud_rate = 2400,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_EVEN,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_param_config(MBUS_UART, &uart_config);
    uart_set_pin(MBUS_UART, MBUS_TXD_PIN, MBUS_RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(MBUS_UART, MBUS_RX_BUF_SIZE, 0,
                        MBUS_EVENT_QUEUE_LEN, &s_uart_events, 0);
#endif
}

esp_err_t mbus_send_nke(uint8_t primary_addr)
{
#if CONFIG_MBUS_SIMULATE_METER
    // No UART driver is installed in simulation: acknowledge like a meter would.
    ESP_LOGI(TAG, "SIM SND_NKE to 0x%02X: ACK (0xE5)", primary_addr);
    return ESP_OK;
#endif

    uart_flush_input(MBUS_UART);

    ESP_LOGI(TAG, "TX SND_NKE: 10 %02X %02X %02X 16", MBUS_C_SND_NKE, primary_addr,
             (uint8_t)(MBUS_C_SND_NKE + primary_addr));
    mbus_send_short_frame(MBUS_C_SND_NKE, primary_addr);

    // A slave that accepts the reset answers with a single 0xE5 within the
    // 11-330 bit-time window; 1 s is generous at 2400 baud.
    uint8_t rx[16];
    int len = uart_read_bytes(MBUS_UART, rx, sizeof(rx), pdMS_TO_TICKS(1000));
    if (len <= 0) {
        ESP_LOGW(TAG, "No ACK from meter at 0x%02X", primary_addr);
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOG_BUFFER_HEX_LEVEL(TAG, rx, len, ESP_LOG_INFO);

    for (int i = 0; i < len; i++) {
        if (rx[i] == MBUS_ACK) {
            ESP_LOGI(TAG, "ACK (0xE5) received from meter at 0x%02X", primary_addr);
            return ESP_OK;
        }
    }

    ESP_LOGW(TAG, "Got %d byte(s) but no ACK (0xE5)", len);
    return ESP_ERR_INVALID_RESPONSE;
}

esp_err_t mbus_request_data(uint8_t primary_addr, uint8_t *buf, size_t buflen, size_t *out_len)
{
    if (buf == NULL || out_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

#if CONFIG_MBUS_SIMULATE_METER
    return mbus_sim_request_data(primary_addr, buf, buflen, out_len);
#else

    // Reset the slave's frame-count bit and clear any stale RX bytes.
    uart_flush_input(MBUS_UART);
    mbus_send_short_frame(MBUS_C_SND_NKE, primary_addr);
    vTaskDelay(pdMS_TO_TICKS(100));
    uart_flush_input(MBUS_UART);
    mbus_collect_uart_errors(NULL); // discard the reset exchange's events

    // Ask for user data (class 2).
    mbus_send_short_frame(MBUS_C_REQ_UD2, primary_addr);

    // Hunt for "68 L L 68", one byte at a time. Leading bytes are bus
    // turnaround noise or an echo of our own request. A bare 0x68 is not a
    // reliable marker on its own - the 403 telegram carries 0x68 inside the
    // energy record (04 06 68 10 00 00) - so a failed header check has to
    // resync rather than give up, or a lost frame start is reported as a
    // corrupt one.
    static uint8_t rx[MBUS_RX_BUF_SIZE];
    int timeout_ms = MBUS_RESP_TIMEOUT_MS;
    int skipped = 0;
    uint8_t l1 = 0;
    while (true) {
        if (mbus_read_exact(&rx[0], 1, timeout_ms) != 1) {
            if (skipped == 0) {
                ESP_LOGW(TAG, "No response from meter at 0x%02X", primary_addr);
                return ESP_ERR_TIMEOUT;
            }
            ESP_LOGW(TAG, "%d byte(s) before timeout, never saw a long-frame header", skipped);
            return ESP_ERR_INVALID_RESPONSE;
        }
        // Once anything is coming in, the rest of the burst is close behind.
        timeout_ms = MBUS_CHAR_TIMEOUT_MS;

        if (rx[0] != MBUS_START_LONG) {
            if (rx[0] == MBUS_ACK && skipped == 0) {
                ESP_LOGW(TAG, "Meter ACKed REQ_UD2 - no class 2 data");
                return ESP_ERR_INVALID_RESPONSE;
            }
            ESP_LOGD(TAG, "skipping 0x%02X before frame start", rx[0]);
            skipped++;
            continue;
        }

        // Long frame layout: 68 L L 68 [C A CI ...data...] CS 16
        if (mbus_read_exact(&rx[1], 3, MBUS_CHAR_TIMEOUT_MS) != 3) {
            ESP_LOGW(TAG, "Frame stalled in header (after 0x68)");
            return ESP_ERR_INVALID_RESPONSE;
        }
        if (rx[1] == rx[2] && rx[3] == MBUS_START_LONG) {
            l1 = rx[1];
            break;
        }
        ESP_LOGD(TAG, "not a header: 68 %02X %02X %02X - resyncing", rx[1], rx[2], rx[3]);
        skipped += 4;
    }

    // Remaining bytes for this frame: L user bytes + CS + STOP.
    int rest = (int)l1 + 2;
    int got = mbus_read_exact(&rx[4], rest, MBUS_CHAR_TIMEOUT_MS);
    int frame_len = 4 + rest;

    mbus_uart_errs_t errs = {0, 0, 0, 0};
    mbus_collect_uart_errors(&errs);

#if MBUS_LOG_RAW_RX
    ESP_LOGI(TAG, "RX frame, %d of %d byte(s):", 4 + got, frame_len);
    ESP_LOG_BUFFER_HEXDUMP(TAG, rx, 4 + got, ESP_LOG_INFO);
#endif

    // Framing errors mean the hardware saw a stop bit that was not there, which
    // is what losing character sync looks like from this end. When they show up
    // alongside a short read, the slave did not necessarily stop transmitting -
    // the UART may simply have stopped recognising where characters begin. Feed
    // the dump above to tools/mbus-align/mbus_align.py to tell the two apart.
    if (errs.framing || errs.parity || errs.overflow || errs.brk) {
        ESP_LOGW(TAG, "UART: %d framing, %d parity, %d overflow, %d break",
                 errs.framing, errs.parity, errs.overflow, errs.brk);
    }

    if (got != rest) {
        // The bus went quiet part-way through the telegram. That is a
        // transmitter/bus problem, not a framing one: the master waited
        // MBUS_CHAR_TIMEOUT_MS with nothing arriving, where the remaining
        // bytes were due within a few ms of each other.
        ESP_LOGW(TAG, "Frame stalled: %d of %d bytes, then %d ms idle",
                 4 + got, frame_len, MBUS_CHAR_TIMEOUT_MS);
        return ESP_ERR_INVALID_RESPONSE;
    }

    const uint8_t *user = &rx[4];          // C A CI data...
    uint8_t rx_cs = rx[4 + l1];
    uint8_t rx_stop = rx[4 + l1 + 1];

    if (rx_stop != MBUS_STOP) {
        ESP_LOGW(TAG, "Missing stop byte (got 0x%02X)", rx_stop);
        return ESP_ERR_INVALID_RESPONSE;
    }
    uint8_t calc_cs = mbus_checksum(user, l1);
    if (calc_cs != rx_cs) {
        ESP_LOGW(TAG, "Checksum mismatch: got 0x%02X, calc 0x%02X", rx_cs, calc_cs);
        return ESP_ERR_INVALID_CRC;
    }

    if ((size_t)l1 > buflen) {
        ESP_LOGE(TAG, "User data (%u) exceeds buffer (%u)", l1, (unsigned)buflen);
        return ESP_ERR_NO_MEM;
    }

    memcpy(buf, user, l1);
    *out_len = l1;
    return ESP_OK;

#endif // CONFIG_MBUS_SIMULATE_METER
}
