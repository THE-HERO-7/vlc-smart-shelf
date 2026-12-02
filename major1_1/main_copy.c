/*
  PART 3 firmware: VLC gateway on the ESP32-S3 (PlatformIO, ESP-IDF).
  GPIO5 <- LM393 comparator output (HIGH = LED on).

  Flow: GPIO ISR timestamps every edge -> rx_task turns edge gaps into chips
  -> Manchester decode -> sync search + CRC8 -> de-duplicate repeats -> log.

  SELFTEST_TX = 1 makes the ESP32 transmit test frames on GPIO6 itself.
  Jumper GPIO6 to GPIO5 to test the decoder with no Nano and no optics.
  Set it to 0 when the real receiver circuit is connected.
*/
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_random.h"
#include "vlc_frame.h"

#define RX_GPIO        5
#define TX_TEST_GPIO   6
#define SELFTEST_TX    1

#define FRAME_GAP_US   3000    // silence longer than this ends a frame (max run is 2 chips = 1000 us)
#define MIN_FRAME_US   20000   // shorter bursts are treated as noise, not counted
#define MAX_CHIPS      200

static const char *TAG = "VLC_RX";

typedef struct {
    int64_t t_us;
    uint8_t level;   // level AFTER the edge
} edge_t;

static QueueHandle_t edge_q;
static uint32_t frames_ok = 0, frames_bad = 0;

// ---------- ISR: timestamp every edge ----------
static void IRAM_ATTR rx_isr(void *arg) {
    edge_t e = { .t_us = esp_timer_get_time(), .level = (uint8_t)gpio_get_level(RX_GPIO) };
    BaseType_t hpw = pdFALSE;
    xQueueSendFromISR(edge_q, &e, &hpw);
    if (hpw == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

// ---------- chips -> bits -> frame ----------
static void handle_chips(const uint8_t *chips, int nchips, int64_t frame_us) {
    if (frame_us < MIN_FRAME_US) return;           // noise blip

    if (nchips & 1) { frames_bad++; ESP_LOGW(TAG, "bad frame: odd chip count"); return; }

    uint8_t bits[MAX_CHIPS / 2];
    int nbits = nchips / 2;
    for (int i = 0; i < nbits; i++) {
        uint8_t a = chips[2 * i], b = chips[2 * i + 1];
        if (a == 1 && b == 0)      bits[i] = 1;
        else if (a == 0 && b == 1) bits[i] = 0;
        else { frames_bad++; ESP_LOGW(TAG, "bad frame: invalid Manchester pair"); return; }
    }

    uint16_t id; uint8_t status;
    if (!vlc_parse_bits(bits, nbits, &id, &status)) {
        frames_bad++;
        ESP_LOGW(TAG, "bad frame: sync or CRC failed");
        return;
    }
    frames_ok++;

    // The tag repeats each event several times; report it once.
    static int64_t last_t = 0;
    static uint32_t last_key = 0xFFFFFFFF;
    int64_t now = esp_timer_get_time();
    uint32_t key = ((uint32_t)id << 8) | status;
    if (key == last_key && (now - last_t) < 1500000) return;
    last_key = key;
    last_t = now;

    ESP_LOGI(TAG, "item 0x%04X %s | frames ok=%lu bad=%lu",
             id, status ? "LIFTED" : "RETURNED",
             (unsigned long)frames_ok, (unsigned long)frames_bad);
    // TODO: publish {section_id, item_id, status, timestamp} over MQTT here
}

// ---------- RX task: edge gaps -> chips ----------
static void rx_task(void *arg) {
    uint8_t chips[MAX_CHIPS];
    int nchips = 0;
    bool in_frame = false, bad = false;
    int64_t last_t = 0, frame_start = 0;
    uint8_t cur_level = 0;
    edge_t e;

    TickType_t to = pdMS_TO_TICKS(5);
    if (to == 0) to = 1;

    while (1) {
        if (xQueueReceive(edge_q, &e, to) == pdTRUE) {
            if (in_frame) {
                int64_t dur = e.t_us - last_t;          // how long cur_level lasted
                if (dur > FRAME_GAP_US) {               // long silence: previous frame is over
                    int64_t len = last_t - frame_start;
                    if (bad) { if (len >= MIN_FRAME_US) { frames_bad++; ESP_LOGW(TAG, "bad frame: timing"); } }
                    else handle_chips(chips, nchips, len);
                    in_frame = false;
                } else if (!bad) {
                    int n = (int)((dur + VLC_CHIP_US / 2) / VLC_CHIP_US);
                    int err = (int)dur - n * VLC_CHIP_US;
                    if (err < 0) err = -err;
                    if (n < 1 || n > 2 || err > 200 || nchips + n > MAX_CHIPS) {
                        bad = true;
                    } else {
                        for (int k = 0; k < n; k++) chips[nchips++] = cur_level;
                    }
                }
            }
            if (!in_frame && e.level == 1) {            // frames start with a rising edge
                in_frame = true;
                bad = false;
                nchips = 0;
                frame_start = e.t_us;
            }
            last_t = e.t_us;
            cur_level = e.level;
        } else if (in_frame && (esp_timer_get_time() - last_t) > FRAME_GAP_US) {
            int64_t len = last_t - frame_start;         // frame ended, no more edges came
            if (bad) { if (len >= MIN_FRAME_US) { frames_bad++; ESP_LOGW(TAG, "bad frame: timing"); } }
            else handle_chips(chips, nchips, len);
            in_frame = false;
        }
    }
}

#if SELFTEST_TX
// ---------- Self-test transmitter on GPIO6 (jumper to GPIO5) ----------
static void send_frame(uint16_t id, uint8_t status) {
    uint8_t bits[VLC_FRAME_BITS];
    int n = vlc_build_bits(id, status, bits);
    int64_t t = esp_timer_get_time();
    for (int i = 0; i < n; i++) {
        uint8_t first = bits[i] ? 1 : 0;
        gpio_set_level(TX_TEST_GPIO, first);
        t += VLC_CHIP_US;
        while (esp_timer_get_time() < t) {}
        gpio_set_level(TX_TEST_GPIO, first ? 0 : 1);
        t += VLC_CHIP_US;
        while (esp_timer_get_time() < t) {}
    }
    gpio_set_level(TX_TEST_GPIO, 0);
}

static void tx_test_task(void *arg) {
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << TX_TEST_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(TX_TEST_GPIO, 0);

    uint8_t status = 1;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        for (int r = 0; r < 4; r++) {
            send_frame(0x0001, status);
            vTaskDelay(pdMS_TO_TICKS(50 + (esp_random() % 70)));
        }
        status ^= 1;
    }
}
#endif

void app_main(void) {
    edge_q = xQueueCreate(512, sizeof(edge_t));

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << RX_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,   // comparator has its own pull-up (R9)
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    gpio_config(&io);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(RX_GPIO, rx_isr, NULL);

    xTaskCreatePinnedToCore(rx_task, "rx_task", 4096, NULL, 6, NULL, 0);
#if SELFTEST_TX
    xTaskCreatePinnedToCore(tx_test_task, "tx_test", 3072, NULL, 3, NULL, 1);
    ESP_LOGI(TAG, "SELFTEST: jumper GPIO%d to GPIO%d", TX_TEST_GPIO, RX_GPIO);
#endif
    ESP_LOGI(TAG, "VLC gateway ready on GPIO%d", RX_GPIO);
}
