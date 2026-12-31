/* libopenrtt minimal probe for ESP32-S3 (ESP32-S3 board).
 * Stage 1: read Wi-Fi MAC timestamp counter MMIO 0x60034338/0x6003433c
 *          once per second, print delta (expect ~640M counts/s if 640MHz).
 * Stage 2: install libopenrtt RX hook, print converted RX timestamps
 *          (picoseconds) for received frames, throttled.
 * Dummy SSID only; no real credentials. Promiscuous mode on channel 1
 * so surrounding frames are captured even without association.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "libopenrtt.h"

static const char *TAG = "probe";

#define CTR_LO (*(volatile uint32_t *)0x60034338)
#define CTR_HI (*(volatile uint32_t *)0x6003433c)

static volatile uint32_t rx_count = 0;
static volatile uint64_t last_rx_ts_ps = 0;
static volatile int8_t last_rssi = 0;
static volatile uint16_t last_len = 0;

static void on_rx(uint64_t rx_ts_ps, wifi_promiscuous_pkt_t *pkt)
{
    rx_count++;
    last_rx_ts_ps = rx_ts_ps;
    if (pkt) {
        last_rssi = pkt->rx_ctrl.rssi;
        last_len = pkt->rx_ctrl.sig_len;
    }
}

static void print_counter(const char *phase, uint32_t *prev_lo, int64_t *prev_us)
{
    uint32_t lo = CTR_LO;
    uint32_t hi = CTR_HI;
    int64_t now_us = esp_log_timestamp() * 1000LL;
    if (*prev_us > 0) {
        uint32_t d = lo - *prev_lo;
        int64_t dt_us = now_us - *prev_us;
        double mhz = dt_us > 0 ? (double)d / (double)dt_us : 0.0; /* counts/us = MHz */
        printf("[probe] %s ctr_hi=0x%08lx ctr_lo=0x%08lx delta=%lu counts in %lld us = %.2f MHz rx_count=%lu last_rx_ts_ps=%llu rssi=%d len=%u\n",
               phase, (unsigned long)hi, (unsigned long)lo,
               (unsigned long)d, (long long)dt_us, mhz,
               (unsigned long)rx_count,
               (unsigned long long)last_rx_ts_ps,
               (int)last_rssi, (unsigned)last_len);
    } else {
        printf("[probe] %s ctr_hi=0x%08lx ctr_lo=0x%08lx (first read)\n",
               phase, (unsigned long)hi, (unsigned long)lo);
    }
    *prev_lo = lo;
    *prev_us = now_us;
}

void app_main(void)
{
    printf("\n[probe] libopenrtt S3 probe start\n");

    uint32_t prev_lo = 0;
    int64_t prev_us = 0;
    for (int i = 0; i < 3; i++) {
        print_counter("pre-wifi", &prev_lo, &prev_us);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    wifi_config_t sta = {0};
    strncpy((char *)sta.sta.ssid, "probe-dummy-ssid", sizeof(sta.sta.ssid) - 1);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    printf("[probe] wifi started (dummy SSID, no association expected)\n");

    /* Stage 2: RX hook + promiscuous capture on channel 1. */
    set_rx_cb(on_rx);
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
    printf("[probe] rx hook installed, promiscuous ch1\n");

    prev_us = 0;
    while (1) {
        print_counter("wifi-on", &prev_lo, &prev_us);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
