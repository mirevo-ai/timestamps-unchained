/* libopenrtt probe v9 for ESP32-S3 (ESP32-S3 board).
 * v8: ~235 TX/s starved IDLE0 (task_wdt every 5s), sample
 * arrays capped at 4096 (total_min froze at sec=23, resp_rate
 * fell artificially as capped_n/sent). Real resp rate from
 * resp_by_kind deltas stayed ~77-82% for all 93s.
 * v9: TX rate limited to 20/s (50ms cycle, vTaskDelay yields
 * to IDLE), statistics reset every 1s report (per-second
 * window only, no cumulative dilution, no cap freeze).
 * air = resp_rx - txdone_cb; negative air means the probe
 * response arrived BEFORE the raw TX done callback fired
 * (callback notification delay > air turnaround), so air is
 * not a physical air time; total is the usable RTT.
 * v7: queue median ~200ms = TX interval, all probe responses
 * unmatched (window 190ms expired before frame left queue),
 * air/total/ack_rtt n=0. Pairing across cycles was the problem.
 * v8: strictly serial. Send ONE probe frame, then wait up to
 * 50ms for response/ACK before sending next. All timestamps of a
 * cycle (t_before pre-TX read_t1, t_txdone callback read_t1,
 * t_resp/t_ack RX hardware timestamp) belong to that cycle.
 * First target probe_resp / ack_to_us inside the wait window is
 * adopted; seq matching is auxiliary diagnostics only.
 * Late arrivals (after timeout, during later cycles) are counted
 * separately as late_resp/late_txdone with their delta, to check
 * whether frames only leave the queue on the next TX call.
 * Per-second one-line summary: total min + RSSI for walk tests.
 * SSID in RAM only, never printed. No association, no auth.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "libopenrtt.h"

extern uint64_t read_t1(void);
#define MAX_SAMPLES 128

/* v10: TX slot TOD/TOA registers (issue #2 mechanism, verified in
 * S3 libpp.a lmac_record_txtime disassembly):
 * slot k regs at 0x60034338-76*k (+0 TOD_CYC, +4 TOD_DEC, +8 TOA).
 * t1 ticks = ((80*TOD_CYC + ((TOD_DEC&0x7f)-640)) << 3)
 * t4 ticks = ack_tsf*640 + (TOA&0x7f)*8 + ack_dec - 13312,
 *   ack_tsf = ((TOA>>18)&0x3fff) | (TOD_DEC & ~0x3fff)
 *   ack_dec = (TOA>>7)&0x7ff, folded 2048-dec if bit17 set.
 * 1 tick = 1562.5 ps. libopenrtt read_t1() = slot0 t1 + 0x1b3 ticks
 * calibration, read as "now" (not latched) in earlier probes.
 * RX t3 (our ACK departure) at recv_info+36/+40, verified in
 * hal_mac_ftm_get_t3: ticks = ((80*cyc + ((dec&0x7f)-640)) << 3).
 */
#define SLOT_BASE 0x60034338u
#define SLOT_STRIDE 76
#define NSLOT 16
static uint32_t slot_reg(int k, int off)
{
    return *(volatile uint32_t *)(SLOT_BASE - SLOT_STRIDE * k + off);
}
static int64_t ticks_to_ps(int64_t t) { return t * 1562 + t / 2; }
static int64_t slot_t1_ps(uint32_t cyc, uint32_t dec)
{
    int64_t ticks = ((int64_t)80 * cyc + ((dec & 0x7f) - 640)) << 3;
    return ticks_to_ps(ticks);
}
static int64_t slot_t4_ps(uint32_t dec, uint32_t toa)
{
    uint32_t ack_tsf = ((toa >> 18) & 0x3fff) | (dec & ~0x3fffu);
    uint32_t ack_dec = (toa >> 7) & 0x7ff;
    if (toa & (1u << 17)) ack_dec = 2048 - ack_dec;
    int64_t ticks = (int64_t)ack_tsf * 640 + (toa & 0x7f) * 8
                    + ack_dec - 13312;
    return ticks_to_ps(ticks);
}
static volatile int64_t cyc_t3_ps = 0;
static volatile int cyc_t3_seen = 0;
static int32_t slot_t1_samples[MAX_SAMPLES];
static volatile int n_slot_t1 = 0;
static int32_t t4_t1_samples[MAX_SAMPLES];
static volatile int n_t4_t1 = 0;
static int32_t t3_t2_samples[MAX_SAMPLES];
static volatile int n_t3_t2 = 0;
static uint32_t slot_hist[NSLOT];
static uint32_t slot_found = 0, slot_missing = 0;


#define WAIT_MS 50
#define MAX_SAMPLES_FWD 128

#define WINDOW 128
#define CYCLE_MS 50

static uint8_t target_bssid[6];
static uint8_t our_mac[6];
static int have_target = 0;
static uint8_t target_channel = 1;

static volatile int cycle_active = 0;
static volatile uint64_t cyc_t_before_ps = 0;
static volatile uint64_t cyc_t_txdone_ps = 0;
static volatile uint64_t cyc_t_resp_ps = 0;
static volatile uint64_t cyc_t_ack_ps = 0;
static volatile int cyc_txdone_seen = 0;
static volatile int cyc_resp_seen = 0;
static volatile int cyc_ack_seen = 0;
static volatile uint16_t cyc_seq = 0;

static volatile uint64_t prev_t_before_ps = 0;
static volatile int prev_resp_seen = 0;
static volatile int prev_txdone_seen = 0;

static volatile uint32_t rx_total = 0;
static volatile uint32_t cnt_beacon = 0, cnt_probe_resp = 0;
static volatile uint32_t cnt_ack = 0, cnt_data = 0, cnt_other = 0;
static volatile uint32_t tgt_beacon = 0, tgt_probe_resp = 0;
static volatile uint32_t ack_to_us = 0;
static volatile uint32_t raw_tx_done_count = 0;
static volatile uint32_t late_resp = 0, late_txdone = 0;
static volatile uint32_t seq_mismatch = 0;
static volatile int8_t last_rssi = 0;
static volatile int8_t last_resp_rssi = 0;
static volatile int8_t last_ack_rssi = 0;

static int32_t queue_samples[MAX_SAMPLES];
static volatile int n_queue = 0;
static int32_t air_samples[MAX_SAMPLES];
static volatile int n_air = 0;
static int32_t total_samples[MAX_SAMPLES];
static volatile int n_total = 0;
static int32_t ack_samples[MAX_SAMPLES];
static volatile int n_ack = 0;
static int32_t late_samples[MAX_SAMPLES];
static volatile int n_late = 0;

static void add_sample(int32_t *arr, volatile int *n, int64_t v_ns)
{
    if (v_ns > -100000000LL && v_ns < 2000000000LL && *n < MAX_SAMPLES)
        arr[(*n)++] = (int32_t)v_ns;
}

static void on_rx(uint64_t rx_ts_ps, wifi_promiscuous_pkt_t *pkt)
{
    rx_total++;
    if (!pkt || pkt->rx_ctrl.sig_len < 10) return;
    const uint8_t *f = pkt->payload;
    uint8_t type = (f[0] >> 2) & 0x3;
    uint8_t subtype = (f[0] >> 4) & 0xf;
    int from_target = have_target && pkt->rx_ctrl.sig_len >= 16 &&
                      memcmp(f + 10, target_bssid, 6) == 0;

    if (type == 1 && subtype == 0xd) {
        cnt_ack++;
        if (memcmp(f + 4, our_mac, 6) == 0) {
            ack_to_us++;
            last_rssi = pkt->rx_ctrl.rssi;
            last_ack_rssi = pkt->rx_ctrl.rssi;
            if (cycle_active && !cyc_ack_seen &&
                rx_ts_ps > cyc_t_before_ps) {
                cyc_ack_seen = 1;
                cyc_t_ack_ps = rx_ts_ps;
            }
        }
        return;
    }
    if (type == 0 && subtype == 8) {
        cnt_beacon++;
        if (from_target) tgt_beacon++;
        return;
    }
    if (type == 0 && subtype == 5) {
        cnt_probe_resp++;
        if (!from_target) return;
        tgt_probe_resp++;
        last_rssi = pkt->rx_ctrl.rssi;
        last_resp_rssi = pkt->rx_ctrl.rssi;
        if (memcmp(f + 4, our_mac, 6) != 0) return;
        {
            uint32_t t3_cyc = *(uint32_t *)((uint8_t *)pkt + 36);
            uint32_t t3_dec = *(uint32_t *)((uint8_t *)pkt + 40);
            int64_t t3_ticks = ((int64_t)80 * t3_cyc +
                                ((t3_dec & 0x7f) - 640)) << 3;
            if (cycle_active && !cyc_t3_seen) {
                cyc_t3_seen = 1;
                cyc_t3_ps = ticks_to_ps(t3_ticks);
                add_sample(t3_t2_samples, &n_t3_t2,
                           (cyc_t3_ps - (int64_t)rx_ts_ps) / 1000);
            }
        }
        if (cycle_active && !cyc_resp_seen &&
            rx_ts_ps > cyc_t_before_ps) {
            cyc_resp_seen = 1;
            cyc_t_resp_ps = rx_ts_ps;
        } else if (prev_t_before_ps && !prev_resp_seen &&
                   rx_ts_ps > prev_t_before_ps) {
            prev_resp_seen = 1;
            late_resp++;
            add_sample(late_samples, &n_late,
                       (int64_t)((rx_ts_ps - prev_t_before_ps) / 1000));
        }
        return;
    }
    if (type == 2) cnt_data++;
    else cnt_other++;
}

static void on_raw_tx_done(const esp_80211_tx_info_t *tx_info)
{
    raw_tx_done_count++;
    uint64_t now = read_t1();
    if (tx_info && tx_info->data && tx_info->data_len >= 24) {
        const uint8_t *f = tx_info->data;
        uint16_t seq = ((uint16_t)f[23] << 4) | (f[22] >> 4);
        if (seq != cyc_seq) seq_mismatch++;
    }
    if (cycle_active && !cyc_txdone_seen && now > cyc_t_before_ps) {
        cyc_txdone_seen = 1;
        cyc_t_txdone_ps = now;
    } else if (prev_t_before_ps && !prev_txdone_seen &&
               now > prev_t_before_ps) {
        prev_txdone_seen = 1;
        late_txdone++;
    }
}

static int cmp_i32(const void *a, const void *b)
{
    int32_t x = *(const int32_t *)a, y = *(const int32_t *)b;
    return (x > y) - (x < y);
}

static int32_t window_min(int32_t *samples, int n)
{
    if (n <= 0) return 0;
    int w = n > WINDOW ? WINDOW : n;
    int32_t m = samples[n - w];
    for (int i = n - w + 1; i < n; i++)
        if (samples[i] < m) m = samples[i];
    return m;
}

static void print_stats(const char *tag, int32_t *samples, int n,
                        uint32_t sent)
{
    if (n <= 0) {
        printf("[probe10] %s n=0 (no samples) rate=0.0%%\n", tag);
        return;
    }
    static int32_t sorted[WINDOW];
    int w = n > WINDOW ? WINDOW : n;
    memcpy(sorted, samples + (n - w), w * sizeof(int32_t));
    qsort(sorted, w, sizeof(int32_t), cmp_i32);
    printf("[probe10] %s n=%d window=%d rate=%.1f%% min=%lld ns "
           "median=%lld ns max=%lld ns (min=%.1f us median=%.1f us)\n",
           tag, n, w, sent ? 100.0 * n / sent : 0.0,
           (long long)sorted[0], (long long)sorted[w / 2],
           (long long)sorted[w - 1],
           sorted[0] / 1000.0, sorted[w / 2] / 1000.0);
}

static int build_probe(uint8_t *frame, const char *ssid, int directed)
{
    int fl = 0;
    frame[fl++] = 0x40; frame[fl++] = 0x00;
    frame[fl++] = 0x00; frame[fl++] = 0x00;
    if (directed && have_target) memcpy(frame + fl, target_bssid, 6);
    else memset(frame + fl, 0xff, 6);
    fl += 6;
    memcpy(frame + fl, our_mac, 6); fl += 6;
    memset(frame + fl, 0xff, 6); fl += 6;
    frame[fl++] = 0x00; frame[fl++] = 0x00;
    int ssid_len = ssid ? (int)strlen(ssid) : 0;
    frame[fl++] = 0x00; frame[fl++] = (uint8_t)ssid_len;
    if (ssid_len) memcpy(frame + fl, ssid, ssid_len);
    fl += ssid_len;
    static const uint8_t rates[] = {0x01, 0x04, 0x82, 0x84, 0x8b, 0x96};
    memcpy(frame + fl, rates, sizeof(rates)); fl += sizeof(rates);
    frame[fl++] = 0x03; frame[fl++] = 0x01; frame[fl++] = target_channel;
    return fl;
}

void app_main(void)
{
    printf("\n[probe10] libopenrtt S3 serial ranging probe v10 start\n");
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    esp_wifi_get_mac(WIFI_IF_STA, our_mac);
    printf("[probe10] wifi started, PS_NONE, our mac=..%02x:%02x:%02x, "
           "scanning...\n", our_mac[3], our_mac[4], our_mac[5]);

    char target_ssid[33] = {0};
    wifi_scan_config_t scan_cfg = {0};
    scan_cfg.show_hidden = false;
    if (esp_wifi_scan_start(&scan_cfg, true) == ESP_OK) {
        uint16_t ap_num = 0;
        esp_wifi_scan_get_ap_num(&ap_num);
        printf("[probe10] scan done, %u APs\n", ap_num);
        if (ap_num > 0) {
            wifi_ap_record_t *recs = calloc(ap_num, sizeof(*recs));
            if (recs && esp_wifi_scan_get_ap_records(&ap_num, recs) == ESP_OK) {
                for (int i = 0; i < ap_num; i++)
                    printf("[probe10] scan[%d] ch=%u rssi=%d ssid_len=%u "
                           "bssid=..%02x:%02x:%02x\n", i, recs[i].primary,
                           recs[i].rssi,
                           (unsigned)strlen((const char *)recs[i].ssid),
                           recs[i].bssid[3], recs[i].bssid[4],
                           recs[i].bssid[5]);
                int best = 0;
                for (int i = 1; i < ap_num; i++)
                    if (recs[i].rssi > recs[best].rssi) best = i;
                memcpy(target_bssid, recs[best].bssid, 6);
                target_channel = recs[best].primary;
                strncpy(target_ssid, (const char *)recs[best].ssid,
                        sizeof(target_ssid) - 1);
                have_target = 1;
                printf("[probe10] target ch=%u rssi=%d bssid=..%02x:%02x:%02x "
                       "ssid_len=%u (ssid not printed)\n",
                       target_channel, recs[best].rssi,
                       target_bssid[3], target_bssid[4], target_bssid[5],
                       (unsigned)strlen(target_ssid));
            }
            free(recs);
        }
    } else {
        printf("[probe10] scan failed, falling back to ch1 wildcard\n");
    }

    set_rx_cb(on_rx);
    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
    wifi_promiscuous_filter_t ctrl_filt = {
        .filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_ALL};
    printf("[probe10] set_promiscuous_filter(ALL)=%d "
           "set_promiscuous_ctrl_filter(ALL)=%d\n",
           esp_wifi_set_promiscuous_filter(&filt),
           esp_wifi_set_promiscuous_ctrl_filter(&ctrl_filt));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(target_channel,
                                         WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_register_80211_tx_cb(on_raw_tx_done));
    printf("[probe10] promiscuous ch=%u, hooks installed, "
           "serial mode wait %dms/cycle, TX rate 20/s, per-sec stats\n", target_channel, WAIT_MS);

    static uint8_t frame[160];
    uint32_t sent = 0, tx_err = 0, timeouts = 0;
    uint32_t sent_by_kind[3] = {0, 0, 0};
    uint32_t resp_by_kind[3] = {0, 0, 0};
    uint16_t seq = 0;
    int64_t next_report_us = esp_timer_get_time() + 1000000;
    int64_t next_cycle_us = esp_timer_get_time();
    uint32_t sec = 0;
    uint32_t prev_sent = 0, prev_timeouts = 0;

    while (1) {
        int64_t now_us = esp_timer_get_time();
        if (now_us < next_cycle_us)
            vTaskDelay(pdMS_TO_TICKS(
                (uint32_t)((next_cycle_us - now_us + 999) / 1000)));
        next_cycle_us += CYCLE_MS * 1000;
        if (next_cycle_us < esp_timer_get_time())
            next_cycle_us = esp_timer_get_time();
        seq = (seq + 1) & 0x0fff;
        int kind = 0; /* v10 directed only: unicast -> ACK */
        int fl;
        if (kind == 0) fl = build_probe(frame, target_ssid, 1);
        else if (kind == 1) fl = build_probe(frame, NULL, 0);
        else fl = build_probe(frame, target_ssid, 0);
        frame[22] = (uint8_t)((seq & 0x0f) << 4);
        frame[23] = (uint8_t)(seq >> 4);

        cyc_txdone_seen = 0;
        cyc_resp_seen = 0;
        cyc_ack_seen = 0;
        cyc_t_txdone_ps = 0;
        cyc_t_resp_ps = 0;
        cyc_t_ack_ps = 0;
        cyc_seq = seq;
        uint32_t pre_regs[NSLOT][3];
        for (int k = 0; k < NSLOT; k++)
            for (int o = 0; o < 3; o++) pre_regs[k][o] = slot_reg(k, o * 4);
        cyc_t3_seen = 0;
        cyc_t_before_ps = read_t1();
        cycle_active = 1;
        esp_err_t err = esp_wifi_80211_tx(WIFI_IF_STA, frame, fl, false);
        sent++;
        sent_by_kind[kind]++;
        if (err != ESP_OK) tx_err++;

        int64_t deadline = esp_timer_get_time() + WAIT_MS * 1000;
        while (!cyc_resp_seen && !cyc_ack_seen &&
               esp_timer_get_time() < deadline) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        int64_t grace = esp_timer_get_time() + 2000;
        while (!cyc_txdone_seen && esp_timer_get_time() < grace) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        cycle_active = 0;
        {
            int found = -1;
            int64_t best_t1 = 0, best_t4 = 0;
            for (int k = 0; k < NSLOT; k++) {
                uint32_t cyc = slot_reg(k, 0), dec = slot_reg(k, 4),
                         toa = slot_reg(k, 8);
                if (cyc == pre_regs[k][0] && dec == pre_regs[k][1] &&
                    toa == pre_regs[k][2]) continue;
                int64_t t1 = slot_t1_ps(cyc, dec);
                int64_t d = t1 - (int64_t)cyc_t_before_ps;
                if (d > -5000000000LL && d < 60000000000LL) {
                    found = k; best_t1 = t1;
                    best_t4 = slot_t4_ps(dec, toa);
                }
            }
            if (found >= 0) {
                slot_found++; slot_hist[found]++;
                add_sample(slot_t1_samples, &n_slot_t1,
                           (best_t1 - (int64_t)cyc_t_before_ps) / 1000);
                int64_t d41 = (best_t4 - best_t1) / 1000;
                if (d41 > 0 && d41 < 1000000)
                    add_sample(t4_t1_samples, &n_t4_t1, d41);
            } else slot_missing++;
        }

        if (!cyc_resp_seen && !cyc_ack_seen) timeouts++;
        if (cyc_txdone_seen)
            add_sample(queue_samples, &n_queue,
                       (int64_t)((cyc_t_txdone_ps - cyc_t_before_ps) / 1000));
        if (cyc_resp_seen) {
            resp_by_kind[kind]++;
            add_sample(total_samples, &n_total,
                       (int64_t)((cyc_t_resp_ps - cyc_t_before_ps) / 1000));
            if (cyc_txdone_seen)
                add_sample(air_samples, &n_air,
                           (int64_t)(((int64_t)cyc_t_resp_ps -
                                      (int64_t)cyc_t_txdone_ps) / 1000));
        }
        if (cyc_ack_seen)
            add_sample(ack_samples, &n_ack,
                       (int64_t)((cyc_t_ack_ps - cyc_t_before_ps) / 1000));

        prev_t_before_ps = cyc_t_before_ps;
        prev_resp_seen = cyc_resp_seen;
        prev_txdone_seen = cyc_txdone_seen;

        if (esp_timer_get_time() >= next_report_us) {
            sec++;
            next_report_us += 1000000;
            uint32_t sent_sec = sent - prev_sent;
            printf("[probe10] sec=%lu total_min_us=%.1f rssi=%d "
                   "resp_rssi=%d ack_rssi=%d resp_rate=%.1f%% "
                   "sent_sec=%lu sent=%lu timeouts_sec=%lu "
                   "timeouts=%lu\n",
                   (unsigned long)sec,
                   n_total ? window_min(total_samples, n_total) / 1000.0
                           : 0.0,
                   (int)last_rssi, (int)last_resp_rssi,
                   (int)last_ack_rssi,
                   sent_sec ? 100.0 * n_total / sent_sec : 0.0,
                   (unsigned long)sent_sec,
                   (unsigned long)sent,
                   (unsigned long)(timeouts - prev_timeouts),
                   (unsigned long)timeouts);
            prev_sent = sent;
            prev_timeouts = timeouts;
            printf("[probe10] sent=%lu (dir=%lu wild=%lu bcssid=%lu) "
                   "tx_err=%lu raw_tx_done=%lu seq_mismatch=%lu "
                   "late_resp=%lu late_txdone=%lu rx_total=%lu\n",
                   (unsigned long)sent, (unsigned long)sent_by_kind[0],
                   (unsigned long)sent_by_kind[1],
                   (unsigned long)sent_by_kind[2],
                   (unsigned long)tx_err,
                   (unsigned long)raw_tx_done_count,
                   (unsigned long)seq_mismatch,
                   (unsigned long)late_resp,
                   (unsigned long)late_txdone,
                   (unsigned long)rx_total);
            printf("[probe10] rx beacon=%lu probe_resp=%lu ack=%lu data=%lu "
                   "other=%lu ack_to_us=%lu target beacon=%lu "
                   "probe_resp=%lu resp_by_kind dir=%lu wild=%lu "
                   "bcssid=%lu\n",
                   (unsigned long)cnt_beacon, (unsigned long)cnt_probe_resp,
                   (unsigned long)cnt_ack, (unsigned long)cnt_data,
                   (unsigned long)cnt_other, (unsigned long)ack_to_us,
                   (unsigned long)tgt_beacon,
                   (unsigned long)tgt_probe_resp,
                   (unsigned long)resp_by_kind[0],
                   (unsigned long)resp_by_kind[1],
                   (unsigned long)resp_by_kind[2]);
            print_stats("queue ", queue_samples, n_queue, sent_sec);
            print_stats("air   ", air_samples, n_air, sent_sec);
            print_stats("total ", total_samples, n_total, sent_sec);
            print_stats("ack_rtt", ack_samples, n_ack, sent_sec);
            print_stats("late  ", late_samples, n_late, sent_sec);
            print_stats("slot_t1", slot_t1_samples, n_slot_t1, sent_sec);
            print_stats("t4_t1 ", t4_t1_samples, n_t4_t1, sent_sec);
            print_stats("t3_t2 ", t3_t2_samples, n_t3_t2, sent_sec);
            printf("[probe10] slot_found=%lu slot_missing=%lu hist:",
                   (unsigned long)slot_found,
                   (unsigned long)slot_missing);
            for (int k = 0; k < NSLOT; k++)
                if (slot_hist[k]) printf(" k%d=%lu", k,
                                          (unsigned long)slot_hist[k]);
            printf("\n");
            printf("[probe10] note: air<0 means resp arrived before "
                   "txdone callback (cb delay); total is RTT. "
                   "stats are per-second window, reset now.\n");
            n_queue = n_air = n_total = n_ack = n_late = 0;
            n_slot_t1 = n_t4_t1 = n_t3_t2 = 0;
        }
    }
}
