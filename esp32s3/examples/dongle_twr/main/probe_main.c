/* libopenrtt probe v21 for ESP32-S3 (GNPE dongle): dongle-to-dongle
 * timestamp exchange (SS-TWR), no AP / no tethering needed.
 *
 * Same firmware on both dongles. Default role: responder
 * (receiver/repeater). Type "m" + Enter on the serial console of
 * ONE dongle to start measuring (initiator); "s" stops and returns
 * to responder, "r" responder, "h" help, "c6" set channel.
 *
 * Protocol (fixed channel, promiscuous, raw 802.11 data frames):
 *   POLL   initiator -> broadcast (unicast once peer is known)
 *   RESP   responder -> initiator, payload carries t2
 *   REPORT responder -> initiator, payload carries t2 and t3
 * t1 = initiator TX-slot latch of POLL departure
 * t2 = responder RX hardware latch of POLL arrival
 * t3 = responder TX-slot latch of RESP departure
 * t4 = initiator RX hardware latch of RESP arrival
 * ToF = ((t4-t1) - (t3-t2)) / 2   (SS-TWR)
 * Responder processing/queue delay is inside (t3-t2) as latched
 * values, so it cancels; only clock drift during the turnaround
 * and fixed TX/RX latch offsets remain. Absolute distance needs
 * one-point calibration; relative change is the first target
 * (4 m vs 2 m differs by ~6.7 ns one-way).
 * v21: empirical baseline (first accepted summary median), NOT a
 * theoretical airtime subtraction. v17 cluster was ~101 us vs the
 * 136.7 us 11M_S airtime estimate: TX/RX latches are not both at
 * frame start/end (RX latch appears near PLCP end), and the v16
 * responder used the unfixed default TX rate, so the two legs had
 * different airtimes. Fixed 1M_L both legs + baseline delta only.
 *
 * TX slot registers verified on S3 / IDF v6.1.1 (see v10-v13):
 * slot k at 0x60034338-76*k (+0 TOD_CYC, +4 TOD_DEC, +8 TOA),
 * t ticks = ((80*cyc + ((int32)(dec&0x7f)-640)) << 3),
 * 1 tick = 1562.5 ps. RX timestamp comes from libopenrtt hook.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "libopenrtt.h"
#include "esp_idf_version.h"
#include "driver/usb_serial_jtag.h"
/* strings-visible build identity */
static const char build_id[] = "probe21 ESP-IDF " IDF_VER " libopenrtt upstream-MIT S3 SS-TWR";

#define SLOT_BASE 0x60034338u
#define SLOT_STRIDE 76
#define NSLOT 16
#define DEFAULT_CHANNEL 1
#define CYCLE_MS 100
#define WAIT_MS 90

static uint32_t slot_reg(int k, int off)
{
    return *(volatile uint32_t *)(SLOT_BASE - SLOT_STRIDE * k + off);
}
static int64_t ticks_to_ps(int64_t t) { return t * 1562 + t / 2; }
static int64_t slot_t1_ps(uint32_t cyc, uint32_t dec)
{
    int64_t ticks = ((int64_t)80 * cyc + ((int32_t)(dec & 0x7f) - 640)) << 3;
    return ticks_to_ps(ticks);
}

#define MSG_POLL 1
#define MSG_RESP 2
#define MSG_REPORT 3
#define HDR_LEN 24
#define PAY_LEN 28 /* magic4 ver1 type1 pad2 seq4 t2 8 t3 8 */
#define FRAME_LEN (HDR_LEN + PAY_LEN)

typedef struct {
    uint8_t type;
    uint32_t seq;
    int64_t rx_ts_ps;
    int64_t t2_ps;
    int64_t t3_ps;
    uint8_t src[6];
    int8_t rssi;
    uint8_t rate;
    uint8_t bb_format;
} evt_t;

static uint8_t our_mac[6];
static volatile int measuring = 0;
static volatile uint8_t channel = DEFAULT_CHANNEL;
/* TX power presets: API unit 0.25 dBm, valid 8..84, quantized.
 * SMALL 28=7dBm, MEDIUM 52=13dBm (default), LARGE 80=20dBm.
 * This is a maximum cap for Wi-Fi TX; raw 802.11 frames use the
 * same MAC/PHY path, so the cap is expected to apply, but the
 * API docs do not separately guarantee raw-frame behavior. */
static const int8_t tx_power_values[3] = {28, 52, 80};
static const char *tx_power_names[3] = {"SMALL", "MEDIUM", "LARGE"};
static volatile int tx_power_idx = 2; /* LARGE default in v21: max SNR for jitter test */
static volatile int tx_rate_idx = 0; /* 0=1M_L 1=11M_S 2=54M OFDM */
static volatile int reset_stats_req = 0;
static QueueHandle_t poll_queue, resp_queue;
static volatile uint32_t rx_frames = 0, rx_ours = 0, tx_done_cnt = 0;

static void put_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static void put_i64(uint8_t *p, int64_t v) { memcpy(p, &v, 8); }
static uint32_t get_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static int64_t get_i64(const uint8_t *p) { int64_t v; memcpy(&v, p, 8); return v; }

static int build_frame(uint8_t *frame, const uint8_t *dst, uint8_t type,
                       uint32_t seq, int64_t t2, int64_t t3)
{
    memset(frame, 0, FRAME_LEN);
    frame[0] = 0x08; /* data, subtype 0 */
    frame[1] = 0x00;
    memcpy(frame + 4, dst, 6);
    memcpy(frame + 10, our_mac, 6);
    memcpy(frame + 16, our_mac, 6);
    frame[22] = (uint8_t)((seq & 0x0f) << 4);
    frame[23] = (uint8_t)((seq >> 4) & 0xff);
    uint8_t *p = frame + HDR_LEN;
    memcpy(p, "RTT1", 4);
    p[4] = 1; /* version */
    p[5] = type;
    put_u32(p + 8, seq);
    put_i64(p + 12, t2);
    put_i64(p + 20, t3);
    return FRAME_LEN;
}

/* Snapshot all slots, send frame, poll for changed slot.
 * Returns latched departure time ps, or 0 on timeout. */
static int64_t send_and_latch(const uint8_t *frame, int len)
{
    uint32_t pre[NSLOT][2];
    for (int k = 0; k < NSLOT; k++) {
        pre[k][0] = slot_reg(k, 0);
        pre[k][1] = slot_reg(k, 4);
    }
    if (esp_wifi_80211_tx(WIFI_IF_STA, frame, len, false) != ESP_OK)
        return 0;
    int64_t deadline = esp_timer_get_time() + 50000;
    while (esp_timer_get_time() < deadline) {
        for (int k = 0; k < NSLOT; k++) {
            uint32_t cyc = slot_reg(k, 0), dec = slot_reg(k, 4);
            if (cyc != pre[k][0] || dec != pre[k][1])
                return slot_t1_ps(cyc, dec);
        }
        taskYIELD();
    }
    return 0;
}

static void on_rx(uint64_t rx_ts_ps, wifi_promiscuous_pkt_t *pkt)
{
    rx_frames++;
    if (!pkt || pkt->rx_ctrl.sig_len < FRAME_LEN) return;
    const uint8_t *f = pkt->payload;
    if (f[0] != 0x08) return;
    const uint8_t *p = f + HDR_LEN;
    if (memcmp(p, "RTT1", 4) != 0 || p[4] != 1) return;
    if (memcmp(f + 10, our_mac, 6) == 0) return; /* our own frame */
    rx_ours++;
    evt_t e = {0};
    e.type = p[5];
    e.seq = get_u32(p + 8);
    e.t2_ps = get_i64(p + 12);
    e.t3_ps = get_i64(p + 20);
    e.rx_ts_ps = (int64_t)rx_ts_ps;
    memcpy(e.src, f + 10, 6);
    e.rssi = pkt->rx_ctrl.rssi;
    e.rate = pkt->rx_ctrl.rate;
    e.bb_format = pkt->rx_ctrl.sig_mode;
    xQueueSend(e.type == MSG_POLL ? poll_queue : resp_queue, &e, 0);
}

static void on_tx_done(const esp_80211_tx_info_t *info)
{
    (void)info;
    tx_done_cnt++;
}

static void responder_task(void *arg)
{
    (void)arg;
    uint32_t polls = 0;
    int64_t ta_min = 0, ta_max = 0, ta_sum = 0;
    while (1) {
        evt_t e;
        if (xQueueReceive(poll_queue, &e, pdMS_TO_TICKS(1000)) != pdTRUE)
            continue;
        if (measuring) continue; /* initiator does not answer polls */
        if (e.type != MSG_POLL) continue;
        static uint8_t frame[FRAME_LEN];
        static const uint8_t bc[6]={0xff,0xff,0xff,0xff,0xff,0xff};
        build_frame(frame, bc, MSG_RESP, e.seq, e.rx_ts_ps, 0);
        int64_t t3 = send_and_latch(frame, FRAME_LEN);
        build_frame(frame, bc, MSG_REPORT, e.seq, e.rx_ts_ps, t3);
        esp_wifi_80211_tx(WIFI_IF_STA, frame, FRAME_LEN, false);
        polls++;
        if (t3 > 0) {
            int64_t ta_us = (t3 - e.rx_ts_ps) / 1000000;
            if (polls == 1 || ta_us < ta_min) ta_min = ta_us;
            if (polls == 1 || ta_us > ta_max) ta_max = ta_us;
            ta_sum += ta_us;
        }
        if (polls <= 3 || polls % 20 == 0)
            printf("[probe21] resp polls=%lu seq=%lu rssi=%d "
                   "turnaround_us min=%lld mean=%lld max=%lld "
                   "peer=..%02x:%02x:%02x\n",
                   (unsigned long)polls, (unsigned long)e.seq, e.rssi,
                   (long long)ta_min,
                   (long long)(polls ? ta_sum / polls : 0),
                   (long long)ta_max, e.src[3], e.src[4], e.src[5]);
    }
}

/* POLL events go to poll_queue, RESP/REPORT to resp_queue, so
 * the two role tasks never steal each other's events. */

static int cmp_i64(const void *a, const void *b)
{
    int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

static void initiator_task(void *arg)
{
    (void)arg;
    uint32_t seq = 0, sent = 0, got_resp = 0, got_report = 0, timeouts = 0, rejected = 0;
    uint8_t peer[6] = {0};
    int have_peer = 0, consec_timeout = 0;
    int64_t tof_samples[128]; int8_t rssi_samples[128];
    int n_samp = 0;
    int64_t tof_min_all = 0; int64_t baseline_med = 0;
    while (1) {
        if (!measuring) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        if (reset_stats_req) {
            reset_stats_req = 0; n_samp = 0; baseline_med = 0; tof_min_all = 0;
            sent = got_resp = got_report = timeouts = rejected = 0;
            printf("[probe21] stats/baseline reset\n"); fflush(stdout);
        }
        seq++;
        static uint8_t frame[FRAME_LEN];
        static const uint8_t bcast[6] = {0xff,0xff,0xff,0xff,0xff,0xff};
        build_frame(frame, bcast, MSG_POLL, seq, 0, 0); /* always broadcast: unicast to unassociated peer triggers ACK-wait/retry storms */
        /* drain stale events */
        evt_t e;
        while (xQueueReceive(resp_queue, &e, 0) == pdTRUE) {}
        int64_t t1 = send_and_latch(frame, FRAME_LEN);
        sent++;
        int64_t t4 = 0, t2 = 0, t3 = 0;
        int8_t rssi = 0; uint8_t rx_rate = 0, rx_bb = 0;
        int64_t deadline = esp_timer_get_time() + WAIT_MS * 1000;
        while (esp_timer_get_time() < deadline && !(t4 && t3)) {
            int64_t remain_ms = (deadline - esp_timer_get_time()) / 1000;
            if (remain_ms <= 0) break;
            if (xQueueReceive(resp_queue, &e,
                              pdMS_TO_TICKS((uint32_t)remain_ms)) != pdTRUE)
                break;
            if (e.seq != seq) continue;
            if (e.type == MSG_RESP && !t4) {
                t4 = e.rx_ts_ps; rssi = e.rssi; rx_rate = e.rate; rx_bb = e.bb_format;
                memcpy(peer, e.src, 6); have_peer = 1;
                got_resp++;
            } else if (e.type == MSG_REPORT && !t3) {
                t2 = e.t2_ps; t3 = e.t3_ps;
                got_report++;
            }
        }
        if (t1 && t4 && t3) {
            consec_timeout = 0;
            int64_t tof_ns = (((t4 - t1) - (t3 - t2)) / 2) / 1000;
            int64_t ta_us = (t3 - t2) / 1000000;
            int64_t rtt_us = (t4 - t1) / 1000000;
            /* Outlier filter (v17: tof 838k..89M ns, negative
             * turnaround, from slot-latch races / stale REPORT).
             * Valid v17 cluster: tof ~101 us, ta 459..638 us,
             * rtt 679..824 us. 1M_L airtime is longer, so bounds
             * are generous but exclude the observed outliers. */
            int ok = (tof_ns > 50000 && tof_ns < 300000 &&
                      ta_us > 0 && ta_us < 5000 &&
                      rtt_us > 0 && rtt_us < 20000);
            if (!ok) {
                rejected++;
                printf("[probe21] reject seq=%lu tof_ns=%lld "
                       "turnaround_us=%lld rtt_us=%lld rssi=%d "
                       "rate=%u bb=%u rejected=%lu\n",
                       (unsigned long)seq, (long long)tof_ns,
                       (long long)ta_us, (long long)rtt_us, rssi,
                       rx_rate, rx_bb, (unsigned long)rejected);
            } else {
                if (!tof_min_all || tof_ns < tof_min_all) tof_min_all = tof_ns;
                if (n_samp < 128) { rssi_samples[n_samp] = rssi; tof_samples[n_samp++] = tof_ns; }
                printf("[probe21] seq=%lu tof_ns=%lld "
                       "delta_base_ns=%lld turnaround_us=%lld "
                       "rtt_us=%lld rssi=%d rate=%u bb=%u\n",
                       (unsigned long)seq, (long long)tof_ns,
                       (long long)(baseline_med ? tof_ns - baseline_med : 0),
                       (long long)ta_us, (long long)rtt_us, rssi,
                       rx_rate, rx_bb);
            }
        } else {
            timeouts++;
            if (++consec_timeout >= 20) { have_peer = 0; consec_timeout = 0; }
            if (timeouts <= 3 || timeouts % 20 == 0)
                printf("[probe21] timeout seq=%lu t1=%d resp=%d report=%d "
                       "(peer responder running? same channel %u?)\n",
                       (unsigned long)seq, t1 != 0, t4 != 0, t3 != 0,
                       channel);
        }
        if (n_samp >= 100) {
            qsort(tof_samples, n_samp, sizeof(int64_t), cmp_i64);
            int64_t sum = 0; int rssi_sum = 0;
            for (int i = 0; i < n_samp; i++) { sum += tof_samples[i]; rssi_sum += rssi_samples[i]; }
            int64_t mean_ns = sum / n_samp;
            double var = 0; for (int i = 0; i < n_samp; i++) { double d = (double)(tof_samples[i]-mean_ns); var += d*d; }
            double sd_ns = __builtin_sqrt(var / n_samp);
            int64_t trim_sum = 0; int trim_n = 0;
            for (int i = n_samp/10; i < n_samp - n_samp/10; i++) { trim_sum += tof_samples[i]; trim_n++; }
            if (!baseline_med) baseline_med = tof_samples[n_samp/2];
            printf("[probe21] summary n=%d tof_ns min=%lld med=%lld "
                   "mean=%lld trim=%lld sd=%.0f p10=%lld p90=%lld rssi_mean=%.1f max=%lld delta_med_ns=%lld delta_med_m=%.2f "
                   "tof_min_all_ns=%lld sent=%lu resp=%lu report=%lu "
                   "timeouts=%lu rejected=%lu baseline_med_ns=%lld\n",
                   n_samp, (long long)tof_samples[0],
                   (long long)tof_samples[n_samp / 2],
                   (long long)mean_ns,
                   (long long)(trim_n ? trim_sum/trim_n : 0), sd_ns,
                   (long long)tof_samples[n_samp/10],
                   (long long)tof_samples[n_samp - n_samp/10 - 1],
                   (double)rssi_sum / n_samp,
                   (long long)tof_samples[n_samp - 1],
                   (long long)(tof_samples[n_samp/2]-baseline_med), (tof_samples[n_samp/2]-baseline_med) * 0.299792458,
                   (long long)tof_min_all, (unsigned long)sent,
                   (unsigned long)got_resp, (unsigned long)got_report,
                   (unsigned long)timeouts, (unsigned long)rejected,
                   (long long)baseline_med);
            n_samp = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(CYCLE_MS));
    }
}


/* ---- ST7735 80x160 status display (GNPE pins, hardware-verified in
 * gnpe_face/gnpe_ui: SCLK10 MOSI11 CS12 DC13 RST14, col offset 24,
 * MADCTL 0xC8, SPI2 20MHz). State changes only; drawn from app_main
 * command handling, never from measurement/responder/RX paths. ---- */
#define LCD_W 80
#define LCD_H 160
static spi_device_handle_t s_lcd;
static uint16_t s_fb[LCD_W * LCD_H];
static int s_lcd_ok;
static SemaphoreHandle_t s_lcd_mutex;
static void lcd_cmd(uint8_t c){ gpio_set_level(13,0); spi_transaction_t t={.length=8,.tx_buffer=&c}; spi_device_polling_transmit(s_lcd,&t); }
static void lcd_data(const uint8_t*d,size_t n){ gpio_set_level(13,1); spi_transaction_t t={.length=n*8,.tx_buffer=d}; spi_device_polling_transmit(s_lcd,&t); }
static void lcd_cd(uint8_t c,const uint8_t*d,size_t n){ lcd_cmd(c); if(n) lcd_data(d,n); }
/* 3x5 micro font, rows top-bottom, bits left-right */
static const char *glyph(char ch){
    switch(ch){
    case 'A': return "010101111101101"; case 'B': return "110101110101110";
    case 'C': return "011100100100011"; case 'D': return "110101101101110";
    case 'E': return "111100110100111"; case 'F': return "111100110100100";
    case 'G': return "011100101101011"; case 'H': return "101101111101101";
    case 'I': return "111010010010111"; case 'J': return "001001001101010";
    case 'K': return "101101110101101"; case 'L': return "100100100100111";
    case 'M': return "101111111101101"; case 'N': return "101111111111101";
    case 'O': return "010101101101010"; case 'P': return "110101110100100";
    case 'Q': return "010101101110011"; case 'R': return "110101110101101";
    case 'S': return "011100010001110"; case 'T': return "111010010010010";
    case 'U': return "101101101101111"; case 'V': return "101101101101010";
    case 'W': return "101101111111101"; case 'X': return "101101010101101";
    case 'Y': return "101101010010010"; case 'Z': return "111001010100111";
    case '0': return "111101101101111"; case '1': return "010110010010111";
    case '2': return "110001010100111"; case '3': return "110001010001110";
    case '4': return "101101111001001"; case '5': return "111100110001110";
    case '6': return "011100110101010"; case '7': return "111001010010010";
    case '8': return "010101010101010"; case '9': return "010101011001110";
    case ':': return "000010000010000"; case '.': return "000000000000010";
    case '-': return "000000111000000"; case '/': return "001001010100100";
    case '+': return "000010111010000"; case '=': return "000111000111000";
    default: return "000000000000000"; }
}
static void lcd_text(int x,int y,const char*s,uint16_t c,int scale){
    for(;*s;s++,x+=4*scale){ char ch=*s; if(ch>='a'&&ch<='z')ch-=32;
        const char*g=glyph(ch);
        for(int j=0;j<5;j++)for(int i=0;i<3;i++) if(g[j*3+i]=='1')
            for(int dy=0;dy<scale;dy++)for(int dx=0;dx<scale;dx++){
                int px=x+i*scale+dx, py=y+j*scale+dy;
                if(px>=0&&px<LCD_W&&py>=0&&py<LCD_H) s_fb[py*LCD_W+px]=c; } }
}
static void lcd_flush(void){
    if(!s_lcd_ok) return;
    uint8_t ca[4]={0,24,0,24+LCD_W-1}, ra[4]={0,0,0,LCD_H-1};
    lcd_cd(0x2A,ca,4); lcd_cd(0x2B,ra,4); lcd_cmd(0x2C);
    static uint8_t buf[LCD_W*16*2]; gpio_set_level(13,1);
    for(int y=0;y<LCD_H;y+=16){
        for(int i=0;i<LCD_W*16;i++){ uint16_t v=s_fb[y*LCD_W+i]; buf[2*i]=v>>8; buf[2*i+1]=v&0xFF; }
        spi_transaction_t t={.length=sizeof(buf)*8,.tx_buffer=buf};
        spi_device_polling_transmit(s_lcd,&t); }
}
static void display_state(const char *mode){
    if(!s_lcd_ok) return;
    if(s_lcd_mutex) xSemaphoreTake(s_lcd_mutex, portMAX_DELAY);
    for(int i=0;i<LCD_W*LCD_H;i++) s_fb[i]=0xFFFF; /* white bg */
    lcd_text(4,6,"PROBE21",0x0000,2);
    lcd_text(4,24,"SS-TWR",0x4208,2);
    lcd_text(4,48,"MODE",0x4208,2);
    lcd_text(4,62,mode, measuring?0x04A0:0x0000,2);
    char line[24];
    snprintf(line,sizeof(line),"CH %u",channel);
    lcd_text(4,86,line,0x0000,2);
    snprintf(line,sizeof(line),"TX %s %dDBM",tx_power_names[tx_power_idx],tx_power_values[tx_power_idx]/4);
    lcd_text(4,100,line,0x0000,1);
    snprintf(line,sizeof(line),"RATE %s",tx_rate_idx==0?"1M_L":tx_rate_idx==1?"11M_S":"54M");
    lcd_text(4,108,line,0x0000,1);
    snprintf(line,sizeof(line),"MAC ..%02X%02X%02X",our_mac[3],our_mac[4],our_mac[5]);
    lcd_text(4,112,line,0x4208,1);
    lcd_text(4,128,"BOOT=ROLE 2X=RATE",0x4208,1);
    lcd_text(4,138,"HOLD=POWER P=POWER",0x4208,1);
    lcd_flush();
    if(s_lcd_mutex) xSemaphoreGive(s_lcd_mutex);
}
static void display_init(void){
    gpio_config_t out={.pin_bit_mask=(1ULL<<13)|(1ULL<<14)|(1ULL<<12),.mode=GPIO_MODE_OUTPUT};
    gpio_config(&out);
    spi_bus_config_t bus={.mosi_io_num=11,.miso_io_num=-1,.sclk_io_num=10,
        .quadwp_io_num=-1,.quadhd_io_num=-1,.max_transfer_sz=LCD_W*16*2};
    if(spi_bus_initialize(SPI2_HOST,&bus,SPI_DMA_CH_AUTO)!=ESP_OK) return;
    spi_device_interface_config_t dev={.clock_speed_hz=20*1000*1000,.mode=0,.spics_io_num=12,.queue_size=1};
    if(spi_bus_add_device(SPI2_HOST,&dev,&s_lcd)!=ESP_OK) return;
    gpio_set_level(14,0); vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(14,1); vTaskDelay(pdMS_TO_TICKS(120));
    lcd_cmd(0x11); vTaskDelay(pdMS_TO_TICKS(120));
    lcd_cd(0x3A,(uint8_t[]){0x05},1);
    lcd_cd(0x36,(uint8_t[]){0xC8},1);
    lcd_cmd(0x20); lcd_cmd(0x13); vTaskDelay(pdMS_TO_TICKS(10));
    /* gram_clear: glass extends past the 80x160 window (right
     * ~3 lines, bottom 1 line, verified in gnpe_ui.c). Fill the
     * full 132x162 GRAM white before display-on, else unwritten
     * edge cells keep power-on noise. fb/flush geometry checked:
     * 80x160 exact, 16-row chunks, 2560-byte even transfers, so
     * this is not a buffer byte-boundary issue. */
    { uint8_t ca[4]={0,0,0,131}, ra[4]={0,0,0,161};
      lcd_cd(0x2A,ca,4); lcd_cd(0x2B,ra,4); lcd_cmd(0x2C);
      static uint8_t ff[2560]; memset(ff,0xFF,sizeof(ff));
      gpio_set_level(13,1);
      for(int i=0;i<132*162*2;i+=(int)sizeof(ff)){
          spi_transaction_t t={.length=sizeof(ff)*8,.tx_buffer=ff};
          spi_device_polling_transmit(s_lcd,&t); } }
    lcd_cmd(0x29);
    s_lcd_ok=1;
    printf("[probe21] display init ok\n"); fflush(stdout);
}

static void print_help(void)
{
    printf("[probe21] role=%s channel=%u tx_power=%s %ddBm (%d x0.25dBm) mac=..%02x:%02x:%02x\n"
           "[probe21] BOOT short=toggles responder/measure, double-click=cycle TX rate, long(>=800ms)=cycle TX power\n"
           "[probe21] commands (NO Enter needed): m=measure s/r=responder "
           "p=cycle TX power 1/2/3=small/medium/large t=cycle TX rate(1M_L/11M_S/54M) "
           "b=reset baseline/stats h=help c<NN>=channel two digits e.g. c06 c01 c13\n",
           measuring ? "initiator" : "responder", channel,
           tx_power_names[tx_power_idx], tx_power_values[tx_power_idx]/4,
           tx_power_values[tx_power_idx],
           our_mac[3], our_mac[4], our_mac[5]);
}

static void heartbeat_task(void *arg)
{
    (void)arg;
    uint32_t sec = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        sec++;
        printf("[probe21] alive sec=%lu role=%s ch=%u tx=%s/%ddBm rx_frames=%lu rx_ours=%lu tx_done=%lu (BOOT=toggle hold=power m=measure p=power h=help)\n",
               (unsigned long)sec, measuring ? "initiator" : "responder",
               channel, tx_power_names[tx_power_idx],
               tx_power_values[tx_power_idx]/4,
               (unsigned long)rx_frames, (unsigned long)rx_ours,
               (unsigned long)tx_done_cnt);
        fflush(stdout);
    }
}


static void set_measuring(int on, const char *why)
{
    measuring = on;
    display_state(on ? "MEASURE" : "RESPONDER");
    printf("[probe21] %s -> role=%s\n", why,
           on ? "initiator (measuring)" : "responder");
    fflush(stdout);
}

static void set_tx_power_idx(int idx, const char *why)
{
    if (idx < 0 || idx > 2) return;
    tx_power_idx = idx;
    esp_err_t err = esp_wifi_set_max_tx_power(tx_power_values[idx]);
    int8_t actual = -1;
    esp_err_t gerr = esp_wifi_get_max_tx_power(&actual);
    display_state(measuring ? "MEASURE" : "RESPONDER");
    printf("[probe21] %s -> tx_power=%s set=%d (%ddBm) err=%d "
           "get=%d (%d.%02ddBm) get_err=%d\n", why,
           tx_power_names[idx], tx_power_values[idx],
           tx_power_values[idx]/4, err, actual,
           actual/4, (actual%4)*25, gerr);
    fflush(stdout);
}

static void set_tx_rate_idx(int idx, const char *why)
{
    static const wifi_phy_rate_t rates[3] = {WIFI_PHY_RATE_1M_L, WIFI_PHY_RATE_11M_S, WIFI_PHY_RATE_54M};
    static const char *names[3] = {"1M_L", "11M_S", "54M"};
    if (idx < 0 || idx > 2) return;
    tx_rate_idx = idx;
    esp_err_t err = esp_wifi_config_80211_tx_rate(WIFI_IF_STA, rates[idx]);
    reset_stats_req = 1;
    display_state(measuring ? "MEASURE" : "RESPONDER");
    printf("[probe21] %s -> tx_rate=%s err=%d (set same on peer; baseline reset)\n", why, names[idx], err);
    fflush(stdout);
}

/* BOOT button on GPIO0 (active low, internal pull-up).
 * Simple debounce: 3 stable samples at 20 ms, toggle on press,
 * wait for stable release. Polling only; never in RX/TX path. */
static void button_task(void *arg)
{
    (void)arg;
    gpio_config_t in = {.pin_bit_mask = (1ULL << 0),
                        .mode = GPIO_MODE_INPUT,
                        .pull_up_en = GPIO_PULLUP_ENABLE,
                        .pull_down_en = GPIO_PULLDOWN_DISABLE,
                        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&in);
    int stable = 1, count = 0;
    int64_t press_start_us = 0;
    int long_fired = 0;
    int pending_clicks = 0;
    int64_t last_release_us = 0;
    while (1) {
        int level = gpio_get_level(0);
        if (level == stable) {
            count = 0;
            if (stable == 0 && !long_fired &&
                esp_timer_get_time() - press_start_us >= 800000) {
                long_fired = 1;
                set_tx_power_idx((tx_power_idx + 1) % 3,
                                 "BOOT long press");
            }
        } else if (++count >= 3) {
            stable = level;
            count = 0;
            if (stable == 0) {
                press_start_us = esp_timer_get_time();
                long_fired = 0;
            } else if (!long_fired) {
                pending_clicks++;
                last_release_us = esp_timer_get_time();
            }
        }
        if (pending_clicks > 0 && stable == 1 &&
            esp_timer_get_time() - last_release_us >= 450000) {
            if (pending_clicks >= 2)
                set_tx_rate_idx((tx_rate_idx + 1) % 3, "BOOT double-click");
            else
                set_measuring(!measuring, "BOOT button");
            pending_clicks = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void set_channel_cmd(int ch)
{
    if (ch >= 1 && ch <= 13) {
        channel = (uint8_t)ch;
        esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
        reset_stats_req = 1;
        display_state(measuring ? "MEASURE" : "RESPONDER");
        printf("[probe21] channel=%u (set same on peer; baseline reset)\n", channel);
    } else printf("[probe21] channel must be 1-13\n");
    fflush(stdout);
}

/* Unified serial: NO Enter needed for any command.
 * m/s/r/h/p/t/b and 1/2/3 are single keys. Channel is c + two
 * digits (c06). Legacy c6 + Enter also works. */
static int chan_digits = -1; /* -1 idle, else first digit value or -2 awaiting first */
static void handle_key(int c)
{
    if (chan_digits == -2) {
        if (c >= '0' && c <= '9') { chan_digits = c - '0'; return; }
        chan_digits = -1; /* fall through */
    } else if (chan_digits >= 0) {
        if (c >= '0' && c <= '9') { int ch = chan_digits * 10 + (c - '0'); chan_digits = -1; set_channel_cmd(ch); return; }
        if (c == '\r' || c == '\n') { int ch = chan_digits; chan_digits = -1; set_channel_cmd(ch); return; }
        chan_digits = -1;
    }
    switch (c) {
    case 'm': case 'M': set_measuring(1, "serial m"); break;
    case 's': case 'S': case 'r': case 'R': set_measuring(0, "serial s/r"); break;
    case 'p': case 'P': set_tx_power_idx((tx_power_idx + 1) % 3, "serial p"); reset_stats_req = 1; break;
    case '1': case '2': case '3': set_tx_power_idx(c - '1', "serial digit"); reset_stats_req = 1; break;
    case 't': case 'T': set_tx_rate_idx((tx_rate_idx + 1) % 3, "serial t"); break;
    case 'b': case 'B': reset_stats_req = 1; printf("[probe21] baseline/stats reset requested\n"); fflush(stdout); break;
    case 'c': case 'C': chan_digits = -2; printf("[probe21] channel: type two digits e.g. 06\n"); fflush(stdout); break;
    case 'h': case 'H': case '?': print_help(); break;
    case '\r': case '\n': case ' ': case '\t': break;
    default: printf("[probe21] unknown key '%c', h for help\n", c); fflush(stdout); break;
    }
}

void app_main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stdin, NULL, _IONBF, 0);
    vTaskDelay(pdMS_TO_TICKS(1500)); /* let USB Serial/JTAG host attach */
    printf("\n[probe21] ==== libopenrtt S3 dongle-to-dongle SS-TWR probe v21 ====\n");
    printf("[probe21] %s\n[probe21] boot banner; heartbeat follows every 1s\n", build_id);
    fflush(stdout);
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    printf("[probe21] wifi started\n"); fflush(stdout);
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    esp_err_t rerr = esp_wifi_config_80211_tx_rate(WIFI_IF_STA, WIFI_PHY_RATE_1M_L);
    printf("[probe21] tx_rate 1M_L set err=%d (robust sensitivity; airtime const, empirical baseline)\n", rerr);
    {
        int8_t before = -1;
        esp_err_t berr = esp_wifi_get_max_tx_power(&before);
        printf("[probe21] tx_power before set: get=%d (%d.%02ddBm) err=%d "
               "(menuconfig/PHY default max is 20dBm)\n",
               before, before/4, (before%4)*25, berr);
    }
    set_tx_power_idx(2, "default LARGE");
    esp_wifi_get_mac(WIFI_IF_STA, our_mac);

    s_lcd_mutex = xSemaphoreCreateMutex();
    display_init();
    display_state("RESPONDER");
    poll_queue = xQueueCreate(16, sizeof(evt_t));
    resp_queue = xQueueCreate(16, sizeof(evt_t));
    set_rx_cb(on_rx);
    wifi_promiscuous_filter_t filt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
    wifi_promiscuous_filter_t ctrl = {.filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_ALL};
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_ctrl_filter(&ctrl);
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_register_80211_tx_cb(on_tx_done));
    printf("[probe21] promiscuous+channel+tx_cb ok\n"); fflush(stdout);

    xTaskCreate(responder_task, "responder", 4096, NULL, 10, NULL);
    xTaskCreate(initiator_task, "initiator", 4096, NULL, 10, NULL);
    xTaskCreate(heartbeat_task, "heartbeat", 4096, NULL, 5, NULL);
    xTaskCreate(button_task, "button", 4096, NULL, 5, NULL);
    printf("[probe21] no AP needed, fixed channel %u, default role=responder\n",
           channel);
    print_help();
    printf("[probe21] press BOOT on ONE dongle (or type m) to measure; "
           "leave the other as responder\n");

    /* Serial input: do NOT use fgets(). On USB Serial/JTAG stdin
     * fgets() returned EOF immediately in v15 (log showed
     * "Returned from app_main()"), so the command loop exited
     * before any key was typed. Poll getchar() non-blocking,
     * clearerr() on EOF/EAGAIN, echo input, accept m/s/r/h as
     * single keys (no Enter needed), c<N> ends with CR or LF. */
    usb_serial_jtag_driver_config_t usj = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    esp_err_t uerr = usb_serial_jtag_driver_install(&usj);
    printf("[probe21] usb_serial_jtag driver install err=%d connected=%d\n",
           uerr, usb_serial_jtag_is_connected());
    while (1) {
        uint8_t buf[32];
        int n = (uerr == ESP_OK) ? usb_serial_jtag_read_bytes(buf, sizeof(buf), pdMS_TO_TICKS(100)) : 0;
        if (n <= 0) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        for (int i = 0; i < n; i++) {
            int c = buf[i];
            if (c != '\r' && c != '\n') { putchar(c); fflush(stdout); }
            handle_key(c);
        }
    }
}
