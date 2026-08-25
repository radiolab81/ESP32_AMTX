/*
 * ESP32 LW/MW-AM-Modulator, 2 Kanaele, INT32-LUT-NCO, 8-Bit-Parallel-DAC via I2S0
 * ESP-IDF 6.1
 
 * PORTS:
 *   UDP 1234 -> PCM-Samples (8-Bit) fuer NCO 0
 *   UDP 1235 -> PCM-Samples fuer NCO 1
 *   UDP 5000 -> Frequenz-Steuerung, Format "freq0:freq1" z.B. "603000:828000"
 *
 * PCM-ZULIEFERUNG:
 *   Wie beim PC-Modulator liefert ffmpeg bandbreitenbegrenztes 8-Bit-PCM
 *   (unsigned, Mitte=128) mit AUDIO_SAMPLE_RATE_HZ per UDP an, z.B.:
 *     ffmpeg -re -i input.wav -f u8 -ar 25000 -ac 1 udp://<ESP32-IP>:1234
 *
 * KALIBRIERUNG:
 *   MOD_GAIN_Q15 und DAC_DIVISOR ggf. am Oszi/SDR nachjustieren, siehe
 *   Kommentare unten (analog zu den *_int-Variablen im PC-Referenzcode).
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_intr_alloc.h"
#include "esp_rom_gpio.h"
#include "esp_task_wdt.h"

#include "soc/i2s_struct.h"
#include "soc/i2s_reg.h"
#include "soc/gpio_sig_map.h"
#include "soc/dport_reg.h"
#include "soc/soc.h"
#include "hal/gpio_ll.h"
#include "esp_private/periph_ctrl.h"

// Native lwIP RAW-Header
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"

#define TAG "AM_NCO_I2S"

// --- WLAN ---
#define WIFI_SSID   "Your_SSID"
#define WIFI_PASS   "Your_Wifi_Passwd"

// --- UDP PORTS ---
#define AUDIO_PORT_0   1234
#define AUDIO_PORT_1   1235
#define FREQ_CTRL_PORT 5000
#define NUM_CH         2

// --- HF-/DAC-PARAMETER ---
#define FS_HZ              4000000UL   // Ziel-Ausgangsrate: 4 MSPS
#define AUDIO_SAMPLE_RATE  25000UL     // PCM-Zulieferrate per ffmpeg

// --- Pinbelegung (I2S0-Parallelmodus) ---
static const int data_pins[8] = {
    GPIO_NUM_4,  GPIO_NUM_16, GPIO_NUM_17, GPIO_NUM_18,
    GPIO_NUM_19, GPIO_NUM_21, GPIO_NUM_22, GPIO_NUM_23
};
#define PCLK_PIN GPIO_NUM_25

// --- DMA-Deskriptor (identisch zum internen lldesc_t-Layout) ---
typedef struct lldesc_s {
    volatile uint32_t size  : 12;
    volatile uint32_t length: 12;
    volatile uint32_t offset: 5;
    volatile uint32_t sosf  : 1;
    volatile uint32_t eof   : 1;
    volatile uint32_t owner : 1;
    volatile const uint8_t *buf;
    volatile struct lldesc_s *empty;
} lldesc_t;

// --- Mehrsegment-Ring statt Einzelpuffer: jedes Segment wird laufend
//     nachgefuellt, sobald es die DMA "verlassen" hat (eof-Interrupt). ---
#define NUM_DESC          4
#define SAMPLES_PER_DESC  1000          // 1000 Samples @ 4 MS/s = 250 us / Segment
// 12-Bit-size-Feld der Deskriptoren: max. 4095 BYTE. Bei 16-Bit-Samples
// (Padding-Byte s. ESP32Siggen.c) macht 1000 Samples = 2000 Byte -> passt.

static uint16_t *dma_buf[NUM_DESC];      // je ein 16-Bit-Sample-Block pro Segment
static lldesc_t  dma_desc[NUM_DESC];

// Benachrichtigung ISR -> Fuell-Task: Bitmaske der fertig-gemeldeten Segmente
static TaskHandle_t fill_task_handle = NULL;

// ---------------------------------------------------------------------
// INT32-LUT-NCO: 32-Bit-Phasen-
// akkumulator, 12-Bit-Sinus-LUT (Q15, +-32767).
// ---------------------------------------------------------------------
#define LUT_BITS  12
#define LUT_SIZE  (1 << LUT_BITS)
static int16_t sine_lut[LUT_SIZE];

typedef struct {
    volatile uint32_t phase_inc;  // wird per Port 5000 aktualisiert
    uint32_t phase;                // laeuft nur im Fuell-Task (Core 1)
} nco_t;
static nco_t nco[NUM_CH];

static void init_sine_lut(void)
{
    for (int i = 0; i < LUT_SIZE; i++) {
        sine_lut[i] = (int16_t)lroundf(sinf(2.0f * (float)M_PI * i / LUT_SIZE) * 32767.0f);
    }
}

static inline uint32_t freq_to_phase_inc(uint32_t freq_hz)
{
    // Word = (Freq / FS_HZ) * 2^32 - analog zur FPGA-Variante, nur hier
    // gegen die tatsaechliche I2S-Ausgaberate FS_HZ statt eines externen Takts.
    return (uint32_t)(((double)freq_hz / (double)FS_HZ) * 4294967296.0);
}

// ---------------------------------------------------------------------
// PCM-Ringpuffer pro Audiokanal (Struktur/Verhalten wie im raw-UDP-
// Referenzcode: Zero-Order-Hold bei Jitter, Sync-Wartephase am Start,
// Wiedereinstieg in den Sync-Modus bei laengerem Underrun).
// ---------------------------------------------------------------------
#define AUDIO_RING_SIZE   4096   // Potenz von 2 fuer Bitmask-Wrap
#define PREBUFFER_SAMPLES 120

// Nach dem Rate-Akkumulator-Fix (s.u. in pcm_pull) zaehlt underrun_counter
// wieder korrekt in PCM-Sample-Einheiten (25 kHz) hoch, wie urspruenglich
// im raw-UDP-Referenzcode -> 50 Samples @ 25 kHz = 2 ms echte Funkstille.
#define UNDERRUN_LIMIT    50

typedef struct {
    uint8_t  storage[AUDIO_RING_SIZE];
    volatile uint32_t head;   // von lwIP/Core0 geschrieben
    volatile uint32_t tail;   // vom Fuell-Task/Core1 gelesen
    uint8_t  last_sample;     // Zero-Order-Hold-Backup, Mitte=128
    uint32_t underrun_counter;
    uint32_t rate_acc;        // Akkumulator fuer FS_HZ -> AUDIO_SAMPLE_RATE Ratenwandlung
    bool     is_streaming;
} pcm_ring_t;

static pcm_ring_t pcm_ring[NUM_CH];

// --- Debug-Telemetrie (Core1 -> Core0), je 1 Schreibzugriff/Segment (250us),
//     vernachlaessigbarer Overhead, kein printf() im Realtime-Pfad. ---
static volatile int32_t  dbg_last_audio[NUM_CH];
static volatile bool     dbg_is_streaming[NUM_CH];
static volatile uint32_t dbg_ring_fill[NUM_CH];
static volatile int32_t  dbg_last_mix;
static volatile uint32_t dbg_udp_packets[NUM_CH];
static volatile uint32_t dbg_udp_bytes[NUM_CH];

// ---------------------------------------------------------------------
// GPIO-Routing: D0..D7 -> I2S0O_DATA_OUT8..15, PCLK -> I2S0O_WS_OUT
// (siehe ESP32Siggen.c: per Logic-Analyzer verifizierte Zuordnung)
// ---------------------------------------------------------------------
static void route_parallel_gpios(void)
{
    static const int data_out_sig[8] = {
        I2S0O_DATA_OUT8_IDX,  I2S0O_DATA_OUT9_IDX,  I2S0O_DATA_OUT10_IDX, I2S0O_DATA_OUT11_IDX,
        I2S0O_DATA_OUT12_IDX, I2S0O_DATA_OUT13_IDX, I2S0O_DATA_OUT14_IDX, I2S0O_DATA_OUT15_IDX,
    };
    for (int i = 0; i < 8; i++) {
        gpio_reset_pin(data_pins[i]);
        gpio_set_direction(data_pins[i], GPIO_MODE_OUTPUT);
        esp_rom_gpio_connect_out_signal(data_pins[i], data_out_sig[i], false, false);
    }
    gpio_reset_pin(PCLK_PIN);
    gpio_set_direction(PCLK_PIN, GPIO_MODE_OUTPUT);
    esp_rom_gpio_connect_out_signal(PCLK_PIN, I2S0O_WS_OUT_IDX, false, false);
}

static void dma_reset(void)
{
    I2S0.lc_conf.in_rst = 1; I2S0.lc_conf.in_rst = 0;
    I2S0.lc_conf.out_rst = 1; I2S0.lc_conf.out_rst = 0;
}
static void fifo_reset(void)
{
    I2S0.conf.rx_fifo_reset = 1; I2S0.conf.rx_fifo_reset = 0;
    I2S0.conf.tx_fifo_reset = 1; I2S0.conf.tx_fifo_reset = 0;
}
static void dev_reset(void)
{
    fifo_reset();
    dma_reset();
    I2S0.conf.rx_reset = 1; I2S0.conf.tx_reset = 1;
    I2S0.conf.rx_reset = 0; I2S0.conf.tx_reset = 0;
}

// ---------------------------------------------------------------------
// I2S0-EOF-Interrupt: wird bei jedem abgeschlossenen Segment ausgeloest
// (Segment-eof=1 bei ALLEN Deskriptoren gesetzt, siehe init unten).
// Ermittelt den Index des soeben fertiggestellten Segments und
// benachrichtigt den Fuell-Task, damit er es sofort nachfuellen kann.
// ---------------------------------------------------------------------
static void IRAM_ATTR i2s_isr(void *arg)
{
    uint32_t status = I2S0.int_st.val;
    if (status & I2S_OUT_EOF_INT_ST) {
        lldesc_t *finished = (lldesc_t *)I2S0.out_eof_des_addr;
        int idx = (int)(finished - dma_desc);
        if (idx >= 0 && idx < NUM_DESC && fill_task_handle) {
            BaseType_t hpw = pdFALSE;
            xTaskNotifyFromISR(fill_task_handle, (1u << idx), eSetBits, &hpw);
            if (hpw) portYIELD_FROM_ISR();
        }
    }
    I2S0.int_clr.val = status; // alle anstehenden Interruptflags loeschen
}

static void init_i2s_parallel(void)
{
    periph_module_reset(PERIPH_I2S0_MODULE);
    periph_module_enable(PERIPH_I2S0_MODULE);

    route_parallel_gpios();

    // Zirkulaeren Deskriptorring aufbauen. Jedes Segment bekommt eof=1,
    // damit wir bei JEDEM Segmentende einen Interrupt zur Nachbefuellung
    // bekommen (anders als ESP32Siggen.c, wo eof durchgehend 0 war, weil
    // dort der Inhalt sich nie aenderte).
    for (int i = 0; i < NUM_DESC; i++) {
        dma_desc[i].size   = SAMPLES_PER_DESC * sizeof(uint16_t);
        dma_desc[i].length = SAMPLES_PER_DESC * sizeof(uint16_t);
        dma_desc[i].offset = 0;
        dma_desc[i].sosf   = (i == 0) ? 1 : 0;
        dma_desc[i].eof    = 1;
        dma_desc[i].owner  = 1;
        dma_desc[i].buf    = (const uint8_t *)dma_buf[i];
        dma_desc[i].empty  = &dma_desc[(i + 1) % NUM_DESC];
    }
    ESP_LOGI(TAG, "DMA-Ring: %d Segmente a %d Samples (%.1f us/Segment)",
             NUM_DESC, SAMPLES_PER_DESC, 1e6 * SAMPLES_PER_DESC / (double)FS_HZ);

    dev_reset();

    I2S0.conf2.val = 0;
    I2S0.conf2.lcd_en = 1;

    I2S0.sample_rate_conf.val = 0;
    I2S0.sample_rate_conf.rx_bits_mod = 8;
    I2S0.sample_rate_conf.tx_bits_mod = 8;
    I2S0.sample_rate_conf.rx_bck_div_num = 1;
    I2S0.sample_rate_conf.tx_bck_div_num = 1;

    I2S0.clkm_conf.val = 0;
    I2S0.clkm_conf.clka_en = 0;
    I2S0.clkm_conf.clkm_div_a = 0;
    I2S0.clkm_conf.clkm_div_b = 0;
    uint32_t clk_div_main = APB_CLK_FREQ / FS_HZ;
    if (clk_div_main < 2) clk_div_main = 2;
    if (clk_div_main > 0xFF) clk_div_main = 0xFF;
    I2S0.clkm_conf.clkm_div_num = clk_div_main;

    I2S0.fifo_conf.val = 0;
    I2S0.fifo_conf.rx_fifo_mod_force_en = 1;
    I2S0.fifo_conf.tx_fifo_mod_force_en = 1;
    I2S0.fifo_conf.tx_fifo_mod = 1;      // 16-Bit-Kanal, Sample + Zero-Padding
    I2S0.fifo_conf.rx_data_num = 32;
    I2S0.fifo_conf.tx_data_num = 32;
    I2S0.fifo_conf.dscr_en = 1;

    I2S0.conf1.val = 0;
    I2S0.conf1.tx_stop_en = 0;
    I2S0.conf1.tx_pcm_bypass = 1;

    I2S0.conf_chan.val = 0;
    I2S0.conf_chan.tx_chan_mod = 1;
    I2S0.conf_chan.rx_chan_mod = 1;

    I2S0.conf.tx_right_first = 0;
    I2S0.conf.rx_right_first = 0;
    I2S0.timing.val = 0;

    // EOF-Interrupt aktivieren, damit die kontinuierliche Nachbefuellung
    // funktioniert
    I2S0.int_ena.val = 0;
    I2S0.int_ena.out_eof = 1;
    I2S0.int_clr.val = 0xFFFFFFFF;

    esp_err_t err = esp_intr_alloc(ETS_I2S0_INTR_SOURCE, ESP_INTR_FLAG_IRAM,
                                    i2s_isr, NULL, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_intr_alloc(I2S0) fehlgeschlagen: %d", err);
        abort();
    }

    I2S0.out_link.stop = 1;
    I2S0.out_link.start = 0;
    I2S0.conf.tx_start = 0;
    dev_reset();

    I2S0.lc_conf.val = 0;
    I2S0.lc_conf.out_data_burst_en = 1;
    I2S0.lc_conf.outdscr_burst_en = 1;

    I2S0.out_link.addr = (uint32_t)&dma_desc[0];
    I2S0.out_link.start = 1;
    I2S0.conf.tx_start = 1;

    ESP_LOGI(TAG, "I2S0 Parallelausgang gestartet: Ziel %lu Hz (Teiler=%lu)",
             (unsigned long)FS_HZ, (unsigned long)clk_div_main);
}

// ---------------------------------------------------------------------
// AM-Mischung: 2x INT32-LUT-NCO, integer Q15-Mathematik
// (analog zur schnellen Schleife in am_modulator_5MSPS_integer.c, hier
// aber ohne Upsampling-Faktor, da NCO direkt mit FS_HZ getaktet wird).
// ---------------------------------------------------------------------
// Q15-Traegerbasis (1.0) und Modulationsverstaerkung pro Kanal.
// FAKTOR analog zum PC-Code: jeder Kanal bekommt einen Anteil vom
// DAC-Wertebereich, damit die Summe beider Traeger nicht uebersteuert.
#define CARRIER_BASE_Q15   16384       // Q15, entspricht "1.0" mit Headroom
#define MOD_GAIN_Q15       64          // Modulationsindex-Skalierung (kalibrieren!)
#define DAC_DIVISOR        (230 * NUM_CH)  // Skalierung auf 8 Bit (kalibrieren!)

// PERFORMANCE: Bei FS_HZ=4 MHz und 240 MHz CPU-Takt bleiben nur ~60 Zyklen
// Budget pro Ausgabesample. Eine 32-Bit-Integer-Division (mix/DAC_DIVISOR)
// kostet auf der Xtensa-LX6-CPU allein schon 20-40 Zyklen und hat den
// Fill-Task real hinter die 4-MHz-Echtzeitanforderung zuruckfallen lassen
// (zu wenige pcm_pull()-Aufrufe/s -> Ring lief voll -> Audio zu langsam).
// Fix: Division durch Festkomma-Reziprok-Multiplikation ersetzen.
#define DAC_DIV_SHIFT      24
#define DAC_DIV_RECIP      ((int32_t)(((int64_t)1 << DAC_DIV_SHIFT) / DAC_DIVISOR))

static inline uint8_t pcm_pull(pcm_ring_t *r)
{
    // RATENWANDLUNG (der entscheidende Fix): pcm_pull() wird mit FS_HZ
    // (4 MHz) aufgerufen, PCM kommt aber nur mit AUDIO_SAMPLE_RATE (25 kHz)
    // an. Ohne Akkumulator wuerde ein komplettes Netzwerkpaket in wenigen
    // Mikrosekunden "leergesaugt" statt ueber die korrekten ~26 ms verteilt
    // gehalten zu werden - der Ring waere danach bis zum naechsten Paket
    // faelschlich lange "leer" und die Wiedergabe faellt in Stille zurueck.
    // Bresenham-Akkumulator: erst wenn genug "virtuelle Zeit" vergangen ist,
    // wird das naechste PCM-Byte gezogen; sonst wird last_sample gehalten.
    r->rate_acc += AUDIO_SAMPLE_RATE;
    if (r->rate_acc < FS_HZ) {
        return r->last_sample;   // aktuelles PCM-Sample weiter halten (ZOH)
    }
    r->rate_acc -= FS_HZ;

    uint32_t fill = (r->head >= r->tail) ? (r->head - r->tail)
                                          : (AUDIO_RING_SIZE - (r->tail - r->head));
    if (!r->is_streaming) {
        if (fill >= PREBUFFER_SAMPLES) {
            r->is_streaming = true;
            r->underrun_counter = 0;
        } else {
            return 128; // Stille bis Vorspannen abgeschlossen
        }
    }
    if (r->tail != r->head) {
        r->last_sample = r->storage[r->tail];
        r->tail = (r->tail + 1) & (AUDIO_RING_SIZE - 1);
        r->underrun_counter = 0;
    } else {
        r->underrun_counter++;
        if (r->underrun_counter > UNDERRUN_LIMIT) {
            r->is_streaming = false;
            r->last_sample = 128;
        }
        // sonst: Zero-Order-Hold, last_sample bleibt stehen (Micro-Jitter)
    }
    return r->last_sample;
}

// Fuellt genau EIN Segment (SAMPLES_PER_DESC Samples) mit frisch berechneten
// AM-Summensignal-Werten. Laeuft im Fuell-Task auf Core 1.
static void fill_segment(int idx)
{
    uint16_t *out = dma_buf[idx];

    // Phase-Increments einmal pro Segment aus dem volatile-Feld lesen
    // (Frequenzupdates via Port 5000 wirken so spaetestens am naechsten
    // Segmentwechsel, ohne dass wir sie mitten im Segment aendern muessen).
    uint32_t inc0 = nco[0].phase_inc;
    uint32_t inc1 = nco[1].phase_inc;
    uint32_t ph0  = nco[0].phase;
    uint32_t ph1  = nco[1].phase;

    for (int n = 0; n < SAMPLES_PER_DESC; n++) {
        // PCM je Sample ziehen (25 kHz Audiorate << 4 MHz Traegerrate;
        // das Zero-Order-Hold zwischen zwei PCM-Samples ist hier implizit,
        // da pcm_pull() erst nach Verbrauch des Rings weiterzaehlt - fuer
        // eine "weichere" Interpolation koennte man hier zusaetzlich
        // ueber FS_HZ/AUDIO_SAMPLE_RATE mitteln; fuers Erste reicht ZOH).
        int32_t audio0 = (int32_t)pcm_pull(&pcm_ring[0]) - 128; // -128..127
        int32_t audio1 = (int32_t)pcm_pull(&pcm_ring[1]) - 128;

        int32_t carrier0 = sine_lut[ph0 >> (32 - LUT_BITS)];
        int32_t carrier1 = sine_lut[ph1 >> (32 - LUT_BITS)];
        ph0 += inc0;
        ph1 += inc1;

        int32_t mod0 = CARRIER_BASE_Q15 + audio0 * MOD_GAIN_Q15;
        int32_t mod1 = CARRIER_BASE_Q15 + audio1 * MOD_GAIN_Q15;

        // PERFORMANCE: mod0/mod1 (max ~24512) * carrier (max 32767) passt
        // sicher in int32 (Produkt max. ~803 Mio., int32 reicht bis ~2,1 Mrd.).
        // int64_t hier zu verwenden zwingt den Compiler auf der Xtensa-LX6-
        // CPU (kein nativer 64x64-Bit-Multiplizierer!) zu einer teuren
        // Software-Multiplikationsroutine - mit int32_t nutzt er stattdessen
        // die schnelle native 32x32->32-Bit-MUL-Instruktion.
        int32_t modulated0 = (mod0 * carrier0) >> 15;
        int32_t modulated1 = (mod1 * carrier1) >> 15;

        int32_t mix = modulated0 + modulated1;

        // Ebenfalls int32 statt int64: |mix| <= NUM_CH * ~24512, RECIP ~36471
        // -> Produkt bei NUM_CH=2 max. ~1,79 Mrd. (int32-Grenze ~2,15 Mrd.).
        // ACHTUNG: Bei mehr als 2 Kanälen (NUM_CH erhoehen) diese Rechnung
        // neu pruefen, sonst Overflow! Im Zweifel zurueck auf int64_t.
        int32_t dac_val = (mix * DAC_DIV_RECIP) >> DAC_DIV_SHIFT;
        if (dac_val > 127)  dac_val = 127;
        if (dac_val < -128) dac_val = -128;

        // Ausgabe als 8-Bit unsigned, Mitte=128 (wie ESP32Siggen.c),
        // im unteren Byte des 16-Bit-Samples (oberes Byte = Padding = 0).
        out[n] = (uint16_t)(uint8_t)(dac_val + 128);

        if (n == SAMPLES_PER_DESC - 1) {
            dbg_last_audio[0] = audio0;
            dbg_last_audio[1] = audio1;
            dbg_last_mix = mix;
        }
    }

    dbg_is_streaming[0] = pcm_ring[0].is_streaming;
    dbg_is_streaming[1] = pcm_ring[1].is_streaming;
    dbg_ring_fill[0] = (pcm_ring[0].head >= pcm_ring[0].tail) ? (pcm_ring[0].head - pcm_ring[0].tail)
                        : (AUDIO_RING_SIZE - (pcm_ring[0].tail - pcm_ring[0].head));
    dbg_ring_fill[1] = (pcm_ring[1].head >= pcm_ring[1].tail) ? (pcm_ring[1].head - pcm_ring[1].tail)
                        : (AUDIO_RING_SIZE - (pcm_ring[1].tail - pcm_ring[1].head));

    // Phasen fuer's naechste Segment sichern (Phasenkontinuitaet ueber
    // Segmentgrenzen hinweg - kein Neustart bei 0, sonst Phasensprung).
    nco[0].phase = ph0;
    nco[1].phase = ph1;
}

// Fuell-Task: wartet auf Notify-Bits aus der I2S-ISR (welche Segmente
// gerade fertig abgespielt wurden) und rechnet sie sofort neu.
static void fill_task(void *arg)
{
    // Alle Segmente einmal initial fuellen, bevor der DMA-Ring startet.
    for (int i = 0; i < NUM_DESC; i++) fill_segment(i);

    for (;;) {
        uint32_t notified_mask = 0;
        xTaskNotifyWait(0, 0xFFFFFFFF, &notified_mask, portMAX_DELAY);
        for (int i = 0; i < NUM_DESC; i++) {
            if (notified_mask & (1u << i)) {
                fill_segment(i);
            }
        }
    }
}

// ---------------------------------------------------------------------
// RAW-lwIP-UDP-Callbacks (Architektur 1:1 aus dem raw-UDP-Referenzcode
// uebernommen: pbuf-Kette iterieren, in Ringpuffer schreiben, kein malloc
// im Hotpath, pbuf_free am Ende).
// ---------------------------------------------------------------------
static void audio_udp_recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                               const ip_addr_t *addr, u16_t port)
{
    if (p == NULL) return;
    int ch = (int)(intptr_t)arg;   // 0 oder 1, beim udp_recv()-Aufruf gesetzt
    pcm_ring_t *r = &pcm_ring[ch];

    dbg_udp_packets[ch]++;
    dbg_udp_bytes[ch] += p->tot_len;

    for (struct pbuf *q = p; q != NULL; q = q->next) {
        uint8_t *payload = (uint8_t *)q->payload;
        for (int i = 0; i < q->len; i++) {
            uint32_t next_head = (r->head + 1) & (AUDIO_RING_SIZE - 1);
            if (next_head != r->tail) {
                r->storage[r->head] = payload[i];
                r->head = next_head;
            } else {
                break; // Ring voll - Rest verwerfen
            }
        }
    }
    pbuf_free(p);
}

// Port 5000: Frequenz-Steuerung, Format "freq0:freq1", z.B. "603000:828000"
static void freq_ctrl_udp_recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                                   const ip_addr_t *addr, u16_t port)
{
    if (p == NULL) return;

    char buf[64];
    int len = (p->tot_len < sizeof(buf) - 1) ? p->tot_len : (sizeof(buf) - 1);
    pbuf_copy_partial(p, buf, len, 0);
    buf[len] = '\0';

    uint32_t f0, f1;
    if (sscanf(buf, "%lu:%lu", &f0, &f1) == 2) {
        nco[0].phase_inc = freq_to_phase_inc(f0);
        nco[1].phase_inc = freq_to_phase_inc(f1);
        ESP_LOGI(TAG, "Frequenzupdate: NCO0=%lu Hz, NCO1=%lu Hz",
                 (unsigned long)f0, (unsigned long)f1);
    } else {
        ESP_LOGW(TAG, "Ungueltiges Frequenzpaket: '%s' (erwarte 'f0:f1')", buf);
    }
    pbuf_free(p);
}

static void init_raw_udp_listeners(void)
{
    struct udp_pcb *pcb_audio0 = udp_new();
    if (pcb_audio0 && udp_bind(pcb_audio0, IP4_ADDR_ANY, AUDIO_PORT_0) == ERR_OK) {
        udp_recv(pcb_audio0, audio_udp_recv_cb, (void *)(intptr_t)0);
        ESP_LOGI(TAG, "Audio-Listener aktiv: NCO0 (Port %d)", AUDIO_PORT_0);
    } else {
        ESP_LOGE(TAG, "Bind fehlgeschlagen: Audio-Port %d", AUDIO_PORT_0);
    }

    struct udp_pcb *pcb_audio1 = udp_new();
    if (pcb_audio1 && udp_bind(pcb_audio1, IP4_ADDR_ANY, AUDIO_PORT_1) == ERR_OK) {
        udp_recv(pcb_audio1, audio_udp_recv_cb, (void *)(intptr_t)1);
        ESP_LOGI(TAG, "Audio-Listener aktiv: NCO1 (Port %d)", AUDIO_PORT_1);
    } else {
        ESP_LOGE(TAG, "Bind fehlgeschlagen: Audio-Port %d", AUDIO_PORT_1);
    }

    struct udp_pcb *pcb_freq = udp_new();
    if (pcb_freq && udp_bind(pcb_freq, IP4_ADDR_ANY, FREQ_CTRL_PORT) == ERR_OK) {
        udp_recv(pcb_freq, freq_ctrl_udp_recv_cb, NULL);
        ESP_LOGI(TAG, "Control-Listener aktiv: Frequenzen (Port %d)", FREQ_CTRL_PORT);
    } else {
        ESP_LOGE(TAG, "Bind fehlgeschlagen: Control-Port %d", FREQ_CTRL_PORT);
    }
}

// ---------------------------------------------------------------------
// WLAN (STA, Powersave aus, HT40 - identisch zur Referenz fuer minimale
// Latenz/Jitter im UDP-Empfang)
// ---------------------------------------------------------------------
static void wifi_event_handler(void* arg, esp_event_base_t base, int32_t id, void* data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* ev = (ip_event_got_ip_t*) data;
        ESP_LOGI(TAG, "Verbunden! IP: " IPSTR, IP2STR(&ev->ip_info.ip));
    }
}

static void wifi_init_sta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = { .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS } };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW40));
    ESP_LOGI(TAG, "Wi-Fi Performance-Modus aktiv: Powersave aus, HT40.");
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    init_sine_lut();

    memset(pcm_ring, 0, sizeof(pcm_ring));
    pcm_ring[0].last_sample = 128;
    pcm_ring[1].last_sample = 128;

    // Startfrequenzen (Beispiel: 603 kHz / 828 kHz), per Port 5000 aenderbar.
    nco[0].phase_inc = freq_to_phase_inc(603000);
    nco[1].phase_inc = freq_to_phase_inc(828000);
    nco[0].phase = 0;
    nco[1].phase = 0;

    for (int i = 0; i < NUM_DESC; i++) {
        dma_buf[i] = heap_caps_malloc(SAMPLES_PER_DESC * sizeof(uint16_t),
                                       MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        if (!dma_buf[i]) {
            ESP_LOGE(TAG, "DMA-Puffer-Allokation fuer Segment %d fehlgeschlagen", i);
            abort();
        }
    }

    // Fuell-Task auf Core 1, hohe Prioritaet (haert-Realtime-nah, muss
    // jedes Segment (250us) rechtzeitig nachfuellen koennen).
    xTaskCreatePinnedToCore(fill_task, "nco_fill_task", 4096, NULL,
                             configMAX_PRIORITIES - 2, &fill_task_handle, 1);

    // Core 1 ist bewusst voll durch die Echtzeit-DSP-Schleife (fill_task)
    // ausgelastet (4 Mio. Samples/s, kein Slack). Der IDLE1-Task kommt
    // dadurch nicht mehr rechtzeitig zum Zug, um den Task-Watchdog zu
    // fuettern -> IDLE1 explizit aus der WDT-Ueberwachung herausnehmen.
    // (Bevorzugt stattdessen per sdkconfig: CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n)
    TaskHandle_t idle1 = xTaskGetIdleTaskHandleForCore(1);
    if (idle1) {
        esp_err_t wdt_err = esp_task_wdt_delete(idle1);
        if (wdt_err != ESP_OK && wdt_err != ESP_ERR_NOT_FOUND) {
            ESP_LOGW(TAG, "esp_task_wdt_delete(IDLE1) fehlgeschlagen: %d", wdt_err);
        }
    }

    init_i2s_parallel();   // startet den Hardware-DMA-Ring (nutzt fill_task_handle)

    wifi_init_sta();
    init_raw_udp_listeners();

    ESP_LOGI(TAG, "AM-Modulator laeuft: 2x INT32-LUT-NCO @ %lu Hz Ausgaberate.",
             (unsigned long)FS_HZ);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGI(TAG,
                 "DBG CH0: streaming=%d fill=%4lu audio=%4ld pkts=%lu bytes=%lu | CH1: streaming=%d fill=%4lu audio=%4ld pkts=%lu bytes=%lu | mix=%ld",
                 dbg_is_streaming[0], (unsigned long)dbg_ring_fill[0], (long)dbg_last_audio[0],
                 (unsigned long)dbg_udp_packets[0], (unsigned long)dbg_udp_bytes[0],
                 dbg_is_streaming[1], (unsigned long)dbg_ring_fill[1], (long)dbg_last_audio[1],
                 (unsigned long)dbg_udp_packets[1], (unsigned long)dbg_udp_bytes[1],
                 (long)dbg_last_mix);
    }
}
