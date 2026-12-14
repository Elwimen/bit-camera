// ESP32-CAM (AI-Thinker) -> CircuitMess Bit: JPEG video over raw 802.11 frames.
//
// No access point, no association: each JPEG frame is split into chunks and
// broadcast as 802.11 data frames (esp_wifi_80211_tx) at a fixed PHY rate.
// The Bit listens in promiscuous mode and reassembles complete frames.
//
// Frame on air:  802.11 data header (24 B, addr3 = BIT_CAM_BSSID)
//                | "BCAM" | u16 frame | u8 chunk | u8 chunks | u32 total | u16 chunk_size | data
//                (flags bit0 = flash LED on)
// Commands from the Bit: data frame, addr3 = BIT_CMD_BSSID, "BCMD" | u16 seq | u8 cmd | u8 value
//                (cmd 1 = flash LED, value 0 off / 1 on). Sent several times; state, not toggle.
// Serial (115200): c<1-13>\n channel, q<5-63>\n JPEG quality, r<0|1|2>\n size QQVGA/HQVGA/QVGA

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_wifi.h"

// AI-Thinker ESP32-CAM pin map
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM    5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22
#define LED_RED        33  // active low
#define LED_FLASH      4   // white flash LED, active high

static const uint8_t BIT_CAM_BSSID[6] = {0xB1, 0x7C, 0xA3, 0x00, 0x00, 0x01};
static const uint8_t BIT_CMD_BSSID[6] = {0xB1, 0x7C, 0xA3, 0x00, 0x00, 0x02};
static volatile bool flash_on;
static const uint16_t CHUNK = 1400;

struct __attribute__((packed)) ChunkHdr {
    char magic[4];
    uint16_t frame;
    uint8_t chunk;
    uint8_t chunks;
    uint32_t total;
    uint16_t chunk_size;
    uint8_t flags;
};

struct __attribute__((packed)) CmdHdr {
    char magic[4];
    uint16_t seq;
    uint8_t cmd;
    uint8_t value;
};

static void IRAM_ATTR cmd_rx(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_DATA) return;
    const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
    unsigned len = p->rx_ctrl.sig_len >= 4 ? p->rx_ctrl.sig_len - 4 : 0;
    const uint8_t *f = p->payload;
    if (len < 24 + sizeof(CmdHdr) || p->rx_ctrl.rx_state) return;
    if (memcmp(f + 16, BIT_CMD_BSSID, 6)) return;
    const CmdHdr *c = (const CmdHdr *)(f + 24);
    if (memcmp(c->magic, "BCMD", 4)) return;
    if (c->cmd == 1) {
        flash_on = c->value != 0;
        digitalWrite(LED_FLASH, flash_on ? HIGH : LOW);
    }
}

static uint8_t pkt[24 + sizeof(ChunkHdr) + CHUNK];
static int channel = 13;
static uint16_t frame_no;
static uint32_t sent_frames, sent_bytes, tx_retries;

static bool camera_init(framesize_t size, int quality) {
    camera_config_t c = {};
    c.ledc_channel = LEDC_CHANNEL_0;
    c.ledc_timer = LEDC_TIMER_0;
    c.pin_d0 = Y2_GPIO_NUM;
    c.pin_d1 = Y3_GPIO_NUM;
    c.pin_d2 = Y4_GPIO_NUM;
    c.pin_d3 = Y5_GPIO_NUM;
    c.pin_d4 = Y6_GPIO_NUM;
    c.pin_d5 = Y7_GPIO_NUM;
    c.pin_d6 = Y8_GPIO_NUM;
    c.pin_d7 = Y9_GPIO_NUM;
    c.pin_xclk = XCLK_GPIO_NUM;
    c.pin_pclk = PCLK_GPIO_NUM;
    c.pin_vsync = VSYNC_GPIO_NUM;
    c.pin_href = HREF_GPIO_NUM;
    c.pin_sccb_sda = SIOD_GPIO_NUM;
    c.pin_sccb_scl = SIOC_GPIO_NUM;
    c.pin_pwdn = PWDN_GPIO_NUM;
    c.pin_reset = RESET_GPIO_NUM;
    c.xclk_freq_hz = 20000000;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size = size;
    c.jpeg_quality = quality;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
    esp_err_t e = esp_camera_init(&c);
    if (e != ESP_OK) {
        Serial.printf("camera init failed: 0x%x\n", e);
        return false;
    }
    return true;
}

static void radio_init() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_ps(WIFI_PS_NONE);
    wifi_promiscuous_filter_t filt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA};
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(cmd_rx);  // commands from the Bit
    esp_wifi_set_promiscuous(true);  // also lets us pick the channel without associating
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    esp_wifi_config_80211_tx_rate(WIFI_IF_STA, WIFI_PHY_RATE_24M);

    // 802.11 data frame header: broadcast, from us, tagged BSSID
    memset(pkt, 0, 24);
    pkt[0] = 0x08;  // type data, subtype data
    pkt[1] = 0x00;  // no DS bits
    memset(pkt + 4, 0xff, 6);
    esp_wifi_get_mac(WIFI_IF_STA, pkt + 10);
    memcpy(pkt + 16, BIT_CAM_BSSID, 6);
}

static void send_frame(const uint8_t *data, size_t len) {
    uint8_t chunks = (uint8_t)((len + CHUNK - 1) / CHUNK);
    ChunkHdr h;
    memcpy(h.magic, "BCAM", 4);
    h.frame = frame_no++;
    h.chunks = chunks;
    h.total = len;
    h.chunk_size = CHUNK;
    h.flags = flash_on ? 1 : 0;
    for (uint8_t i = 0; i < chunks; i++) {
        size_t off = (size_t)i * CHUNK;
        size_t n = len - off < CHUNK ? len - off : CHUNK;
        h.chunk = i;
        memcpy(pkt + 24, &h, sizeof(h));
        memcpy(pkt + 24 + sizeof(h), data + off, n);
        int tries = 0;
        while (esp_wifi_80211_tx(WIFI_IF_STA, pkt, 24 + sizeof(h) + n, true) != ESP_OK && tries++ < 50) {
            tx_retries++;
            delayMicroseconds(300);  // TX queue full: wait for the radio
        }
    }
    sent_frames++;
    sent_bytes += len;
}

static void serial_poll() {
    static char line[16];
    static int n;
    while (Serial.available()) {
        char ch = Serial.read();
        if (ch != '\n' && ch != '\r') {
            if (n < (int)sizeof(line) - 1) line[n++] = ch;
            continue;
        }
        line[n] = 0;
        int v = atoi(line + 1);
        if (line[0] == 'c' && v >= 1 && v <= 13) {
            channel = v;
            esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
            Serial.printf("channel %d\n", channel);
        } else if (line[0] == 'q' && v >= 5 && v <= 63) {
            esp_camera_sensor_get()->set_quality(esp_camera_sensor_get(), v);
            Serial.printf("quality %d\n", v);
        } else if (line[0] == 'r' && v >= 0 && v <= 2) {
            static const framesize_t sizes[] = {FRAMESIZE_QQVGA, FRAMESIZE_HQVGA, FRAMESIZE_QVGA};
            esp_camera_sensor_get()->set_framesize(esp_camera_sensor_get(), sizes[v]);
            Serial.printf("framesize %d\n", v);
        }
        n = 0;
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(LED_RED, OUTPUT);
    pinMode(LED_FLASH, OUTPUT);
    digitalWrite(LED_FLASH, LOW);
    digitalWrite(LED_RED, HIGH);
    Serial.println("\nbit-cam: raw 802.11 JPEG transmitter");
    if (!camera_init(FRAMESIZE_QQVGA, 12)) {
        for (;;) {  // blink the red LED on camera failure
            digitalWrite(LED_RED, !digitalRead(LED_RED));
            delay(200);
        }
    }
    radio_init();
    Serial.printf("channel %d, 24 Mb/s, MAC %02x:%02x:%02x:%02x:%02x:%02x\n", channel, pkt[10], pkt[11], pkt[12],
                  pkt[13], pkt[14], pkt[15]);
}

void loop() {
    static uint32_t last = millis();
    serial_poll();
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return;
    digitalWrite(LED_RED, (frame_no & 8) ? LOW : HIGH);  // slow blink while streaming
    send_frame(fb->buf, fb->len);
    esp_camera_fb_return(fb);
    uint32_t now = millis();
    if (now - last >= 2000) {
        Serial.printf("%.1f fps, %lu B/frame avg, %lu tx retries, ch %d\n", sent_frames * 1000.0f / (now - last),
                      sent_frames ? sent_bytes / sent_frames : 0, tx_retries, channel);
        sent_frames = sent_bytes = tx_retries = 0;
        last = now;
    }
}
