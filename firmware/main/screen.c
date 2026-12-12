// Screen side of Ghost Wall, for the Waveshare ESP32-C6 1.47 inch board (ST7789, 172x320).
// A calm room is a still light gray card. Movement brings in static, crackling
// links between boards and a scrolling visualizer at the bottom.
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "ghost.h"

#define PIN_MOSI 6
#define PIN_SCLK 7
#define PIN_CS   14
#define PIN_DC   15
#define PIN_RST  21
#define PIN_BL   22
#define PIN_BOOT 9

#define W 172
#define H 320
#define X_GAP 34
#define BAND 40
#define NBANDS (H / BAND)

static uint16_t *fb;
static esp_lcd_panel_handle_t panel;
static SemaphoreHandle_t s_done;

// ---------- colour ----------
typedef struct { uint8_t r, g, b; } rgb_t;
static const rgb_t C_BG    = {0xDC, 0xDE, 0xE2};
static const rgb_t C_INK   = {0x3A, 0x3D, 0x45};
static const rgb_t C_FAINT = {0xC6, 0xC9, 0xCF};
static const rgb_t C_PURP  = {0x7A, 0x2F, 0xB5};
static const rgb_t C_HOT   = {0xE0, 0x2D, 0x8A};

static inline uint16_t c565(rgb_t c)
{
    uint16_t v = ((c.r & 0xF8) << 8) | ((c.g & 0xFC) << 3) | (c.b >> 3);
    return (v >> 8) | (v << 8);   // panel wants big endian
}
static rgb_t mix(rgb_t a, rgb_t b, float t)
{
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    rgb_t o = {(uint8_t)(a.r + (b.r - a.r) * t), (uint8_t)(a.g + (b.g - a.g) * t), (uint8_t)(a.b + (b.b - a.b) * t)};
    return o;
}
// calm gray, then purple, then hot pink at full ghost
static rgb_t heat(float s)
{
    if (s < 0.5f) return mix(C_FAINT, C_PURP, s * 2);
    return mix(C_PURP, C_HOT, (s - 0.5f) * 2);
}

static uint32_t rs = 0x9E3779B9u;
static inline uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
static inline float frnd(void) { return (rnd() & 0xFFFF) / 65535.0f; }

// ---------- drawing ----------
static inline void px(int x, int y, uint16_t c)
{
    if ((unsigned)x < W && (unsigned)y < H) fb[y * W + x] = c;
}
static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++) px(i, j, c);
}
static void dot(int cx, int cy, int r, uint16_t c)
{
    for (int y = -r; y <= r; y++)
        for (int x = -r; x <= r; x++)
            if (x * x + y * y <= r * r) px(cx + x, cy + y, c);
}
static void ring(int cx, int cy, int r, uint16_t c)
{
    for (int a = 0; a < 360; a += 2) {
        float t = a * 3.14159265f / 180.0f;
        px(cx + (int)lroundf(r * cosf(t)), cy + (int)lroundf(r * sinf(t)), c);
    }
}
static void line(int x0, int y0, int x1, int y1, int thick, uint16_t c)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int h = thick / 2;
    while (1) {
        if (thick <= 1) px(x0, y0, c);
        else fill_rect(x0 - h, y0 - h, thick, thick, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}
// a link that crackles: the more motion, the more it jumps around its true path
static void crackle(int x0, int y0, int x1, int y1, float s)
{
    if (s < 0.08f) { line(x0, y0, x1, y1, 1, c565(C_FAINT)); return; }
    uint16_t c = c565(heat(s));
    int segs = 10;
    float nx = -(float)(y1 - y0), ny = (float)(x1 - x0);
    float len = sqrtf(nx * nx + ny * ny) + 0.001f;
    nx /= len; ny /= len;
    int px0 = x0, py0 = y0;
    for (int k = 1; k <= segs; k++) {
        float t = (float)k / segs;
        float j = (k == segs) ? 0 : (frnd() - 0.5f) * 14.0f * s;
        int qx = (int)(x0 + (x1 - x0) * t + nx * j);
        int qy = (int)(y0 + (y1 - y0) * t + ny * j);
        line(px0, py0, qx, qy, 1 + (int)(s * 3), c);
        px0 = qx; py0 = qy;
    }
}

// 5x7 font, columns, bit 0 at top, ASCII 32..90
static const uint8_t FONT[][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x08,0x07,0x03,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x80,0x70,0x30,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x00,0x60,0x60,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x72,0x49,0x49,0x49,0x46},{0x21,0x41,0x49,0x4D,0x33},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x31},{0x41,0x21,0x11,0x09,0x07},
    {0x36,0x49,0x49,0x49,0x36},{0x46,0x49,0x49,0x29,0x1E},{0x00,0x00,0x14,0x00,0x00},{0x00,0x40,0x34,0x00,0x00},
    {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x59,0x09,0x06},
    {0x3E,0x41,0x5D,0x59,0x4E},{0x7C,0x12,0x11,0x12,0x7C},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x41,0x3E},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x41,0x51,0x73},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x1C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x26,0x49,0x49,0x49,0x32},
    {0x03,0x01,0x7F,0x01,0x03},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x59,0x49,0x4D,0x43},
};
static int text(int x, int y, const char *s, int sc, uint16_t c)
{
    for (; *s; s++) {
        int ch = *s;
        if (ch >= 'a' && ch <= 'z') ch -= 32;
        if (ch < 32 || ch > 90) ch = '?';
        const uint8_t *g = FONT[ch - 32];
        for (int cx = 0; cx < 5; cx++)
            for (int cy = 0; cy < 7; cy++)
                if (g[cx] & (1 << cy)) fill_rect(x + cx * sc, y + cy * sc, sc, sc, c);
        x += 6 * sc;
    }
    return x;
}
static void text_center(int y, const char *s, int sc, uint16_t c)
{
    int w = (int)strlen(s) * 6 * sc - sc;
    if (w > W - 8 && sc > 1) { sc = 1; y += 4; w = (int)strlen(s) * 6 - 1; }
    text((W - w) / 2, y, s, sc, c);
}

// ---------- panel ----------
static bool on_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *e, void *ctx)
{
    BaseType_t woke = pdFALSE;
    xSemaphoreGiveFromISR(s_done, &woke);
    return woke == pdTRUE;
}

static void panel_init(void)
{
    gpio_config_t bl = {.pin_bit_mask = 1ULL << PIN_BL, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&bl);
    gpio_set_level(PIN_BL, 0);

    spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCLK, .mosi_io_num = PIN_MOSI, .miso_io_num = -1,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = W * BAND * 2 + 16,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));

    s_done = xSemaphoreCreateCounting(NBANDS, 0);
    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_io_spi_config_t ioc = {
        .dc_gpio_num = PIN_DC, .cs_gpio_num = PIN_CS,
        .pclk_hz = 40 * 1000 * 1000,
        .lcd_cmd_bits = 8, .lcd_param_bits = 8,
        .spi_mode = 0, .trans_queue_depth = NBANDS + 2,
        .on_color_trans_done = on_done,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &ioc, &io));

    esp_lcd_panel_dev_config_t pc = {
        .reset_gpio_num = PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &pc, &panel));
    esp_lcd_panel_reset(panel);
    esp_lcd_panel_init(panel);
    esp_lcd_panel_invert_color(panel, true);
    esp_lcd_panel_set_gap(panel, X_GAP, 0);
    esp_lcd_panel_disp_on_off(panel, true);

    fb = heap_caps_malloc(W * H * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    assert(fb);
}

static void push(void)
{
    for (int b = 0; b < NBANDS; b++)
        esp_lcd_panel_draw_bitmap(panel, 0, b * BAND, W, (b + 1) * BAND, fb + b * BAND * W);
    for (int b = 0; b < NBANDS; b++) xSemaphoreTake(s_done, pdMS_TO_TICKS(200));
}

// ---------- the scene ----------
#define HIST 86
static float hist[HIST];
static int   hist_pos;

static void draw_frame(int64_t now)
{
    int order[GW_MAX_NODES], selfp = 0;
    int n = sense_sorted(order, &selfp);
    float local = sense_local_score();
    float wall = sense_wall_score();
    bool cal;
    float pps_sum = 0;
    float pair[GW_MAX_NODES][GW_MAX_NODES];
    bool stale[GW_MAX_NODES];
    bool iscam[GW_MAX_NODES];
    bool camlive = sense_cam_live();
    float cam = 0;

    sense_lock();
    cal = g_gw.calibrating;
    cam = g_gw.cam_motion;
    for (int a = 0; a < n; a++) {
        int i = order[a];
        stale[a] = (i != 0) && (now - g_gw.nodes[i].last_seen_us > 5 * 1000000LL);
        iscam[a] = g_gw.nodes[i].is_cam;
        if (i != 0) pps_sum += g_gw.nodes[i].pps;
        for (int b = 0; b < n; b++) {
            int j = order[b];
            float x = g_gw.link[i][j], y = g_gw.link[j][i];
            pair[a][b] = x > y ? x : y;
        }
    }
    sense_unlock();

    uint16_t bg = c565(C_BG), ink = c565(C_INK);
    for (int k = 0; k < W * H; k++) fb[k] = bg;

    // header: who am I
    char me[2] = {(char)('A' + selfp), 0};
    text(8, 8, "GHOST WALL", 1, ink);
    char buf[24];
    snprintf(buf, sizeof(buf), "%d NODES", n);
    text(8, 20, buf, 1, c565(mix(C_INK, C_BG, 0.4f)));
    text(W - 8 - 17, 6, me, 3, c565(C_PURP));
    fill_rect(8, 34, W - 16, 1, c565(C_FAINT));

    // the ring of boards and every path between them
    int cx = W / 2, cy = 126, R = 62;
    int nx[GW_MAX_NODES], ny[GW_MAX_NODES];
    for (int a = 0; a < n; a++) {
        float t = -1.5707963f + a * 6.2831853f / (n > 0 ? n : 1);
        nx[a] = cx + (int)(R * cosf(t));
        ny[a] = cy + (int)(R * sinf(t));
    }
    if (n < 2) ring(cx, cy, R, c565(C_FAINT));
    for (int a = 0; a < n; a++)
        for (int b = a + 1; b < n; b++)
            crackle(nx[a], ny[a], nx[b], ny[b], pair[a][b]);
    for (int a = 0; a < n; a++) {
        rgb_t col = (a == selfp) ? C_PURP : (stale[a] ? C_FAINT : C_INK);
        int r = n <= 8 ? 8 : n <= 14 ? 6 : 4;   // smaller dots on big walls
        if (iscam[a]) ring(nx[a], ny[a], r + 5, c565(heat(camlive ? 0.3f + cam : 0)));
        dot(nx[a], ny[a], r + 1, bg);
        dot(nx[a], ny[a], r, c565(col));
        if (r >= 6) {
            char l[2] = {(char)('A' + a), 0};
            text(nx[a] - 2, ny[a] - 3, l, 1, bg);
        }
    }

    // static: speckle that thickens with movement near this board
    int specks = (int)(local * 2600) + (int)(wall * 400);
    for (int k = 0; k < specks; k++) {
        int x = rnd() % W, y = 36 + rnd() % (H - 36 - 22);
        fb[y * W + x] = (rnd() & 1) ? ink : c565(heat(0.5f + frnd() * 0.5f));
    }
    // glitch bands when something big moves
    if (wall > 0.55f) {
        int bands = 1 + (int)(wall * 4);
        for (int k = 0; k < bands; k++) {
            int y = 36 + rnd() % (H - 80), hgt = 1 + rnd() % 3, sh = (int)(rnd() % 9) - 4;
            for (int yy = y; yy < y + hgt && yy < H; yy++) {
                uint16_t row[W];
                memcpy(row, fb + yy * W, sizeof(row));
                for (int x = 0; x < W; x++) fb[yy * W + x] = row[(x + sh + W) % W];
            }
        }
    }

    // visualizer: the room's motion over the last few seconds
    hist[hist_pos] = wall;
    hist_pos = (hist_pos + 1) % HIST;
    int mid = 258;
    fill_rect(0, mid, W, 1, c565(C_FAINT));
    for (int k = 0; k < HIST; k++) {
        float v = hist[(hist_pos + k) % HIST];
        int h = (int)(v * 34);
        if (h < 1) continue;
        uint16_t c = c565(heat(v));
        fill_rect(k * 2, mid - h, 1, h, c);
        fill_rect(k * 2, mid + 1, 1, h, c);
    }

    // status line
    const char *st;
    if (cal) st = "CALIBRATING";
    else if (n < 2) st = "LOOKING FOR NODES";
    else if (wall < 0.12f) st = "QUIET";
    else if (wall < 0.5f) st = "MOTION";
    else if (camlive && cam < 0.03f) st = "NOT A PERSON";
    else st = "GHOST!";
    fill_rect(0, H - 22, W, 22, c565(cal ? C_FAINT : (wall >= 0.5f ? C_HOT : C_BG)));
    text_center(H - 18, st, 2, (wall >= 0.5f && !cal) ? bg : ink);
    if (camlive) {
        // the camera teacher's own opinion, as a small bar on the right
        text(W - 8 - 23, 300 - 16, "CAM", 1, c565(mix(C_INK, C_BG, 0.5f)));
        fill_rect(W - 8 - 23, 300 - 6, 23, 3, c565(C_FAINT));
        fill_rect(W - 8 - 23, 300 - 6, (int)(23 * cam), 3, c565(heat(0.3f + cam)));
    }
    snprintf(buf, sizeof(buf), "%d PKT/S", (int)pps_sum);
    text(8, 300 - 16, buf, 1, c565(mix(C_INK, C_BG, 0.5f)));
}

static void screen_task(void *arg)
{
    panel_init();
    gpio_config_t btn = {.pin_bit_mask = 1ULL << PIN_BOOT, .mode = GPIO_MODE_INPUT, .pull_up_en = 1};
    gpio_config(&btn);
    bool lit = false;
    while (1) {
        int64_t now = esp_timer_get_time();
        if (gpio_get_level(PIN_BOOT) == 0) sense_recalibrate();
        draw_frame(now);
        push();
        if (!lit) { gpio_set_level(PIN_BL, 1); lit = true; }
        // calm rooms redraw slowly to save power, busy rooms go smooth
        float w = sense_wall_score();
        vTaskDelay(pdMS_TO_TICKS(w > 0.1f ? 50 : 200));
    }
}

void screen_start(void)
{
    xTaskCreate(screen_task, "gw_screen", 6144, NULL, 4, NULL);
}
