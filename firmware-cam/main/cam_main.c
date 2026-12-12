// Ghost Wall camera teacher, for the GOOUUU ESP32-S3-CAM with an OV3660.
// It joins the wall as a normal radio node (same CSI and ESP-NOW code as the
// screens), and also watches the room with the camera. A tiny grayscale picture
// is compared against a slowly learned background. The board then tells the
// wall how much of the picture is moving, where across it, and whether the room
// has been empty long enough to vouch for it. The screens use that last part to
// learn what an empty room looks like over Wi-Fi, and to call out movement the
// camera cannot see as NOT A PERSON.
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_camera.h"
#include "esp_timer.h"
#include "ghost.h"

// GOOUUU ESP32-S3-CAM camera pins
#define CAM_PIN_PWDN  -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK  15
#define CAM_PIN_SIOD  4
#define CAM_PIN_SIOC  5
#define CAM_PIN_D7    16
#define CAM_PIN_D6    17
#define CAM_PIN_D5    18
#define CAM_PIN_D4    12
#define CAM_PIN_D3    10
#define CAM_PIN_D2    8
#define CAM_PIN_D1    9
#define CAM_PIN_D0    11
#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF  7
#define CAM_PIN_PCLK  13

#define FW 160   // QQVGA
#define FH 120
#define BS 8     // compare the picture in 8x8 blocks
#define BW (FW / BS)
#define BH (FH / BS)

static float bgm[BH][BW];     // learned background brightness per block
static bool  have_bg;

static bool cam_init(void)
{
    camera_config_t c = {
        .pin_pwdn = CAM_PIN_PWDN, .pin_reset = CAM_PIN_RESET, .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD, .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6, .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2, .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC, .pin_href = CAM_PIN_HREF, .pin_pclk = CAM_PIN_PCLK,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_GRAYSCALE,
        .frame_size = FRAMESIZE_QQVGA,
        .jpeg_quality = 12,
        .fb_count = 1,
        .fb_location = CAMERA_FB_IN_DRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };
    return esp_camera_init(&c) == ESP_OK;
}

static void watch_task(void *arg)
{
    bool ok = cam_init();
    if (!ok) printf("{\"camerr\":\"camera did not start, check the ribbon cable\"}\n");
    int64_t quiet_since = esp_timer_get_time();
    int64_t last_send = 0;
    float motion_s = 0, x_s = 0.5f;

    while (1) {
        if (!ok) { vTaskDelay(pdMS_TO_TICKS(2000)); ok = cam_init(); continue; }
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }

        float blk[BH][BW];
        float total = 0;
        for (int by = 0; by < BH; by++)
            for (int bx = 0; bx < BW; bx++) {
                uint32_t sum = 0;
                for (int y = 0; y < BS; y++) {
                    const uint8_t *row = fb->buf + (by * BS + y) * fb->width + bx * BS;
                    for (int x = 0; x < BS; x++) sum += row[x];
                }
                blk[by][bx] = sum / (float)(BS * BS);
                total += blk[by][bx];
            }
        esp_camera_fb_return(fb);

        // normalise for the auto exposure creeping up and down
        float mean = total / (BW * BH) + 1;
        int changed = 0;
        float cx = 0;
        for (int by = 0; by < BH; by++)
            for (int bx = 0; bx < BW; bx++) {
                float v = blk[by][bx] / mean;
                if (!have_bg) { bgm[by][bx] = v; continue; }
                float d = fabsf(v - bgm[by][bx]);
                bool moved = d > 0.12f;
                if (moved) { changed++; cx += bx; }
                // background follows slowly, and barely at all where something moves
                bgm[by][bx] += (moved ? 0.002f : 0.03f) * (v - bgm[by][bx]);
            }
        have_bg = true;

        float motion = changed / (float)(BW * BH) * 4.0f;   // a quarter of the frame is "full"
        if (motion > 1) motion = 1;
        motion_s += 0.4f * (motion - motion_s);
        if (changed) x_s += 0.4f * (cx / changed / (BW - 1) - x_s);

        int64_t now = esp_timer_get_time();
        if (motion_s > 0.03f) quiet_since = now;
        bool empty = now - quiet_since > 5 * 1000000LL;   // five still seconds vouch for an empty room

        if (now - last_send > 200000LL) {   // five reports a second
            last_send = now;
            sense_cam_send(motion_s, x_s, empty);
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

void app_main(void)
{
    sense_start();
    xTaskCreate(watch_task, "gw_cam", 8192, NULL, 4, NULL);
}
