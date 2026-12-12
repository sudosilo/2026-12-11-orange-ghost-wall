// Radio side of Ghost Wall.
// Every board broadcasts small ESP-NOW packets on one channel. Every other board
// records the Channel State Information (CSI) of those packets, which is how the
// signal bent and faded on its way across the room. A still room gives steady CSI.
// A body moving through a path makes it wobble. Each board scores the wobble per
// path, keeps a slowly drifting baseline (continuous calibration), and shares its
// scores inside its own broadcasts so every screen knows every path in the room.
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "nvs_flash.h"
#include "ghost.h"

gw_state_t g_gw;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
void sense_lock(void)   { taskENTER_CRITICAL(&s_mux); }
void sense_unlock(void) { taskEXIT_CRITICAL(&s_mux); }

static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

#define SC_MAX 64
typedef struct {
    bool     init;
    bool     base_init;
    float    mean[SC_MAX];
    float    var[SC_MAX];
    float    raw;       // wobble right now
    float    base;      // what "empty room" wobble looks like on this path
    float    score;     // 0 calm .. 1 something is moving
    uint32_t frames;
} csi_link_t;
static csi_link_t s_csi[GW_MAX_NODES];
static uint32_t   s_rx_count[GW_MAX_NODES];

typedef struct __attribute__((packed)) {
    uint8_t mac[6];
    uint8_t score;      // 0..255
} gw_entry_t;

typedef struct __attribute__((packed)) {
    uint32_t   magic;
    uint8_t    version;
    uint8_t    count;
    uint16_t   seq;
    gw_entry_t entry[GW_MAX_NODES - 1];
} gw_pkt_t;

// ---------- node table ----------

static int find_node_locked(const uint8_t *mac)
{
    for (int i = 0; i < GW_MAX_NODES; i++)
        if (g_gw.nodes[i].used && memcmp(g_gw.nodes[i].mac, mac, 6) == 0) return i;
    return -1;
}

static int add_node_locked(const uint8_t *mac)
{
    int i = find_node_locked(mac);
    if (i >= 0) return i;
    for (i = 1; i < GW_MAX_NODES; i++) {
        if (!g_gw.nodes[i].used) {
            memset(&g_gw.nodes[i], 0, sizeof(gw_node_t));
            g_gw.nodes[i].used = true;
            memcpy(g_gw.nodes[i].mac, mac, 6);
            for (int k = 0; k < GW_MAX_NODES; k++) {
                g_gw.link[i][k] = g_gw.link[k][i] = 0;
                g_gw.link_us[i][k] = g_gw.link_us[k][i] = 0;
            }
            memset(&s_csi[i], 0, sizeof(csi_link_t));
            s_rx_count[i] = 0;
            return i;
        }
    }
    return -1;
}

int sense_node_count(void)
{
    int n = 0;
    sense_lock();
    for (int i = 0; i < GW_MAX_NODES; i++) if (g_gw.nodes[i].used) n++;
    sense_unlock();
    return n;
}

int sense_sorted(int order[GW_MAX_NODES], int *self_pos)
{
    int n = 0;
    sense_lock();
    for (int i = 0; i < GW_MAX_NODES; i++) if (g_gw.nodes[i].used) order[n++] = i;
    for (int a = 1; a < n; a++) {
        int v = order[a], b = a - 1;
        while (b >= 0 && memcmp(g_gw.nodes[order[b]].mac, g_gw.nodes[v].mac, 6) > 0) {
            order[b + 1] = order[b];
            b--;
        }
        order[b + 1] = v;
    }
    sense_unlock();
    for (int a = 0; a < n; a++) if (order[a] == 0) *self_pos = a;
    return n;
}

static float pair_score(int i, int j)
{
    float a = g_gw.link[i][j], b = g_gw.link[j][i];
    return a > b ? a : b;
}

float sense_local_score(void)
{
    float m = 0;
    sense_lock();
    for (int j = 1; j < GW_MAX_NODES; j++)
        if (g_gw.nodes[j].used) { float s = pair_score(0, j); if (s > m) m = s; }
    sense_unlock();
    return m;
}

float sense_wall_score(void)
{
    float m = 0;
    sense_lock();
    for (int i = 0; i < GW_MAX_NODES; i++)
        for (int j = i + 1; j < GW_MAX_NODES; j++)
            if (g_gw.nodes[i].used && g_gw.nodes[j].used) {
                float s = pair_score(i, j);
                if (s > m) m = s;
            }
    sense_unlock();
    return m;
}

void sense_recalibrate(void)
{
    sense_lock();
    for (int i = 0; i < GW_MAX_NODES; i++) s_csi[i].base_init = false;
    g_gw.calibrating = true;
    g_gw.calib_until_us = esp_timer_get_time() + 8 * 1000000LL;
    sense_unlock();
}

// ---------- CSI: the part that feels the room ----------

static void csi_cb(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info->buf || info->len < 8) return;

    sense_lock();
    int idx = find_node_locked(info->mac);
    bool cal = g_gw.calibrating;
    // the camera teacher: when it vouches the room is empty, every path learns
    // that this exact wobble means "nobody here", fast
    bool taught_empty = g_gw.cam_empty && g_gw.cam_seen_us &&
                        esp_timer_get_time() - g_gw.cam_seen_us < 3 * 1000000LL;
    sense_unlock();
    if (idx <= 0) return;   // only listen to fellow Ghost Wall boards

    csi_link_t *L = &s_csi[idx];
    const int8_t *buf = info->buf;
    int len = info->len;
    int start = info->first_word_invalid ? 4 : 0;
    int nsc = (len - start) / 2;
    if (nsc > SC_MAX) nsc = SC_MAX;

    const float af = 0.15f;   // fast window, about a third of a second
    float sum = 0;
    int used = 0;
    for (int k = 0; k < nsc; k++) {
        float im = buf[start + 2 * k], re = buf[start + 2 * k + 1];
        float amp = sqrtf(im * im + re * re);
        if (!L->init) { L->mean[k] = amp; L->var[k] = 0; continue; }
        if (amp < 0.5f && L->mean[k] < 0.5f) continue;   // guard and null carriers
        float d = amp - L->mean[k];
        L->mean[k] += af * d;
        L->var[k] = (1.0f - af) * (L->var[k] + af * d * d);
        sum += sqrtf(L->var[k]) / (L->mean[k] + 1.0f);
        used++;
    }
    L->frames++;
    if (!L->init) { L->init = true; return; }
    if (used < 8) return;
    L->raw = sum / used;

    if (!L->base_init) { L->base = L->raw; L->base_init = true; }
    if (cal) {
        L->base += 0.05f * (L->raw - L->base);
    } else {
        // continuous calibration: drift quickly toward calm, very slowly while busy
        float ab = taught_empty ? 0.03f : (L->score < 0.15f) ? 0.004f : 0.0003f;
        L->base += ab * (L->raw - L->base);
    }
    float excess = L->raw - L->base * 1.25f;
    float s = excess / (L->base * 1.5f + 0.002f);
    if (s < 0) s = 0;
    if (s > 1) s = 1;
    if (cal) s = 0;
    L->score += 0.3f * (s - L->score);

    sense_lock();
    g_gw.link[0][idx] = L->score;
    g_gw.link_us[0][idx] = esp_timer_get_time();
    g_gw.nodes[idx].rssi = info->rx_ctrl.rssi;
    sense_unlock();
}

// ---------- ESP-NOW: boards finding each other and sharing scores ----------

bool sense_cam_live(void)
{
    return g_gw.cam_seen_us && esp_timer_get_time() - g_gw.cam_seen_us < 3 * 1000000LL;
}

void sense_cam_send(float motion, float x, bool empty)
{
    gw_cam_pkt_t c = {
        .magic = GW_CAM_MAGIC, .version = GW_VERSION,
        .motion = (uint8_t)(motion * 255.0f + 0.5f),
        .x = (uint8_t)(x * 255.0f + 0.5f),
        .empty = empty ? 1 : 0,
    };
    sense_lock();
    g_gw.nodes[0].is_cam = true;
    g_gw.cam_seen_us = esp_timer_get_time();
    g_gw.cam_motion = motion; g_gw.cam_x = x; g_gw.cam_empty = empty;
    sense_unlock();
    esp_now_send(BCAST, (const uint8_t *)&c, sizeof(c));
}

static void now_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len >= (int)sizeof(gw_cam_pkt_t) && ((const gw_cam_pkt_t *)data)->magic == GW_CAM_MAGIC) {
        const gw_cam_pkt_t *c = (const gw_cam_pkt_t *)data;
        if (c->version != GW_VERSION) return;
        sense_lock();
        int i = add_node_locked(info->src_addr);
        if (i > 0) g_gw.nodes[i].is_cam = true;
        g_gw.cam_seen_us = esp_timer_get_time();
        g_gw.cam_motion = c->motion / 255.0f;
        g_gw.cam_x = c->x / 255.0f;
        g_gw.cam_empty = c->empty != 0;
        sense_unlock();
        return;
    }
    if (len < 8) return;
    const gw_pkt_t *p = (const gw_pkt_t *)data;
    if (p->magic != GW_MAGIC || p->version != GW_VERSION) return;
    int64_t now = esp_timer_get_time();

    sense_lock();
    int i = add_node_locked(info->src_addr);
    if (i > 0) {
        g_gw.nodes[i].last_seen_us = now;
        s_rx_count[i]++;
        int n = p->count;
        if (n > GW_MAX_NODES - 1) n = GW_MAX_NODES - 1;
        if (len >= (int)(8 + n * sizeof(gw_entry_t))) {
            for (int e = 0; e < n; e++) {
                int j = find_node_locked(p->entry[e].mac);
                if (j < 0 || j == i) continue;
                g_gw.link[i][j] = p->entry[e].score / 255.0f;
                g_gw.link_us[i][j] = now;
            }
        }
    }
    sense_unlock();
}

static void tx_task(void *arg)
{
    gw_pkt_t pkt;
    uint16_t seq = 0;
    int64_t last_stat = esp_timer_get_time();
    int64_t last_print = last_stat;

    while (1) {
        int64_t now = esp_timer_get_time();
        memset(&pkt, 0, sizeof(pkt));
        pkt.magic = GW_MAGIC;
        pkt.version = GW_VERSION;
        pkt.seq = seq++;

        sense_lock();
        if (g_gw.calibrating && now > g_gw.calib_until_us) g_gw.calibrating = false;
        int c = 0;
        for (int j = 1; j < GW_MAX_NODES; j++) {
            if (!g_gw.nodes[j].used) continue;
            // a board unheard for a minute has left the wall
            if (now - g_gw.nodes[j].last_seen_us > 60 * 1000000LL) {
                g_gw.nodes[j].used = false;
                continue;
            }
            // a path with no fresh readings decays back to calm
            if (now - g_gw.link_us[0][j] > 2 * 1000000LL) g_gw.link[0][j] *= 0.8f;
            for (int k = 0; k < GW_MAX_NODES; k++)
                if (k != 0 && now - g_gw.link_us[j][k] > 3 * 1000000LL) g_gw.link[j][k] *= 0.8f;
            memcpy(pkt.entry[c].mac, g_gw.nodes[j].mac, 6);
            float s = g_gw.link[0][j];
            pkt.entry[c].score = (uint8_t)(s * 255.0f + 0.5f);
            c++;
        }
        pkt.count = c;
        if (now - last_stat >= 1000000LL) {
            float dt = (now - last_stat) / 1e6f;
            for (int j = 1; j < GW_MAX_NODES; j++) {
                g_gw.nodes[j].pps = s_rx_count[j] / dt;
                s_rx_count[j] = 0;
            }
            last_stat = now;
        }
        sense_unlock();

        esp_now_send(BCAST, (const uint8_t *)&pkt, 8 + c * sizeof(gw_entry_t));

        // one JSON line twice a second for the browser monitor on the flasher page
        if (now - last_print >= 500000LL) {
            last_print = now;
            int order[GW_MAX_NODES], selfp = 0;
            int n = sense_sorted(order, &selfp);
            static char line[2048];
            int o = snprintf(line, sizeof(line), "{\"gw\":%d,\"self\":%d,\"cal\":%d,\"nodes\":[",
                             GW_VERSION, selfp, g_gw.calibrating ? 1 : 0);
            sense_lock();
            for (int a = 0; a < n && o < (int)sizeof(line) - 40; a++) {
                const uint8_t *m = g_gw.nodes[order[a]].mac;
                o += snprintf(line + o, sizeof(line) - o, "%s\"%02x%02x\"", a ? "," : "", m[4], m[5]);
            }
            o += snprintf(line + o, sizeof(line) - o, "],\"cam\":%.2f,\"camlive\":%d,\"links\":[",
                          g_gw.cam_motion, sense_cam_live() ? 1 : 0);
            bool first = true;
            // only paths with something on them; the monitor draws the rest as calm
            for (int a = 0; a < n; a++)
                for (int b = a + 1; b < n && o < (int)sizeof(line) - 24; b++) {
                    float s = pair_score(order[a], order[b]);
                    if (s < 0.04f) continue;
                    o += snprintf(line + o, sizeof(line) - o, "%s[%d,%d,%.2f]", first ? "" : ",", a, b, s);
                    first = false;
                }
            sense_unlock();
            snprintf(line + o, sizeof(line) - o, "]}");
            printf("%s\n", line);
        }

        // small random jitter so six boards never shout in lockstep
        int hz = GW_TX_HZ, nn = sense_node_count();
        if (nn * hz > GW_AIR_BUDGET) hz = GW_AIR_BUDGET / nn;
        if (hz < 5) hz = 5;
        int wait = 1000 / hz - 5 + (int)(esp_random() % 10);
        vTaskDelay(pdMS_TO_TICKS(wait));
    }
}

void sense_start(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(GW_CHANNEL, WIFI_SECOND_CHAN_NONE));

    memset(&g_gw, 0, sizeof(g_gw));
    g_gw.nodes[0].used = true;
    esp_read_mac(g_gw.nodes[0].mac, ESP_MAC_WIFI_STA);

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(now_recv_cb));
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, BCAST, 6);
    peer.channel = GW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    // send as OFDM (HT20 MCS0) so the receivers get full CSI, not the thin 802.11b kind
    esp_now_rate_config_t rate = {
        .phymode = WIFI_PHY_MODE_HT20,
        .rate = WIFI_PHY_RATE_MCS0_LGI,
        .ersu = false,
        .dcm = false,
    };
    esp_now_set_peer_rate_config(BCAST, &rate);

    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
#if CONFIG_SOC_WIFI_HE_SUPPORT
    wifi_csi_config_t csi = {
        .enable = 1,
        .acquire_csi_legacy = 1,
        .acquire_csi_ht20 = 1,
        .acquire_csi_ht40 = 0,
        .acquire_csi_su = 0,
        .acquire_csi_mu = 0,
        .acquire_csi_dcm = 0,
        .acquire_csi_beamformed = 0,
        .acquire_csi_he_stbc = 0,
        .val_scale_cfg = 0,
        .dump_ack_en = 0,
    };
#else
    wifi_csi_config_t csi = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = false,
        .ltf_merge_en = true,
        .channel_filter_en = false,
        .manu_scale = false,
        .shift = 0,
    };
#endif
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));

    sense_recalibrate();
    xTaskCreate(tx_task, "gw_tx", 4096, NULL, 5, NULL);
}
