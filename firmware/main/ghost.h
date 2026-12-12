// Ghost Wall: six ESP32-C6 boards that watch Wi-Fi for movement.
// Every board is a radio node and a screen at the same time.
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define GW_MAX_NODES   24     // any mix of screen boards and camera boards, up to 24
#define GW_CHANNEL     1      // every board must share one channel
#define GW_TX_HZ       20     // packets each board sends per second on a small wall
#define GW_AIR_BUDGET  160    // packets per second for the whole wall; big walls slow each board down to fit
#define GW_MAGIC       0x54534847u  // "GHST"
#define GW_VERSION     1
#define GW_CAM_MAGIC   0x4d414347u  // "GCAM", sent by the camera teacher

typedef struct {
    bool     used;
    uint8_t  mac[6];
    int64_t  last_seen_us;    // last ESP-NOW packet heard from this node
    float    pps;             // packets per second heard from it
    int8_t   rssi;
    bool     is_cam;          // this node is the camera teacher
} gw_node_t;

// Shared picture of the whole wall.
typedef struct {
    gw_node_t nodes[GW_MAX_NODES];   // index 0 is always this board
    // link[i][j]: motion score 0..1 on the radio path between node i and node j
    float     link[GW_MAX_NODES][GW_MAX_NODES];
    int64_t   link_us[GW_MAX_NODES][GW_MAX_NODES];
    bool      calibrating;
    int64_t   calib_until_us;
    // camera teacher, when one is on the wall
    int64_t   cam_seen_us;
    float     cam_motion;     // 0..1 how much of the picture is moving
    float     cam_x;          // 0..1 where across the picture the movement is
    bool      cam_empty;      // camera has seen an empty room for a while
} gw_state_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  version;
    uint8_t  motion;          // 0..255
    uint8_t  x;               // 0..255
    uint8_t  empty;           // 1 when the camera vouches the room is empty
} gw_cam_pkt_t;

extern gw_state_t g_gw;

void  sense_start(void);
void  sense_recalibrate(void);
int   sense_node_count(void);
// fills order[] with node indexes sorted by MAC; returns count; *self_pos = rank of this board
int   sense_sorted(int order[GW_MAX_NODES], int *self_pos);
float sense_local_score(void);       // strongest link touching this board
float sense_wall_score(void);        // strongest link anywhere in the room
void  sense_lock(void);
void  sense_unlock(void);
bool  sense_cam_live(void);         // a camera teacher was heard in the last 3 s
void  sense_cam_send(float motion, float x, bool empty);  // camera board only

void  screen_start(void);
