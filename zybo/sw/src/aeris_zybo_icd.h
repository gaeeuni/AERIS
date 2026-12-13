#ifndef AERIS_ZYBO_ICD_H
#define AERIS_ZYBO_ICD_H
#include <stdint.h>
#define AERIS_ZYBO_UDP_PORT     5005
#define AERIS_ZYBO_TCP_PORT     5006
#define AERIS_IMG_WIDTH         640
#define AERIS_IMG_HEIGHT        360
#define AERIS_ROWS_PER_PKT      2
#define AERIS_PKTS_PER_FRAME    (AERIS_IMG_HEIGHT / AERIS_ROWS_PER_PKT)
#define AERIS_FRAME_BYTES       (AERIS_IMG_WIDTH * AERIS_IMG_HEIGHT)
#define AERIS_VIDEO_MAGIC       0xAE51
#define AERIS_FACILITY_MAGIC    0xFA15
#pragma pack(push, 1)
typedef struct {
    uint16_t magic;
    uint16_t frame_id;
    uint16_t row_start;
    uint16_t row_count;
    uint32_t timestamp_ms;
    uint8_t  pixels[1280];
} aeris_video_pkt_t;
typedef struct {
    uint16_t magic;
    char     icao[8];
    char     rwy_id[8];
    double   thr_lat;
    double   thr_lon;
    float    thr_elev_ft;
    float    rwy_hdg_mag;
    float    rwy_length_m;
    uint16_t crc16;
} aeris_facility_pkt_t;
#pragma pack(pop)
#endif
