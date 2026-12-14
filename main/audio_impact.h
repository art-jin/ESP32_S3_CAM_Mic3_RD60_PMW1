#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "doa.h"

typedef struct {
    int16_t imp_db;      /* max transient burst SNR over noise floor (dB), 0=none */
    uint8_t crest_x10;   /* peak/RMS * 10 of peak impact frame, 0=none */
    int16_t ago_ms;      /* ms before query (0..10000), -1=none */
    int16_t az_deg;      /* raw single-frame 3-mic DOA 0..359, -1=invalid */
    int8_t  az_match;    /* 1: |diff|<=60°, 0: >60°, -1: no valid az */
    uint8_t speech_cnt;  /* high-conf speech frames in last 10s (0..200) */
    uint8_t in_session;  /* 1 if cmd/session active during window/now */
} audio_impact_summary_t;

void audio_impact_init(void);
void audio_impact_set_session(bool active);

/* Feed one raw (pre-emphasis-free) interleaved 3-ch DMA buffer + DOA result.
 * Runs in mic_task at 20 Hz (50 ms/frame). */
void audio_impact_feed(const int16_t *dma, size_t n_per_ch,
                       const doa_result_t *doa, bool servo_moving);

/* Snapshot last 10 s acoustic summary against radar_az_deg (0..359, <0=unknown). */
void audio_impact_query(int16_t radar_az_deg, audio_impact_summary_t *out);
