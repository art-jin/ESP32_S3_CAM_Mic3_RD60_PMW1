#include "audio_impact.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "mic_capture.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *TAG = "aud_imp";

#define AUDIO_RING_N         200     /* 10 s @ 20 Hz */
#define AUDIO_WIN_MS         10000U
#define AUDIO_SUB_N          4       /* 4 x 12.5 ms sub-windows per 50 ms frame */
#define AUDIO_IMP_DB_MIN     10.0f   /* loose P0 capture gate */
#define AUDIO_SUB_RMS_MIN    120.0f
#define AUDIO_BURST_MAX      6       /* <=300 ms = transient impact */
#define AUDIO_AZ_MATCH_DEG   60.0f

#define SLOT_FLAG_SPEECH     0x01
#define SLOT_FLAG_SESSION    0x02

typedef struct {
    uint32_t t_ms;
    int16_t  snr_db;
    int16_t  raw_az;
    uint8_t  crest_x10;
    uint8_t  burst_len;
    uint8_t  flags;
    uint8_t  pad;
} audio_slot_t;

_Static_assert(sizeof(audio_slot_t) == 12, "audio_slot_t expected 12B");

static audio_slot_t      s_ring[AUDIO_RING_N];
static int               s_head = 0;
static int               s_count = 0;
static float             s_noise_floor = 60.0f;
static bool              s_floor_init = false;
static uint8_t           s_burst_frames = 0;
static volatile bool     s_in_session = false;
static SemaphoreHandle_t s_lock = NULL;

static float wrap180(float d)
{
    while (d >  180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

static int16_t solve_raw_3mic_az(const doa_result_t *doa)
{
    if (!doa || !doa->lr_independent) return -1;
    if (doa->peak_pair[0] < 0.25f && doa->peak_pair[1] < 0.25f) return -1;

    float sin_a = doa->lag_pair_raw[0] / DOA_K;
    float cos_a = (doa->lag_pair_raw[0] - 2.0f * doa->lag_pair_raw[1])
                  / (DOA_K * 1.7320508f);
    float mag2 = sin_a * sin_a + cos_a * cos_a;
    if (mag2 < 0.01f || mag2 >= 4.0f) return -1;
    float deg = atan2f(sin_a, cos_a) * 180.0f / (float)M_PI;
    if (deg < 0.0f) deg += 360.0f;
    int16_t az = (int16_t)lroundf(deg) % 360;
    if (az < 0) az += 360;
    return az;
}

void audio_impact_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    memset(s_ring, 0, sizeof(s_ring));
    s_head = 0;
    s_count = 0;
    s_noise_floor = 60.0f;
    s_floor_init = false;
    s_burst_frames = 0;
    s_in_session = false;
    ESP_LOGI(TAG, "init: %d-slot ring (%uB), gate=%.0fdB, az_match=±%.0f°",
             AUDIO_RING_N, (unsigned)sizeof(s_ring),
             AUDIO_IMP_DB_MIN, AUDIO_AZ_MATCH_DEG);
}

void audio_impact_set_session(bool active)
{
    s_in_session = active;
}

void audio_impact_feed(const int16_t *dma, size_t n_per_ch,
                       const doa_result_t *doa, bool servo_moving)
{
    if (!s_lock || !dma || n_per_ch < AUDIO_SUB_N) return;

    size_t sub_len = n_per_ch / AUDIO_SUB_N;
    float best_sub_rms = 0.0f;
    float best_raw_rms = 0.0f;
    float best_crest   = 0.0f;

    /* Scan raw PCM before 0.97 pre-emphasis so 50-300 Hz thud energy is preserved. */
    for (int ch = 0; ch < MIC_NUM_CHANNELS; ch++) {
        int64_t sum = 0;
        for (size_t i = 0; i < n_per_ch; i++) {
            sum += dma[i * MIC_NUM_CHANNELS + ch];
        }
        float mean = (float)sum / (float)n_per_ch;

        float full_sq = 0.0f;
        float peak_abs = 0.0f;
        float ch_sub_max = 0.0f;
        for (size_t s = 0; s < AUDIO_SUB_N; s++) {
            float sub_sq = 0.0f;
            size_t base = s * sub_len;
            for (size_t k = 0; k < sub_len; k++) {
                float d = (float)dma[(base + k) * MIC_NUM_CHANNELS + ch] - mean;
                float ad = fabsf(d);
                if (ad > peak_abs) peak_abs = ad;
                sub_sq += d * d;
            }
            full_sq += sub_sq;
            float srms = sqrtf(sub_sq / (float)sub_len);
            if (srms > ch_sub_max) ch_sub_max = srms;
        }
        float full_rms = sqrtf(full_sq / (float)(AUDIO_SUB_N * sub_len));
        if (ch_sub_max > best_sub_rms) {
            best_sub_rms = ch_sub_max;
            best_raw_rms = full_rms;
            best_crest = peak_abs / (full_rms + 1.0f);
        }
    }

    if (!servo_moving && !s_floor_init) {
        s_noise_floor = best_raw_rms > 10.0f ? best_raw_rms : 10.0f;
        s_floor_init = true;
    }

    float snr_db = 20.0f * log10f((best_sub_rms + 1.0f) / (s_noise_floor + 1.0f));
    bool candidate = !servo_moving && snr_db >= AUDIO_IMP_DB_MIN
                     && best_sub_rms >= AUDIO_SUB_RMS_MIN;

    if (!servo_moving && !candidate) {
        float alpha = (best_raw_rms < s_noise_floor) ? 0.08f : 0.01f;
        s_noise_floor = (1.0f - alpha) * s_noise_floor + alpha * best_raw_rms;
        if (s_noise_floor < 10.0f) s_noise_floor = 10.0f;
    }

    if (candidate) {
        if (s_burst_frames < 255) s_burst_frames++;
    } else {
        s_burst_frames = 0;
    }

    uint8_t flags = 0;
    if (!servo_moving && doa && doa->mode != DOA_MODE_INVALID && doa->confidence >= 0.5f) {
        flags |= SLOT_FLAG_SPEECH;
    }
    if (s_in_session) {
        flags |= SLOT_FLAG_SESSION;
    }

    int16_t raw_az = candidate ? solve_raw_3mic_az(doa) : -1;
    int cx10 = (int)lroundf(best_crest * 10.0f);
    if (cx10 < 0) cx10 = 0;
    if (cx10 > 255) cx10 = 255;

    audio_slot_t slot = {
        .t_ms      = (uint32_t)(esp_timer_get_time() / 1000LL),
        .snr_db    = candidate ? (int16_t)lroundf(snr_db) : 0,
        .raw_az    = raw_az,
        .crest_x10 = candidate ? (uint8_t)cx10 : 0,
        .burst_len = s_burst_frames,
        .flags     = flags,
        .pad       = 0,
    };

    xSemaphoreTake(s_lock, portMAX_DELAY);
    /* Once a burst exceeds transient duration, mark its leading frames > max so
     * continuous speech/TV onset isn't mistaken for an impact impulse. */
    if (s_burst_frames == AUDIO_BURST_MAX + 1) {
        int back = s_count < AUDIO_BURST_MAX ? s_count : AUDIO_BURST_MAX;
        for (int k = 1; k <= back; k++) {
            int idx = (s_head + AUDIO_RING_N - k) % AUDIO_RING_N;
            if (s_ring[idx].snr_db > 0 && s_ring[idx].burst_len <= AUDIO_BURST_MAX) {
                s_ring[idx].burst_len = AUDIO_BURST_MAX + 1;
            }
        }
    }
    s_ring[s_head] = slot;
    s_head = (s_head + 1) % AUDIO_RING_N;
    if (s_count < AUDIO_RING_N) s_count++;
    xSemaphoreGive(s_lock);
}

void audio_impact_query(int16_t radar_az_deg, audio_impact_summary_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->ago_ms   = -1;
    out->az_deg   = -1;
    out->az_match = -1;
    out->in_session = s_in_session ? 1 : 0;
    if (!s_lock) return;

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    int16_t best_db = 0;
    int16_t best_ago = -1;
    int16_t best_az = -1;
    uint8_t best_crest = 0;
    uint16_t speech = 0;
    bool sess = s_in_session;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int k = 0; k < s_count; k++) {
        int idx = (s_head + AUDIO_RING_N - 1 - k) % AUDIO_RING_N;
        const audio_slot_t *sl = &s_ring[idx];
        uint32_t age = now_ms - sl->t_ms;
        if (age > AUDIO_WIN_MS) break;
        if (sl->flags & SLOT_FLAG_SPEECH) speech++;
        if (sl->flags & SLOT_FLAG_SESSION) sess = true;
        if (sl->snr_db > 0 && sl->burst_len > 0 && sl->burst_len <= AUDIO_BURST_MAX) {
            if (sl->snr_db > best_db) {
                best_db    = sl->snr_db;
                best_ago   = (int16_t)age;
                best_az    = sl->raw_az;
                best_crest = sl->crest_x10;
            }
        }
    }
    xSemaphoreGive(s_lock);

    out->imp_db     = best_db;
    out->crest_x10  = best_crest;
    out->ago_ms     = best_ago;
    out->az_deg     = best_az;
    out->speech_cnt = (uint8_t)(speech > 200 ? 200 : speech);
    out->in_session = sess ? 1 : 0;
    if (best_az >= 0 && radar_az_deg >= 0) {
        float diff = fabsf(wrap180((float)best_az - (float)radar_az_deg));
        out->az_match = (diff <= AUDIO_AZ_MATCH_DEG) ? 1 : 0;
    }
}
