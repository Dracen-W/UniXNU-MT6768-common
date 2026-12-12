/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * mt6768_audio_abi.h - Shared ABI between MT6768 kernel audio services
 * and the CoreAudio AudioServerPlugIn userland HAL driver.
 */
#ifndef MT6768_AUDIO_ABI_H
#define MT6768_AUDIO_ABI_H

#include <stdint.h>

#define MT6768_AUDIO_SERVICE_NAME        "Mt6768AudioService"
#define MT6768_AUDIO_LEGACY_SERVICE_NAME "MerlinxAudioService"
#define MT6768_AUDIO_SHM_MAGIC           0x4D584155U /* "MXAU" */
#define MT6768_AUDIO_SHM_VERSION         1U

#define MT6768_AUDIO_SAMPLE_RATE         48000U
#define MT6768_AUDIO_CHANNELS            2U
#define MT6768_AUDIO_BYTES_PER_FRAME     4U          /* S16LE stereo */
#define MT6768_AUDIO_RING_OFFSET         0x1000U     /* Page 1..8 = 32 KB DMA ring */
#define MT6768_AUDIO_RING_FRAMES         8192U       /* 170.67 ms @ 48 kHz */
#define MT6768_AUDIO_RING_BYTES          (MT6768_AUDIO_RING_FRAMES * MT6768_AUDIO_BYTES_PER_FRAME)
#define MT6768_AUDIO_SHM_TOTAL_BYTES     0x10000U    /* 64 KB physically contiguous */

/* IOUserClient externalMethod selectors */
enum {
    MT6768_AUDIO_SEL_START        = 0, /* in: [sample_rate, route_mask] */
    MT6768_AUDIO_SEL_STOP         = 1, /* in: none */
    MT6768_AUDIO_SEL_SET_VOLUME   = 2, /* in: [volume_q16 (0..65536), muted (0/1)] */
    MT6768_AUDIO_SEL_GET_POSITION = 3, /* out: [hw_frame_pos, host_time_ticks, running, hw_flags] */
    MT6768_AUDIO_SEL_LOG_UNKNOWN  = 4, /* in: [obj, selector, scope, op] */
};

/* Route bitmask */
#define MT6768_AUDIO_ROUTE_SPEAKER       (1U << 0)   /* I2S3 -> board SmartPA */
#define MT6768_AUDIO_ROUTE_HEADPHONE     (1U << 1)   /* ADDA -> MT6358 */

/* Hardware status flags */
#define MT6768_AUDIO_HW_AFE_ACTIVE       (1U << 0)
#define MT6768_AUDIO_HW_SMARTPA_OK       (1U << 1)
#define MT6768_AUDIO_HW_MT6358_OK        (1U << 2)
#define MT6768_AUDIO_HW_DISABLED         (1U << 3)

struct Mt6768AudioSharedHeader {
    uint32_t magic;
    uint32_t version;
    uint32_t sample_rate;
    uint32_t channels;
    uint32_t ring_offset;
    uint32_t ring_frames;
    uint32_t ring_bytes;
    uint32_t running;
    uint32_t volume_q16;       /* 0..65536 (65536 = 0 dB) */
    uint32_t muted;            /* 0 = unmuted, 1 = muted */
    uint32_t route_mask;
    uint32_t hw_flags;
    uint32_t smartpa_devid;
    uint32_t smartpa_revid;
    uint32_t afe_dl1_base;
    uint32_t afe_dl1_cur;
    uint64_t hw_frame_pos;     /* Monotonic hardware frames played since Start */
    uint64_t write_frame_pos;  /* Latest sample frame written by plugin */
    uint64_t start_host_time;  /* mach_absolute_time() when Start executed */
    uint64_t last_host_time;   /* mach_absolute_time() of last GetPosition */
};

/* Backward-compatible merlinx aliases */
#define MERLINX_AUDIO_SERVICE_NAME       MT6768_AUDIO_LEGACY_SERVICE_NAME
#define MERLINX_AUDIO_SHM_MAGIC          MT6768_AUDIO_SHM_MAGIC
#define MERLINX_AUDIO_SHM_VERSION        MT6768_AUDIO_SHM_VERSION
#define MERLINX_AUDIO_SAMPLE_RATE        MT6768_AUDIO_SAMPLE_RATE
#define MERLINX_AUDIO_CHANNELS           MT6768_AUDIO_CHANNELS
#define MERLINX_AUDIO_BYTES_PER_FRAME    MT6768_AUDIO_BYTES_PER_FRAME
#define MERLINX_AUDIO_RING_OFFSET        MT6768_AUDIO_RING_OFFSET
#define MERLINX_AUDIO_RING_FRAMES        MT6768_AUDIO_RING_FRAMES
#define MERLINX_AUDIO_RING_BYTES         MT6768_AUDIO_RING_BYTES
#define MERLINX_AUDIO_SHM_TOTAL_BYTES    MT6768_AUDIO_SHM_TOTAL_BYTES
#define MERLINX_AUDIO_SEL_START          MT6768_AUDIO_SEL_START
#define MERLINX_AUDIO_SEL_STOP           MT6768_AUDIO_SEL_STOP
#define MERLINX_AUDIO_SEL_SET_VOLUME     MT6768_AUDIO_SEL_SET_VOLUME
#define MERLINX_AUDIO_SEL_GET_POSITION   MT6768_AUDIO_SEL_GET_POSITION
#define MERLINX_AUDIO_SEL_LOG_UNKNOWN    MT6768_AUDIO_SEL_LOG_UNKNOWN
#define MERLINX_AUDIO_ROUTE_SPEAKER      MT6768_AUDIO_ROUTE_SPEAKER
#define MERLINX_AUDIO_ROUTE_HEADPHONE    MT6768_AUDIO_ROUTE_HEADPHONE
#define MERLINX_AUDIO_HW_AFE_ACTIVE      MT6768_AUDIO_HW_AFE_ACTIVE
#define MERLINX_AUDIO_HW_CS35L41_OK      MT6768_AUDIO_HW_SMARTPA_OK
#define MERLINX_AUDIO_HW_MT6358_OK       MT6768_AUDIO_HW_MT6358_OK
#define MERLINX_AUDIO_HW_DISABLED        MT6768_AUDIO_HW_DISABLED
typedef struct Mt6768AudioSharedHeader   MerlinxAudioSharedHeader;

#endif /* MT6768_AUDIO_ABI_H */
