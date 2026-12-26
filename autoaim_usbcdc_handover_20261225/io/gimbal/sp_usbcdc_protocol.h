#ifndef SP_USB_CDC_PROTOCOL_H
#define SP_USB_CDC_PROTOCOL_H

/* Original SP wire format. Transport only: no motor, mode or fire policy. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define SP_COMMAND_SIZE 29u
#define SP_TELEMETRY_SIZE 43u

/* VisionToGimbal.mode values (keep 29-byte frame unchanged) */
#define SP_CMD_IDLE            0u
#define SP_CMD_CTRL_NO_FIRE    1u
#define SP_CMD_CTRL_FIRE       2u
#define SP_CMD_SMALL_YAW_ONLY  3u  /* small yaw + pitch only, big yaw locked, no fire */
#define SP_CMD_SMALL_YAW_FIRE  4u  /* small yaw + pitch only, big yaw locked, fire    */

typedef struct __attribute__((packed)) {
    uint8_t head[2];
    uint8_t mode;
    float yaw, yaw_vel, yaw_acc;
    float pitch, pitch_vel, pitch_acc;
    uint16_t crc16;
} SpVisionToGimbal;

typedef struct __attribute__((packed)) {
    uint8_t head[2];
    uint8_t mode;
    float q[4]; /* wxyz */
    float yaw, yaw_vel, pitch, pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint16_t crc16;
} SpGimbalToVision;

typedef char SpFloatMustBe4Bytes[(sizeof(float) == 4) ? 1 : -1];
typedef char SpCommandMustBe29Bytes[(sizeof(SpVisionToGimbal) == SP_COMMAND_SIZE) ? 1 : -1];
typedef char SpTelemetryMustBe43Bytes[(sizeof(SpGimbalToVision) == SP_TELEMETRY_SIZE) ? 1 : -1];

static inline uint16_t sp_crc16(const uint8_t *data, size_t size)
{
    uint16_t crc = 0xffffu;
    while (size--) {
        crc ^= *data++;
        for (unsigned i = 0; i < 8; ++i)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u));
    }
    return crc;
}

static inline void sp_frame_finish(uint8_t *data, size_t size)
{
    uint16_t crc = sp_crc16(data, size - 2);
    data[size - 2] = (uint8_t)crc;
    data[size - 1] = (uint8_t)(crc >> 8);
}

static inline int sp_frame_valid(const uint8_t *data, size_t size)
{
    return size >= 4 && data[0] == 'S' && data[1] == 'P' &&
        sp_crc16(data, size - 2) ==
            (uint16_t)((uint16_t)data[size - 2] | ((uint16_t)data[size - 1] << 8));
}

/* Fixed-length stream parser. One instance per receiving direction. */
typedef struct {
    uint8_t data[SP_TELEMETRY_SIZE];
    uint8_t used;
    uint8_t frame_size;
} SpStream;

static inline void sp_stream_init(SpStream *stream, uint8_t frame_size)
{
    memset(stream, 0, sizeof(*stream));
    stream->frame_size = frame_size;
}

/* Returns 1 only when a complete CRC-valid frame has been copied to out. */
static inline int sp_stream_push(SpStream *stream, uint8_t byte, uint8_t *out)
{
    if (stream->frame_size != SP_COMMAND_SIZE && stream->frame_size != SP_TELEMETRY_SIZE)
        return 0;
    stream->data[stream->used++] = byte;
    for (;;) {
        if (stream->used == 0) return 0;
        if (stream->data[0] != 'S' || (stream->used >= 2 && stream->data[1] != 'P')) {
            memmove(stream->data, stream->data + 1, --stream->used);
            continue;
        }
        if (stream->used < stream->frame_size) return 0;
        if (sp_frame_valid(stream->data, stream->frame_size)) {
            memcpy(out, stream->data, stream->frame_size);
            stream->used = 0;
            return 1;
        }
        /* A bad candidate may contain the start of the next good frame. */
        memmove(stream->data, stream->data + 1, --stream->used);
    }
}

#endif
