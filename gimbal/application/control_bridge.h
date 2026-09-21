#ifndef CONTROL_BRIDGE_H
#define CONTROL_BRIDGE_H
#include <stdint.h>
#include "control_config.h"
enum { CONTROL_DR16=0, CONTROL_REFEREE=1 };
enum { CONTROL_FIRE_OFF=0, CONTROL_FIRE_SINGLE=1, CONTROL_FIRE_BURST=2 };
typedef struct {
    int16_t ch[4], mouse_x, mouse_y;
    uint16_t keys;
    uint8_t sw[2], left, right, online;
} ControlInput;
typedef struct {
    uint8_t enabled, chassis_mode, fire, source;
    int16_t yaw, pitch;
    int16_t height; /* Signed height rate command, -660..660; zero holds. */
    uint8_t height_mode;
    float x, y;
    uint32_t epoch;
} ControlCommand;
typedef struct {
    ControlCommand command;
    uint32_t neutral_since, chord_since;
    uint16_t old_keys, switch_keys;
    uint8_t source, stopped_seen, neutral_tracking, chord_tracking, chord_latched;
    uint8_t keyboard_enabled, keyboard_spin, fire_armed;
    uint8_t height_mode, stick_mode_valid, right_stick_ready;
} ControlSelector;
typedef struct {
    uint8_t bytes[256];
    uint16_t used, heat_limit, heat, cooling;
    uint8_t shooter_power, status_seen, heat_seen;
    uint32_t byte_ms, control_ms, status_ms, heat_ms, count, rejected;
    ControlInput input;
} ControlReferee;
typedef struct { uint8_t data[8], pending; uint32_t queued_ms; } ControlTxSlot;
typedef struct { ControlTxSlot slot[5]; uint32_t replaced, busy, sent[5]; } ControlTxQueue;
int ControlDmFeedbackReady(uint8_t can, uint16_t motor_id, uint8_t raw_state);
float ControlClamp(float v, float low, float high);
float ControlWrap(float v);
void ControlSelect(ControlSelector *s, const ControlInput *rc, const ControlInput *ref, uint32_t now);
void ControlDisarm(ControlSelector *s);
void ControlRefereeFeed(ControlReferee *p, uint8_t byte, uint32_t now);
void ControlPackChassis(uint8_t out[3][8], uint8_t mode, uint8_t running, uint8_t friction,
                        float x, float y, float relative, float left, float right, float pitch);
void ControlPackCurrents(uint8_t out[8], float right, float left, float feeder, uint8_t can);
void ControlTxOffer(ControlTxQueue *q, unsigned slot, const uint8_t data[8], uint32_t now);
int ControlTxNext(ControlTxQueue *q, uint8_t bus);
void ControlTxDone(ControlTxQueue *q, unsigned slot, uint8_t success);
extern const uint16_t control_tx_ids[5];
#endif
