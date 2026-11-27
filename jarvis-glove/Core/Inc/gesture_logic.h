#ifndef GESTURE_LOGIC_H
#define GESTURE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} AccelRaw_t;

typedef struct {
    float pitch_deg;
    float roll_deg;
} Tilt_t;

typedef struct {
    int16_t pitch_cdeg;
    int16_t roll_cdeg;
} Angles_t;

typedef struct {
    Tilt_t s;
    bool primed;
} TiltFilter_t;

typedef struct {
    float sum_pitch_sin;
    float sum_pitch_cos;
    float sum_roll_sin;
    float sum_roll_cos;
    uint16_t count;
} BiasCal_t;

typedef struct {
    uint8_t candidate;
    uint8_t count;
    uint8_t last_sent;
} Debounce_t;

bool Gesture_TiltFromAccel(const AccelRaw_t *raw, Tilt_t *out);
Tilt_t Gesture_RemoveBias(Tilt_t tilt, Tilt_t bias);
float Gesture_Wrap180(float deg);
Angles_t Gesture_ToCdeg(Tilt_t tilt);

void TiltFilter_Reset(TiltFilter_t *f);
Tilt_t TiltFilter_Update(TiltFilter_t *f, Tilt_t y);

void BiasCal_Reset(BiasCal_t *cal);
bool BiasCal_Add(BiasCal_t *cal, Tilt_t sample);
bool BiasCal_Done(const BiasCal_t *cal);
Tilt_t BiasCal_Bias(const BiasCal_t *cal);

Command_t Gesture_Classify(Angles_t angles);

void Debounce_Reset(Debounce_t *d);
bool Debounce_Update(Debounce_t *d, Command_t cmd, Command_t *out);

#endif
