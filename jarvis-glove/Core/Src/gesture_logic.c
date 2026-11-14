/**
 * @file    gesture_logic.c
 * @brief   Pure gesture processing for the glove. See gesture_logic.h.
 *          No HAL or RTOS calls here; floats are fine (tasks only, Cortex-M4F).
 */
#include "gesture_logic.h"
#include <math.h>
#include <stddef.h>
#include "app_config.h"

#define RAD_TO_DEG      (57.2957795f)   /* 180 / pi                   */
#define CDEG_PER_DEG    (100.0f)        /* centi-degrees per degree   */
#define HALF            (0.5f)          /* for rounding to nearest    */

/* ---- Angles --------------------------------------------------------------- */
bool Gesture_TiltFromAccel(const AccelRaw_t *raw, Tilt_t *out)
{
    if ((raw == NULL) || (out == NULL)) {
        return false;
    }
    if ((raw->x == 0) && (raw->y == 0) && (raw->z == 0)) {
        return false;                       /* no gravity seen: not a real reading */
    }
    float x = (float)raw->x;
    float y = (float)raw->y;
    float z = (float)raw->z;

    out->pitch_deg = GESTURE_PITCH_SIGN * atan2f(-x, sqrtf((y * y) + (z * z))) * RAD_TO_DEG;
    out->roll_deg  = GESTURE_ROLL_SIGN  * atan2f(y, z) * RAD_TO_DEG;
    return true;
}

Tilt_t Gesture_RemoveBias(Tilt_t tilt, Tilt_t bias)
{
    Tilt_t t = {
        .pitch_deg = tilt.pitch_deg - bias.pitch_deg,
        .roll_deg  = tilt.roll_deg  - bias.roll_deg
    };
    return t;
}

static int16_t deg_to_cdeg(float deg)
{
    float c = deg * CDEG_PER_DEG;
    if (c >= (float)INT16_MAX) {
        return INT16_MAX;
    }
    if (c <= (float)INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)((c >= 0.0f) ? (c + HALF) : (c - HALF));   /* round to nearest */
}

Angles_t Gesture_ToCdeg(Tilt_t tilt)
{
    Angles_t a = {
        .pitch_cdeg = deg_to_cdeg(tilt.pitch_deg),
        .roll_cdeg  = deg_to_cdeg(tilt.roll_deg)
    };
    return a;
}

/* ---- EWMA filter -------------------------------------------------------- */
void TiltFilter_Reset(TiltFilter_t *f)
{
    if (f == NULL) {
        return;
    }
    f->s.pitch_deg = 0.0f;
    f->s.roll_deg = 0.0f;
    f->primed = false;
}

Tilt_t TiltFilter_Update(TiltFilter_t *f, Tilt_t y)
{
    if (f == NULL) {
        return y;
    }
    if (!f->primed) {
        f->s = y;                           /* first sample: S = Y (no false start from 0) */
        f->primed = true;
        return f->s;
    }
    f->s.pitch_deg = (GESTURE_EWMA_ALPHA * y.pitch_deg) + ((1.0f - GESTURE_EWMA_ALPHA) * f->s.pitch_deg);
    f->s.roll_deg  = (GESTURE_EWMA_ALPHA * y.roll_deg)  + ((1.0f - GESTURE_EWMA_ALPHA) * f->s.roll_deg);
    return f->s;
}

/* ---- Bias calibration -------------------------------------------------- */
void BiasCal_Reset(BiasCal_t *cal)
{
    if (cal == NULL) {
        return;
    }
    cal->sum_pitch_deg = 0.0f;
    cal->sum_roll_deg = 0.0f;
    cal->count = 0U;
}

bool BiasCal_Done(const BiasCal_t *cal)
{
    return (cal != NULL) && (cal->count >= GESTURE_CAL_SAMPLES);
}

bool BiasCal_Add(BiasCal_t *cal, Tilt_t sample)
{
    if (cal == NULL) {
        return false;
    }
    if (!BiasCal_Done(cal)) {
        cal->sum_pitch_deg += sample.pitch_deg;
        cal->sum_roll_deg += sample.roll_deg;
        cal->count++;
    }
    return BiasCal_Done(cal);
}

Tilt_t BiasCal_Bias(const BiasCal_t *cal)
{
    Tilt_t bias = { .pitch_deg = 0.0f, .roll_deg = 0.0f };
    if ((cal != NULL) && (cal->count > 0U)) {
        bias.pitch_deg = cal->sum_pitch_deg / (float)cal->count;
        bias.roll_deg = cal->sum_roll_deg / (float)cal->count;
    }
    return bias;
}

/* ---- Classification ------------------------------------------------------ */
static int32_t abs32(int16_t v)
{
    int32_t w = (int32_t)v;                 /* widen first: -32768 has no int16 opposite */
    return (w < 0) ? -w : w;
}

Command_t Gesture_Classify(Angles_t angles)
{
    int32_t ap = abs32(angles.pitch_cdeg);
    int32_t ar = abs32(angles.roll_cdeg);

    if ((ap < GESTURE_DEADZONE_CDEG) && (ar < GESTURE_DEADZONE_CDEG)) {
        return CMD_STOP;                    /* level hand */
    }

    bool pitch_tilted = (ap >= GESTURE_THRESHOLD_CDEG);
    bool roll_tilted  = (ar >= GESTURE_THRESHOLD_CDEG);

    if (pitch_tilted && (!roll_tilted || (ap >= ar))) {
        return (angles.pitch_cdeg > 0) ? CMD_FORWARD : CMD_BACKWARD;
    }
    if (roll_tilted) {
        return (angles.roll_cdeg > 0) ? CMD_RIGHT : CMD_LEFT;
    }
    return CMD_STOP;                        /* between dead zone and threshold */
}

/* ---- Debounce -------------------------------------------------------------- */
void Debounce_Reset(Debounce_t *d)
{
    if (d == NULL) {
        return;
    }
    d->candidate = (uint8_t)CMD_STOP;
    d->count = 0U;
    d->last_sent = (uint8_t)CMD_STOP;
}

bool Debounce_Update(Debounce_t *d, Command_t cmd, Command_t *out)
{
    if ((d == NULL) || (out == NULL) || !Command_IsValid((uint8_t)cmd)) {
        return false;
    }
    if ((uint8_t)cmd == d->candidate) {
        if (d->count < GESTURE_DEBOUNCE_COUNT) {
            d->count++;                     /* saturates, never wraps */
        }
    } else {
        d->candidate = (uint8_t)cmd;
        d->count = 1U;
    }

    if ((d->count >= GESTURE_DEBOUNCE_COUNT) && (d->candidate != d->last_sent)) {
        d->last_sent = d->candidate;
        *out = (Command_t)d->candidate;
        return true;
    }
    return false;
}
