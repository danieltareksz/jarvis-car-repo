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
#define DEG_TO_RAD      (0.0174532925f) /* pi / 180                   */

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

    /* a: tilt about the sensor's Y axis (X end down = +), in [-90, 90]
     * b: tilt about the sensor's X axis (Y end down = +), in (-180, 180] */
    float a = atan2f(-x, sqrtf((y * y) + (z * z))) * RAD_TO_DEG;
    float b = atan2f(y, z) * RAD_TO_DEG;
#if GESTURE_SWAP_AXES
    /* Sensor turned 90 deg on the hand: Y runs along the fingers, so b is the
     * fingers-down tilt (pitch) and -a is the right-side-down tilt (roll). */
    out->pitch_deg = GESTURE_PITCH_SIGN * b;
    out->roll_deg  = GESTURE_ROLL_SIGN  * -a;
#else
    out->pitch_deg = GESTURE_PITCH_SIGN * a;
    out->roll_deg  = GESTURE_ROLL_SIGN  * b;
#endif
    return true;
}

/* Bring an angle back into (-180, +180] deg. atan2 roll lives on a circle:
 * without this, a bias near +/-180 (sensor upside down) turns a small tilt
 * into a ~360 deg jump that saturates the int16 centi-degrees. */
float Gesture_Wrap180(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

Tilt_t Gesture_RemoveBias(Tilt_t tilt, Tilt_t bias)
{
    Tilt_t t = {
        .pitch_deg = Gesture_Wrap180(tilt.pitch_deg - bias.pitch_deg),
        .roll_deg  = Gesture_Wrap180(tilt.roll_deg - bias.roll_deg)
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
    cal->sum_pitch_sin = 0.0f;
    cal->sum_pitch_cos = 0.0f;
    cal->sum_roll_sin = 0.0f;
    cal->sum_roll_cos = 0.0f;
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
        cal->sum_pitch_sin += sinf(sample.pitch_deg * DEG_TO_RAD);
        cal->sum_pitch_cos += cosf(sample.pitch_deg * DEG_TO_RAD);
        cal->sum_roll_sin += sinf(sample.roll_deg * DEG_TO_RAD);
        cal->sum_roll_cos += cosf(sample.roll_deg * DEG_TO_RAD);
        cal->count++;
    }
    return BiasCal_Done(cal);
}

Tilt_t BiasCal_Bias(const BiasCal_t *cal)
{
    Tilt_t bias = { .pitch_deg = 0.0f, .roll_deg = 0.0f };
    if ((cal != NULL) && (cal->count > 0U)) {
        bias.pitch_deg = atan2f(cal->sum_pitch_sin, cal->sum_pitch_cos) * RAD_TO_DEG; /* circular mean */
        bias.roll_deg = atan2f(cal->sum_roll_sin, cal->sum_roll_cos) * RAD_TO_DEG;   /* circular mean */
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
