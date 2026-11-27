#include "gesture_logic.h"
#include <math.h>
#include <stddef.h>
#include "app_config.h"

#define RAD_TO_DEG (57.2957795f)
#define DEG_TO_RAD (0.0174532925f)
#define CDEG_PER_DEG (100.0f)
#define HALF (0.5f)

bool Gesture_TiltFromAccel(const AccelRaw_t *raw, Tilt_t *out) {
    if(raw == NULL || out == NULL) {return false;}
    if(raw->x == 0 && raw->y == 0 && raw->z == 0) {return false;}

    float x = raw->x, y = raw->y, z = raw->z;
    float tilt_about_y = atan2f(-x, sqrtf((y * y) + (z * z))) * RAD_TO_DEG;
    float tilt_about_x = atan2f(y, z) * RAD_TO_DEG;
#if GESTURE_SWAP_AXES
    out->pitch_deg = GESTURE_PITCH_SIGN * tilt_about_x;
    out->roll_deg = GESTURE_ROLL_SIGN * -tilt_about_y;
#else
    out->pitch_deg = GESTURE_PITCH_SIGN * tilt_about_y;
    out->roll_deg = GESTURE_ROLL_SIGN * tilt_about_x;
#endif
    return true;
}

float Gesture_Wrap180(float deg) {
    while(deg > 180.0f) {
        deg -= 360.0f;
    }
    while(deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

Tilt_t Gesture_RemoveBias(Tilt_t tilt, Tilt_t bias) {
    Tilt_t t = {
        .pitch_deg = Gesture_Wrap180(tilt.pitch_deg - bias.pitch_deg),
        .roll_deg = Gesture_Wrap180(tilt.roll_deg - bias.roll_deg)
    };
    return t;
}

static int16_t degToCdeg(float deg) {
    float c = deg * CDEG_PER_DEG;
    if(c >= (float)INT16_MAX) {return INT16_MAX;}
    if(c <= (float)INT16_MIN) {return INT16_MIN;}
    return (int16_t)((c >= 0.0f) ? (c + HALF) : (c - HALF));
}

Angles_t Gesture_ToCdeg(Tilt_t tilt) {
    Angles_t a = {.pitch_cdeg = degToCdeg(tilt.pitch_deg), .roll_cdeg = degToCdeg(tilt.roll_deg)};
    return a;
}

void TiltFilter_Reset(TiltFilter_t *f) {
    if(f == NULL) {return;}
    f->s.pitch_deg = 0.0f;
    f->s.roll_deg = 0.0f;
    f->primed = false;
}

Tilt_t TiltFilter_Update(TiltFilter_t *f, Tilt_t y) {
    if(f == NULL) {return y;}
    if(!f->primed) {
        f->s = y;
        f->primed = true;
        return f->s;
    }
    f->s.pitch_deg = (GESTURE_EWMA_ALPHA * y.pitch_deg) + ((1.0f - GESTURE_EWMA_ALPHA) * f->s.pitch_deg);
    f->s.roll_deg = (GESTURE_EWMA_ALPHA * y.roll_deg) + ((1.0f - GESTURE_EWMA_ALPHA) * f->s.roll_deg);
    return f->s;
}

void BiasCal_Reset(BiasCal_t *cal) {
    if(cal == NULL) {return;}
    cal->sum_pitch_sin = 0.0f;
    cal->sum_pitch_cos = 0.0f;
    cal->sum_roll_sin = 0.0f;
    cal->sum_roll_cos = 0.0f;
    cal->count = 0;
}

bool BiasCal_Done(const BiasCal_t *cal) {return cal != NULL && cal->count >= GESTURE_CAL_SAMPLES;}

bool BiasCal_Add(BiasCal_t *cal, Tilt_t sample) {
    if(cal == NULL) {return false;}
    if(BiasCal_Done(cal)) {return true;}

    cal->sum_pitch_sin += sinf(sample.pitch_deg * DEG_TO_RAD);
    cal->sum_pitch_cos += cosf(sample.pitch_deg * DEG_TO_RAD);
    cal->sum_roll_sin += sinf(sample.roll_deg * DEG_TO_RAD);
    cal->sum_roll_cos += cosf(sample.roll_deg * DEG_TO_RAD);
    cal->count++;
    return BiasCal_Done(cal);
}

Tilt_t BiasCal_Bias(const BiasCal_t *cal) {
    Tilt_t bias = {.pitch_deg = 0.0f, .roll_deg = 0.0f};
    if(cal == NULL || cal->count == 0) {return bias;}
    bias.pitch_deg = atan2f(cal->sum_pitch_sin, cal->sum_pitch_cos) * RAD_TO_DEG;
    bias.roll_deg = atan2f(cal->sum_roll_sin, cal->sum_roll_cos) * RAD_TO_DEG;
    return bias;
}

static int32_t abs32(int16_t v) {
    int32_t w = v;
    return (w < 0) ? -w : w;
}

Command_t Gesture_Classify(Angles_t angles) {
    int32_t ap = abs32(angles.pitch_cdeg);
    int32_t ar = abs32(angles.roll_cdeg);
    if(ap < GESTURE_DEADZONE_CDEG && ar < GESTURE_DEADZONE_CDEG) {return CMD_STOP;}

    bool pitch_tilted = ap >= GESTURE_THRESHOLD_CDEG;
    bool roll_tilted = ar >= GESTURE_THRESHOLD_CDEG;
    if(pitch_tilted && (!roll_tilted || ap >= ar)) {
        return (angles.pitch_cdeg > 0) ? CMD_FORWARD : CMD_BACKWARD;
    }
    if(roll_tilted) {
        return (angles.roll_cdeg > 0) ? CMD_RIGHT : CMD_LEFT;
    }
    return CMD_STOP;
}

void Debounce_Reset(Debounce_t *d) {
    if(d == NULL) {return;}
    d->candidate = CMD_STOP;
    d->count = 0;
    d->last_sent = CMD_STOP;
}

bool Debounce_Update(Debounce_t *d, Command_t cmd, Command_t *out) {
    if(d == NULL || out == NULL || !Command_IsValid(cmd)) {return false;}
    if(cmd == d->candidate) {
        if(d->count < GESTURE_DEBOUNCE_COUNT) {d->count++;}
    }
    else {
        d->candidate = cmd;
        d->count = 1;
    }

    if(d->count < GESTURE_DEBOUNCE_COUNT || d->candidate == d->last_sent) {return false;}
    d->last_sent = d->candidate;
    *out = (Command_t)d->candidate;
    return true;
}
