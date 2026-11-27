/**
 * @file    gesture_logic.h
 * @brief   Pure gesture processing for the glove: accelerometer -> tilt angles
 *          -> bias removal -> EWMA -> command class -> 2-reading debounce.
 *
 * No HAL, no RTOS: everything here is unit-tested on a PC (tests/host).
 * How the tasks will use it (milestone 4):
 *
 *   Sensor_Task, every 20 ms:
 *     MPU6050_ReadAccel(&raw)                      I2C error -> skip (no data)
 *     Gesture_TiltFromAccel(&raw, &tilt)           false -> skip (no data)
 *     while calibrating: BiasCal_Add(&cal, tilt)   3 s (150 samples), hand level
 *     tilt = Gesture_RemoveBias(tilt, bias)
 *     tilt = TiltFilter_Update(&filter, tilt)      EWMA, a = 0.3
 *     angles = Gesture_ToCdeg(tilt)  -> angleQueue
 *
 *   Gesture_Task, per reading:
 *     cmd = Gesture_Classify(angles)
 *     if (Debounce_Update(&deb, cmd, &out)) -> cmdQueue
 *
 * Axes: the MPU6050 lies flat on the back of the hand with X towards the
 * fingers, or with Y along the fingers when GESTURE_SWAP_AXES is 1 (the
 * real glove). Pitch > 0 = fingers down (FORWARD), roll > 0 = tilted to the
 * right (RIGHT). GESTURE_PITCH_SIGN / GESTURE_ROLL_SIGN flip them if needed.
 */
#ifndef GESTURE_LOGIC_H
#define GESTURE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

/** Raw accelerometer counts (MPU6050 registers 0x3B-0x40, +/-2 g = 16384 per g). */
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} AccelRaw_t;

/** Tilt angles in degrees (float; used inside Sensor_Task only). */
typedef struct {
    float pitch_deg;
    float roll_deg;
} Tilt_t;

/** angleQueue item: tilt in centi-degrees (4 bytes, spec 4.4). */
typedef struct {
    int16_t pitch_cdeg;
    int16_t roll_cdeg;
} Angles_t;

/** EWMA filter state. */
typedef struct {
    Tilt_t s;          /* last filtered value S_prev     */
    bool   primed;     /* false until the first sample   */
} TiltFilter_t;

/** Start-up bias calibration state (average of N level-hand samples).
 *  Both angles are averaged as unit vectors (sum of sin and cos), so readings
 *  that straddle +/-180 deg (sensor mounted upside down) average correctly. */
typedef struct {
    float    sum_pitch_sin;
    float    sum_pitch_cos;
    float    sum_roll_sin;
    float    sum_roll_cos;
    uint16_t count;
} BiasCal_t;

/** 2-consecutive-readings debounce state. */
typedef struct {
    uint8_t candidate;   /* class seen in the latest readings      */
    uint8_t count;       /* how many readings in a row it was seen */
    uint8_t last_sent;   /* last command posted to cmdQueue        */
} Debounce_t;

/* ---- Angles --------------------------------------------------------------- */

/**
 * Pitch and roll from one accelerometer sample (atan2f):
 *   pitch = atan2(-x, sqrt(y^2 + z^2)),  roll = atan2(y, z), in degrees,
 * then multiplied by GESTURE_PITCH_SIGN / GESTURE_ROLL_SIGN.
 * Returns false (no data) if the sample is all zeros, which a working sensor
 * never gives because gravity is always there.
 */
bool Gesture_TiltFromAccel(const AccelRaw_t *raw, Tilt_t *out);

/** tilt - bias, axis by axis, each wrapped back into (-180, +180]. */
Tilt_t Gesture_RemoveBias(Tilt_t tilt, Tilt_t bias);

/** Wrap an angle into (-180, +180] deg (used after bias removal). */
float Gesture_Wrap180(float deg);

/** Degrees -> centi-degrees, rounded and clamped to the int16_t range. */
Angles_t Gesture_ToCdeg(Tilt_t tilt);

/* ---- EWMA filter (Lec 4) -------------------------------------------------- */

/** Forget the history; the next sample is taken as it is. */
void TiltFilter_Reset(TiltFilter_t *f);

/** S = a*Y + (1 - a)*S_prev with a = GESTURE_EWMA_ALPHA; returns S. */
Tilt_t TiltFilter_Update(TiltFilter_t *f, Tilt_t y);

/* ---- Bias calibration (Lec 4, gain/bias) ---------------------------------- */

void BiasCal_Reset(BiasCal_t *cal);

/**
 * Add one level-hand sample. Returns true once GESTURE_CAL_SAMPLES samples
 * have been collected; further samples are ignored.
 */
bool BiasCal_Add(BiasCal_t *cal, Tilt_t sample);

/** True once enough samples were collected. */
bool BiasCal_Done(const BiasCal_t *cal);

/** Average of the samples so far (0, 0 if none); roll is a circular mean. */
Tilt_t BiasCal_Bias(const BiasCal_t *cal);

/* ---- Classification (spec 4.7) -------------------------------------------- */

/**
 *  - |pitch| and |roll| both inside GESTURE_DEADZONE_CDEG     -> STOP
 *  - an axis counts as "tilted" at or beyond GESTURE_THRESHOLD_CDEG
 *  - one axis tilted -> that axis decides
 *  - both tilted     -> the larger tilt wins (equal: pitch wins)
 *  - neither tilted  -> STOP
 *  pitch > 0 FORWARD, pitch < 0 BACKWARD, roll > 0 RIGHT, roll < 0 LEFT.
 *  No hysteresis (DECISIONS.md OQ-4 open).
 */
Command_t Gesture_Classify(Angles_t angles);

/* ---- Debounce (D-010) ----------------------------------------------------- */

/** Start with last_sent = CMD_STOP (the robot is stopped at power-up). */
void Debounce_Reset(Debounce_t *d);

/**
 * Feed one classified reading. Returns true (and writes *out) only when the
 * class has been the same for GESTURE_DEBOUNCE_COUNT readings in a row and
 * differs from the last command posted. The caller then posts *out.
 */
bool Debounce_Update(Debounce_t *d, Command_t cmd, Command_t *out);

#endif /* GESTURE_LOGIC_H */
