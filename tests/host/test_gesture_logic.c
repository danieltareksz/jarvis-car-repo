/**
 * Host unit tests for jarvis-glove/Core/Src/gesture_logic.c:
 * tilt angles, bias calibration, EWMA filter, classification and debounce.
 * Run on a PC (not the STM32):   sh tests/host/run_tests.sh
 */
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include "app_config.h"
#include "protocol.h"
#include "gesture_logic.h"

static int g_fail = 0, g_pass = 0;

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

#define ONE_G       16384.0f            /* +/-2 g range: counts per g */
#define DEG_TO_RAD  (3.14159265f / 180.0f)

static int near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

/* Accelerometer sample a level-mounted sensor would give at this pitch/roll. */
static AccelRaw_t accel_for(float pitch_deg, float roll_deg)
{
    float p = pitch_deg * DEG_TO_RAD, r = roll_deg * DEG_TO_RAD;
#if GESTURE_SWAP_AXES
    /* sensor turned 90 deg: Y along the fingers, X across the hand; the axis
     * signs model the real glove (GESTURE_*_SIGN) */
    AccelRaw_t a = {
        .x = (int16_t)lrintf(GESTURE_ROLL_SIGN * ONE_G * sinf(r)),
        .y = (int16_t)lrintf(GESTURE_PITCH_SIGN * ONE_G * cosf(r) * sinf(p)),
        .z = (int16_t)lrintf(ONE_G * cosf(r) * cosf(p))
    };
    return a;
#else
    AccelRaw_t a = {
        .x = (int16_t)lrintf(-ONE_G * sinf(p)),
        .y = (int16_t)lrintf(ONE_G * cosf(p) * sinf(r)),
        .z = (int16_t)lrintf(ONE_G * cosf(p) * cosf(r))
    };
    return a;
#endif
}

static Angles_t cdeg(int16_t pitch, int16_t roll)
{
    Angles_t a = { .pitch_cdeg = pitch, .roll_cdeg = roll };
    return a;
}

static void test_config_values(void)
{
    CHECK(GESTURE_EWMA_ALPHA > 0.0f && GESTURE_EWMA_ALPHA <= 1.0f);
    CHECK(near(GESTURE_EWMA_ALPHA, 0.3f, 1e-6f));
    CHECK(GESTURE_DEADZONE_CDEG == 1500 && GESTURE_THRESHOLD_CDEG == 2500);
    CHECK(GESTURE_CAL_SAMPLES == 150U && GESTURE_DEBOUNCE_COUNT == 2U);
    CHECK(sizeof(Angles_t) == 4U);          /* angleQueue item size in CubeMX */
}

static void test_tilt_from_accel(void)
{
    Tilt_t t;
    AccelRaw_t level = { 0, 0, 16384 };
    CHECK(Gesture_TiltFromAccel(&level, &t) && near(t.pitch_deg, 0.0f, 0.01f) && near(t.roll_deg, 0.0f, 0.01f));

    const float cases[][2] = { {30.0f, 0.0f}, {-30.0f, 0.0f}, {0.0f, 40.0f}, {0.0f, -40.0f},
                               {20.0f, -10.0f}, {-60.0f, 25.0f}, {10.0f, 70.0f} };
    for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
        AccelRaw_t a = accel_for(cases[i][0], cases[i][1]);
        CHECK(Gesture_TiltFromAccel(&a, &t));
        CHECK(near(t.pitch_deg, cases[i][0], 0.1f));
        CHECK(near(t.roll_deg, cases[i][1], 0.1f));
    }
#if GESTURE_SWAP_AXES
    /* real glove (sensor turned 90 deg, both signs -1): fingers down = +pitch
     * (y negative), right side down = +roll (x negative) */
    AccelRaw_t fwd = { 0, (int16_t)(GESTURE_PITCH_SIGN * 8000), 14000 };
    CHECK(Gesture_TiltFromAccel(&fwd, &t) && t.pitch_deg > 0.0f && near(t.roll_deg, 0.0f, 0.01f));
    AccelRaw_t right = { (int16_t)(GESTURE_ROLL_SIGN * 8000), 0, 14000 };
    CHECK(Gesture_TiltFromAccel(&right, &t) && t.roll_deg > 0.0f && near(t.pitch_deg, 0.0f, 0.01f));
    AccelRaw_t big = { 0, (int16_t)(GESTURE_PITCH_SIGN * 1000), 1732 };
    AccelRaw_t small = { 0, (int16_t)(GESTURE_PITCH_SIGN * 100), 173 };
#else
    /* fingers down = +pitch (x negative), right side down = +roll (y positive) */
    AccelRaw_t fwd = { -8000, 0, 14000 };
    CHECK(Gesture_TiltFromAccel(&fwd, &t) && t.pitch_deg > 0.0f);
    AccelRaw_t right = { 0, 8000, 14000 };
    CHECK(Gesture_TiltFromAccel(&right, &t) && t.roll_deg > 0.0f);
    AccelRaw_t big = { -1000, 0, 1732 }, small = { -100, 0, 173 };
#endif

    /* scale does not matter (gain cancels in atan2) */
    Tilt_t tb, ts;
    CHECK(Gesture_TiltFromAccel(&big, &tb) && Gesture_TiltFromAccel(&small, &ts));
    CHECK(near(tb.pitch_deg, ts.pitch_deg, 0.1f) && near(tb.pitch_deg, 30.0f, 0.1f));

    /* no data */
    AccelRaw_t zero = { 0, 0, 0 };
    CHECK(!Gesture_TiltFromAccel(&zero, &t));
    CHECK(!Gesture_TiltFromAccel(NULL, &t));
    CHECK(!Gesture_TiltFromAccel(&level, NULL));

    /* extremes do not overflow */
    AccelRaw_t ext = { INT16_MIN, INT16_MIN, INT16_MIN };
    CHECK(Gesture_TiltFromAccel(&ext, &t) && isfinite(t.pitch_deg) && isfinite(t.roll_deg));
}

static void test_cdeg_and_bias(void)
{
    Tilt_t t = { 25.004f, -14.996f };
    Angles_t a = Gesture_ToCdeg(t);
    CHECK(a.pitch_cdeg == 2500 && a.roll_cdeg == -1500);
    Tilt_t big = { 400.0f, -400.0f };          /* clamped, not wrapped */
    a = Gesture_ToCdeg(big);
    CHECK(a.pitch_cdeg == INT16_MAX && a.roll_cdeg == INT16_MIN);

    Tilt_t bias = { 3.0f, -2.0f };
    Tilt_t r = Gesture_RemoveBias(t, bias);
    CHECK(near(r.pitch_deg, 22.004f, 1e-3f) && near(r.roll_deg, -12.996f, 1e-3f));
}

/* Sensor mounted upside down: level roll reads ~+/-180 and flips sign with
 * noise. The bias must average to ~180 (not ~0) and small tilts must stay small
 * after bias removal instead of jumping by 360 deg (the -327.68 deg bug). */
static void test_roll_wraparound(void)
{
    CHECK(near(Gesture_Wrap180(190.0f), -170.0f, 1e-4f));
    CHECK(near(Gesture_Wrap180(-190.0f), 170.0f, 1e-4f));
    CHECK(near(Gesture_Wrap180(-358.0f), 2.0f, 1e-4f));
    CHECK(near(Gesture_Wrap180(180.0f), 180.0f, 1e-4f));
    CHECK(near(Gesture_Wrap180(-180.0f), 180.0f, 1e-4f));
    CHECK(near(Gesture_Wrap180(12.5f), 12.5f, 1e-4f));

    BiasCal_t cal;
    BiasCal_Reset(&cal);
    for (uint16_t i = 0U; i < GESTURE_CAL_SAMPLES; i++) {
        Tilt_t s = { 3.0f, ((i % 2U) == 0U) ? 179.0f : -179.0f };
        (void)BiasCal_Add(&cal, s);
    }
    Tilt_t b = BiasCal_Bias(&cal);
    CHECK(near(fabsf(b.roll_deg), 180.0f, 0.01f));   /* a plain mean would give 0 */
    CHECK(near(b.pitch_deg, 3.0f, 1e-3f));

    /* level: raw roll flips between +179 and -179 -> about +/-1 after bias */
    Tilt_t lvl_a = { 3.0f, 179.0f }, lvl_b = { 3.0f, -179.0f };
    Tilt_t ra = Gesture_RemoveBias(lvl_a, b), rb = Gesture_RemoveBias(lvl_b, b);
    CHECK(fabsf(ra.roll_deg) < 1.5f && fabsf(rb.roll_deg) < 1.5f);
    CHECK(Gesture_Classify(Gesture_ToCdeg(ra)) == CMD_STOP);
    CHECK(Gesture_Classify(Gesture_ToCdeg(rb)) == CMD_STOP);

    /* 40 deg tilt each way: raw -140 / +140 -> +40 / -40, never saturated */
    Tilt_t r1 = Gesture_RemoveBias((Tilt_t){ 3.0f, -140.0f }, b);
    Tilt_t r2 = Gesture_RemoveBias((Tilt_t){ 3.0f, 140.0f }, b);
    CHECK(near(fabsf(r1.roll_deg), 40.0f, 0.1f) && near(fabsf(r2.roll_deg), 40.0f, 0.1f));
    CHECK((r1.roll_deg > 0.0f) != (r2.roll_deg > 0.0f));
    Angles_t a1 = Gesture_ToCdeg(r1);
    CHECK(a1.roll_cdeg > -5000 && a1.roll_cdeg < 5000);

    /* pitch wraps too (with the axes swapped it comes from the +/-180 atan2) */
    BiasCal_Reset(&cal);
    for (uint16_t i = 0U; i < GESTURE_CAL_SAMPLES; i++) {
        Tilt_t s = { ((i % 2U) == 0U) ? 179.0f : -179.0f, 0.0f };
        (void)BiasCal_Add(&cal, s);
    }
    Tilt_t bp = BiasCal_Bias(&cal);
    CHECK(near(fabsf(bp.pitch_deg), 180.0f, 0.01f));
    Tilt_t fp = Gesture_RemoveBias((Tilt_t){ -140.0f, 0.0f }, bp);
    CHECK(near(fabsf(fp.pitch_deg), 40.0f, 0.1f));

    /* back tilt with the upside-down sensor: pitch must win, not a wrapped roll */
    Tilt_t back = Gesture_RemoveBias((Tilt_t){ -35.0f, -178.0f }, b);
    CHECK(Gesture_Classify(Gesture_ToCdeg(back)) == CMD_BACKWARD);
}

static void test_calibration_time(void)
{
    CHECK(GESTURE_CAL_SAMPLES * SENSOR_PERIOD_MS == 3000U);   /* 3 s at 20 ms */
}

static void test_bias_calibration(void)
{
    BiasCal_t cal;
    BiasCal_Reset(&cal);
    CHECK(!BiasCal_Done(&cal));
    Tilt_t b = BiasCal_Bias(&cal);
    CHECK(b.pitch_deg == 0.0f && b.roll_deg == 0.0f);   /* no samples: no bias */

    bool done = false;
    for (uint16_t i = 0U; i < GESTURE_CAL_SAMPLES; i++) {
        /* hand "level" but sensor mounted 4 deg nose-down, 2 deg left, with noise */
        float noise = ((i % 2U) == 0U) ? 0.5f : -0.5f;
        Tilt_t s = { 4.0f + noise, -2.0f - noise };
        done = BiasCal_Add(&cal, s);
        CHECK(done == (i + 1U == GESTURE_CAL_SAMPLES));
    }
    CHECK(done && BiasCal_Done(&cal));
    b = BiasCal_Bias(&cal);
    CHECK(near(b.pitch_deg, 4.0f, 1e-3f) && near(b.roll_deg, -2.0f, 1e-3f));

    Tilt_t extra = { 90.0f, 90.0f };          /* ignored once done */
    CHECK(BiasCal_Add(&cal, extra));
    b = BiasCal_Bias(&cal);
    CHECK(near(b.pitch_deg, 4.0f, 1e-3f) && cal.count == GESTURE_CAL_SAMPLES);

    /* after bias removal the level hand reads ~0 and classifies as STOP */
    Tilt_t level = { 4.0f, -2.0f };
    CHECK(Gesture_Classify(Gesture_ToCdeg(Gesture_RemoveBias(level, b))) == CMD_STOP);
}

static void test_ewma(void)
{
    TiltFilter_t f;
    TiltFilter_Reset(&f);
    Tilt_t y0 = { 10.0f, -10.0f };
    Tilt_t s = TiltFilter_Update(&f, y0);      /* first sample taken as is */
    CHECK(near(s.pitch_deg, 10.0f, 1e-5f) && near(s.roll_deg, -10.0f, 1e-5f));

    Tilt_t y1 = { 20.0f, 0.0f };
    s = TiltFilter_Update(&f, y1);             /* 0.3*20 + 0.7*10 = 13; 0.3*0 + 0.7*-10 = -7 */
    CHECK(near(s.pitch_deg, 13.0f, 1e-4f) && near(s.roll_deg, -7.0f, 1e-4f));
    s = TiltFilter_Update(&f, y1);             /* 0.3*20 + 0.7*13 = 15.1 */
    CHECK(near(s.pitch_deg, 15.1f, 1e-4f));

    for (int i = 0; i < 60; i++) {             /* converges to a constant input */
        s = TiltFilter_Update(&f, y1);
    }
    CHECK(near(s.pitch_deg, 20.0f, 1e-3f) && near(s.roll_deg, 0.0f, 1e-3f));

    /* a single spike is damped to 30 % */
    TiltFilter_Reset(&f);
    Tilt_t zero = { 0.0f, 0.0f }, spike = { 50.0f, 0.0f };
    (void)TiltFilter_Update(&f, zero);
    s = TiltFilter_Update(&f, spike);
    CHECK(near(s.pitch_deg, 15.0f, 1e-4f));
    CHECK(Gesture_Classify(Gesture_ToCdeg(s)) == CMD_STOP);   /* 15 deg < 25 deg threshold */

    TiltFilter_Reset(&f);                      /* reset re-primes */
    s = TiltFilter_Update(&f, spike);
    CHECK(near(s.pitch_deg, 50.0f, 1e-5f));
}

static void test_classify_basic(void)
{
    CHECK(Gesture_Classify(cdeg(0, 0)) == CMD_STOP);
    CHECK(Gesture_Classify(cdeg(1499, -1499)) == CMD_STOP);     /* inside dead zone */
    CHECK(Gesture_Classify(cdeg(2500, 0)) == CMD_FORWARD);      /* at threshold */
    CHECK(Gesture_Classify(cdeg(-2500, 0)) == CMD_BACKWARD);
    CHECK(Gesture_Classify(cdeg(0, 2500)) == CMD_RIGHT);
    CHECK(Gesture_Classify(cdeg(0, -2500)) == CMD_LEFT);
    CHECK(Gesture_Classify(cdeg(6000, 500)) == CMD_FORWARD);
    CHECK(Gesture_Classify(cdeg(-300, -7000)) == CMD_LEFT);
}

static void test_classify_band_is_stop_without_hysteresis(void)
{
    /* Between the dead zone (15) and the threshold (25): STOP, whatever came
     * before (no hysteresis, OQ-4 open). */
    CHECK(Gesture_Classify(cdeg(2499, 0)) == CMD_STOP);
    CHECK(Gesture_Classify(cdeg(1500, 0)) == CMD_STOP);
    CHECK(Gesture_Classify(cdeg(0, -2000)) == CMD_STOP);
    CHECK(Gesture_Classify(cdeg(2000, 2000)) == CMD_STOP);
    /* one axis in the band, the other beyond the threshold: the tilted one wins */
    CHECK(Gesture_Classify(cdeg(2000, 3000)) == CMD_RIGHT);
    CHECK(Gesture_Classify(cdeg(-3000, 2400)) == CMD_BACKWARD);
}

static void test_classify_larger_tilt_wins(void)
{
    CHECK(Gesture_Classify(cdeg(3000, 4000)) == CMD_RIGHT);
    CHECK(Gesture_Classify(cdeg(4000, 3000)) == CMD_FORWARD);
    CHECK(Gesture_Classify(cdeg(-4000, -3000)) == CMD_BACKWARD);
    CHECK(Gesture_Classify(cdeg(-3000, -4000)) == CMD_LEFT);
    CHECK(Gesture_Classify(cdeg(3500, -3500)) == CMD_FORWARD);   /* tie: pitch wins */
    CHECK(Gesture_Classify(cdeg(INT16_MIN, INT16_MAX)) == CMD_BACKWARD); /* |-32768| > 32767 */
    CHECK(Gesture_Classify(cdeg(INT16_MAX, INT16_MIN)) == CMD_LEFT);
}

static void test_debounce(void)
{
    Debounce_t d;
    Command_t out = CMD_COUNT;
    Debounce_Reset(&d);

    /* STOP at start is not posted: the robot already starts stopped */
    CHECK(!Debounce_Update(&d, CMD_STOP, &out));
    CHECK(!Debounce_Update(&d, CMD_STOP, &out));

    /* one FORWARD reading is not enough, two in a row are */
    CHECK(!Debounce_Update(&d, CMD_FORWARD, &out));
    CHECK(Debounce_Update(&d, CMD_FORWARD, &out) && out == CMD_FORWARD);
    /* holding it does not re-post (the heartbeat repeats it instead) */
    CHECK(!Debounce_Update(&d, CMD_FORWARD, &out));
    CHECK(!Debounce_Update(&d, CMD_FORWARD, &out));

    /* a single glitch is filtered out */
    CHECK(!Debounce_Update(&d, CMD_LEFT, &out));
    CHECK(!Debounce_Update(&d, CMD_FORWARD, &out));
    CHECK(!Debounce_Update(&d, CMD_FORWARD, &out));

    /* alternating classes never post */
    CHECK(!Debounce_Update(&d, CMD_LEFT, &out));
    CHECK(!Debounce_Update(&d, CMD_RIGHT, &out));
    CHECK(!Debounce_Update(&d, CMD_LEFT, &out));

    /* back to STOP needs two readings too */
    CHECK(!Debounce_Update(&d, CMD_STOP, &out));
    CHECK(Debounce_Update(&d, CMD_STOP, &out) && out == CMD_STOP);

    /* A -> B -> A: each change is posted */
    CHECK(!Debounce_Update(&d, CMD_RIGHT, &out));
    CHECK(Debounce_Update(&d, CMD_RIGHT, &out) && out == CMD_RIGHT);
    CHECK(!Debounce_Update(&d, CMD_BACKWARD, &out));
    CHECK(Debounce_Update(&d, CMD_BACKWARD, &out) && out == CMD_BACKWARD);

    /* long hold does not overflow the counter */
    int reposted = 0;
    for (int i = 0; i < 1000; i++) {
        reposted += Debounce_Update(&d, CMD_BACKWARD, &out) ? 1 : 0;
    }
    CHECK(reposted == 0 && d.count == GESTURE_DEBOUNCE_COUNT);

    /* invalid input is ignored */
    CHECK(!Debounce_Update(&d, CMD_COUNT, &out));
    CHECK(!Debounce_Update(NULL, CMD_STOP, &out));
    CHECK(!Debounce_Update(&d, CMD_STOP, NULL));
}

static void test_full_chain(void)
{
    /* level for calibration, then tilt fingers down 35 deg: FORWARD after the
     * EWMA rises past 25 deg and two readings agree */
    BiasCal_t cal; TiltFilter_t f; Debounce_t d; Command_t out = CMD_COUNT;
    BiasCal_Reset(&cal); TiltFilter_Reset(&f); Debounce_Reset(&d);
    Tilt_t t;
    AccelRaw_t lvl = accel_for(3.0f, 1.0f);    /* sensor mounted slightly off level */
    while (!BiasCal_Done(&cal)) {
        CHECK(Gesture_TiltFromAccel(&lvl, &t));
        (void)BiasCal_Add(&cal, t);
    }
    Tilt_t bias = BiasCal_Bias(&cal);

    AccelRaw_t fwd = accel_for(38.0f, 1.0f);   /* 35 deg after bias removal */
    int posted_at = -1;
    for (int i = 0; i < 20 && posted_at < 0; i++) {
        CHECK(Gesture_TiltFromAccel(&fwd, &t));
        Angles_t a = Gesture_ToCdeg(TiltFilter_Update(&f, Gesture_RemoveBias(t, bias)));
        if (Debounce_Update(&d, Gesture_Classify(a), &out)) {
            posted_at = i;
        }
    }
    CHECK(posted_at >= 1 && out == CMD_FORWARD);
    /* first reading is taken as is (35 deg), the second agrees: posted on reading 2 */
    CHECK(posted_at == 1);
}

int main(void)
{
    test_config_values();
    test_tilt_from_accel();
    test_cdeg_and_bias();
    test_bias_calibration();
    test_roll_wraparound();
    test_calibration_time();
    test_ewma();
    test_classify_basic();
    test_classify_band_is_stop_without_hysteresis();
    test_classify_larger_tilt_wins();
    test_debounce();
    test_full_chain();
    printf("glove gesture: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
