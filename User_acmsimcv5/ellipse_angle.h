#ifndef YZK_ELLIPSE_ANGLE_H
#define YZK_ELLIPSE_ANGLE_H

#include "typedef.h"

enum YZK_EllipseStatus {
    YZK_ELLIPSE_DISABLED = 0,
    YZK_ELLIPSE_OK = 1,
    YZK_ELLIPSE_NEEDS_CALIBRATION = 2,
    YZK_ELLIPSE_BAD_CONFIG = 3,
    YZK_ELLIPSE_VOLTAGE_RANGE = 4,
    YZK_ELLIPSE_RADIUS_RANGE = 5,
    YZK_ELLIPSE_MODEL_MISMATCH = 6,
    YZK_ELLIPSE_CENTER_RANGE = 7,
    YZK_ELLIPSE_FIT_FAILED = 8
};
#define YZK_ELLIPSE_STATUS_COUNT 9

/* Result of the rotation-sweep calibration (sweep_result). */
enum YZK_EllipseSweepResult {
    YZK_SWEEP_NONE = 0,          /* never run */
    YZK_SWEEP_RUNNING = 1,       /* collecting extremes */
    YZK_SWEEP_OK = 2,            /* applied: v_long_v/v_short_v updated, calibrated = 1 */
    YZK_SWEEP_TOO_FEW_SAMPLES = 3,
    YZK_SWEEP_SPAN_RANGE = 4,    /* some channel's swing is far from the expected value */
    YZK_SWEEP_SPAN_MISMATCH = 5, /* channels disagree: rotation probably < 180 deg */
    YZK_SWEEP_BAD_VOLTAGE = 6,   /* voltage out of range / non-finite during the sweep */
    YZK_SWEEP_NOT_COVERED = 7,   /* fewer than sweep_min_extremes peaks/valleys on some slot: rotate further */
    YZK_SWEEP_INCONSISTENT = 8,  /* peaks (or valleys) of one slot disagree: rotation reversed, or rotor
                                  * moved / far off-center during the sweep (see sweep_spread_v) */
    YZK_SWEEP_TOO_FAST = 9       /* a peak and the next valley came closer than sweep_min_extreme_gap
                                  * samples: the 50 Hz sweep filter would flatten the peaks. Turn slower. */
};

#define YZK_ELLIPSE_CAPTURE_SLOTS 4

typedef struct {
    volatile BOOL ready;
    REAL reference_axis_deg; /* User-entered pose label; may be approximate and is never a fit target. */
    Uint16 adc_raw[4];
    REAL voltage_v[4];
    REAL v_long_v[4];
    REAL v_short_v[4];
    REAL radius_mm[4];
    REAL center_radius_mm[4];
    REAL candidate_center_mm[2];
    REAL candidate_axis_deg; /* Latest fitted angle before center/model acceptance checks. */
    BOOL candidate_available;
    REAL model_error;
    REAL accepted_axis_deg; /* Last accepted angle; check valid before treating it as current. */
    REAL semi_major_mm;
    REAL semi_minor_mm;
    REAL max_center_offset_mm;
    unsigned int fit_iterations;
    BOOL valid;
    enum YZK_EllipseStatus status;
} YZK_EllipseCapture;

/* Slots 0..3 are the probes nominally at 0, 45, 180, 225 deg (CCW from +x). They read
 * ADC channels 4, 5, 7, 6 (mapping table yzk_ellipse_adc_channel[] in simuser_yzk.c).
 * The real beam directions are probe_deg[] (editable; default = 2026-12-01 board fit).
 * Every beam passes through a fixed origin = the rotor's rotation axis during the
 * calibration sweep. The ellipse center may move away from it at run time.
 *
 * Calibration model (per slot, linear sensor):
 *   radius_mm = b + (a - b) * (V - v_short_v) / (v_long_v - v_short_v)
 * v_long_v  = voltage when the long axis faces the probe  (ray coordinate = a)
 * v_short_v = voltage when the short axis faces the probe (ray coordinate = b)
 * This absorbs probe mounting distance, sensor gain, offset and polarity.
 */
typedef struct {
    REAL voltage_min_v[4];  /* Valid ADC voltage window (out-of-window samples are rejected). */
    REAL voltage_max_v[4];
    REAL v_long_v[4];       /* Calibration: voltage at ray coordinate a. */
    REAL v_short_v[4];      /* Calibration: voltage at ray coordinate b. */
    REAL distance_sign[4];  /* -1: voltage rises as the surface gets closer (default). +1: opposite. */
    REAL radius_tolerance_mm;
    REAL max_model_error;
    REAL max_center_offset_mm; /* Bound for the fitted center, in mm. */
    /* Beam direction of each slot, deg CCW from +x. Slot 0 defines mechanical zero.
     * Default {0, 55.97, 184.18, 236.89} from the 2026-12-01 16-pose fit; nominal design
     * {0, 45, 180, 225}. May be edited live; cos/sin are recomputed on change.
     * The sweep calibration (v_long_v/v_short_v) does not depend on these angles. */
    REAL probe_deg[4];
    REAL probe_deg_used[4];   /* Internal: angles behind probe_dx/dy. */
    REAL probe_dx[4];         /* Internal: cos(probe_deg). */
    REAL probe_dy[4];         /* Internal: sin(probe_deg). */

    /* ---- Rotation-sweep calibration ----
     * 1) sweep_start = 1  2) rotate the rotor slowly by >= 1 full turn
     * 3) sweep_finish = 1 -> sweep_result. Only YZK_SWEEP_OK changes the calibration.
     */
    volatile BOOL sweep_start;
    volatile BOOL sweep_finish;
    volatile BOOL sweep_abort;
    BOOL sweep_active;
    enum YZK_EllipseSweepResult sweep_result;
    REAL sweep_filter_alpha;     /* 1st-order LPF per channel during the sweep, default 0.03 (~50 Hz @10 kHz). */
    REAL sweep_span_nominal_v;   /* Expected |v_long - v_short|, default (a-b)/6 mm/V = 1.333 V. */
    REAL sweep_span_tolerance;   /* Allowed relative deviation from nominal, default 0.35. */
    REAL sweep_span_match;       /* Required min/max span ratio between channels, default 0.80. */
    REAL sweep_turn_margin;      /* Peak-detector hysteresis as a fraction of the nominal span, default 0.2.
                                  * A peak/valley counts only after the signal rose to it AND fell
                                  * away from it by this margin (a real turning point). */
    unsigned int sweep_coverage_mask; /* Diagnostic: bit i = slot i has a peak, bit 4+i = has a valley. */
    int  sweep_dir[4];           /* Peak detector state: 0 unknown, +1 rising, -1 falling. */
    REAL sweep_local_v[4];       /* Running local extreme of the current rise/fall. */
    REAL sweep_sum_max_v[4];     /* Sum / count of confirmed peaks (long axis facing the probe). */
    REAL sweep_sum_min_v[4];     /* Sum / count of confirmed valleys (short axis facing the probe). */
    unsigned int sweep_n_max[4];
    unsigned int sweep_n_min[4];
    REAL sweep_peak_hi_v[4], sweep_peak_lo_v[4];     /* Range of confirmed peaks. */
    REAL sweep_valley_hi_v[4], sweep_valley_lo_v[4]; /* Range of confirmed valleys. */
    unsigned int sweep_min_extremes; /* Required peaks and valleys per slot, default 2 (about 1.5 turns). */
    REAL sweep_spread_max;       /* Allowed peak-to-peak spread as a fraction of the nominal span, default 0.15. */
    REAL sweep_spread_v[4];      /* Diagnostic: larger of the peak and valley spreads, V. */
    unsigned long sweep_min_extreme_gap; /* Min samples between a peak and the next valley (90 deg mech),
                                          * default 1000 = 0.1 s @10 kHz, i.e. <= 2.5 rev/s. */
    unsigned long sweep_last_extreme[4];
    unsigned long sweep_min_gap_seen;    /* Diagnostic: shortest peak-valley gap, samples. */
    unsigned long sweep_min_samples; /* Default 20000 (2 s @10 kHz). */
    unsigned long sweep_samples;
    REAL sweep_filt_v[4];
    REAL sweep_vmax_v[4];
    REAL sweep_vmin_v[4];
    REAL sweep_span_v[4];        /* Diagnostic: vmax - vmin of the last finished sweep. */

    REAL voltage_v[4]; /* Inputs; preserved even if the measurement is invalid. */
    REAL radius_mm[4]; /* Ray coordinate from the fixed origin. */
    REAL center_radius_mm[4]; /* Distance from the fitted ellipse center to each point. */
    REAL center_mm[2]; /* Fitted current center; x/y positive follow stator coordinates. */
    REAL candidate_center_mm[2]; /* Latest fit, including samples rejected by center/radius checks. */
    volatile REAL candidate_axis_deg; /* Diagnostic angle [0,180); may fail acceptance checks. */
    BOOL candidate_available; /* The current sample produced a finite candidate pose. */
    unsigned int fit_iterations;
    REAL cos2_raw; /* Fitted cos(2*theta); legacy field name. */
    REAL sin2_raw; /* Fitted sin(2*theta); legacy field name. */
    REAL phase_norm; /* Norm of the fitted unit phase vector, approximately 1. */
    REAL model_error;
    REAL theta_base_rad;
    /* Mechanical angle kept in (-pi, pi]. Whole turns removed by normalization are
     * counted in theta_turns, so the continuous angle is theta_mech_rad + 2*pi*theta_turns.
     */
    REAL theta_mech_rad;
    long theta_turns;
    volatile REAL axis_deg; /* Long-axis line orientation CCW from +x: [0,180). */

    BOOL calibrated;
    BOOL valid;
    BOOL initialized;
    unsigned int invalid_mask; /* Bit 0..3 corresponds to slot 0..3. */
    /* Diagnostic: number of updates ending in each status (index = status value).
     * Write status_count_reset = 1 to clear. Reliable even when the debugger's
     * watch refresh is far slower than the 10 kHz interrupt. */
    unsigned long status_count[YZK_ELLIPSE_STATUS_COUNT];
    volatile BOOL status_count_reset;
    enum YZK_EllipseStatus status;
    volatile BOOL capture_request; /* Set TRUE once after choosing slot and reference angle. */
    unsigned int capture_slot;
    REAL capture_reference_axis_deg; /* Pose label only; not used for calibration or estimation. */
    unsigned int capture_error; /* 0=success, 1=slot out of range, 2=invalid reference angle. */
    YZK_EllipseCapture captures[YZK_ELLIPSE_CAPTURE_SLOTS];
} YZK_EllipseAngle;

/* Constant-time wrap of a finite angle to [-pi, pi). Non-finite input or
 * |x| > 1e6 returns 0 so a bad value can never stall the interrupt.
 */
REAL YZK_EllipseWrapPi(REAL x);
void YZK_EllipseInit(YZK_EllipseAngle *e);
/* Call once per interrupt after voltage_v[] is loaded, independent of whether
 * angle estimation is enabled. Handles sweep_start / sweep_finish / sweep_abort.
 */
void YZK_EllipseSweepUpdate(YZK_EllipseAngle *e, REAL semi_major_mm, REAL semi_minor_mm);
BOOL YZK_EllipseUpdate(YZK_EllipseAngle *e, REAL semi_major_mm, REAL semi_minor_mm);
void YZK_EllipseCaptureSample(YZK_EllipseAngle *e, const REAL adc_raw[4],
                            REAL semi_major_mm, REAL semi_minor_mm);

#endif
