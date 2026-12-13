#include "ellipse_angle.h"
#include <math.h>
#include <float.h>
#include <string.h>

static BOOL ellipse_finite(REAL x)
{
    return x >= -FLT_MAX && x <= FLT_MAX;
}

REAL YZK_EllipseWrapPi(REAL x)
{
    if (!ellipse_finite(x) || fabs(x) > 1.0e6) return 0.0;
    x -= (2.0 * M_PI) * floor((x + M_PI) / (2.0 * M_PI));
    if (x >= M_PI)  x -= 2.0 * M_PI; /* rounding guards */
    if (x < -M_PI)  x += 2.0 * M_PI;
    return x;
}

/* Fold theta_mech_rad into (-pi, pi] in constant time and carry the removed
 * whole turns. Only finite angles reach this function.
 */
static void ellipse_normalize_mech(YZK_EllipseAngle *e)
{
    REAL x = e->theta_mech_rad;
    REAL n;
    if (x > -M_PI && x <= M_PI) return;
    /* Normal updates stay within a few half turns; anything far outside can only
     * come from a debugger edit, where float resolution is already meaningless.
     */
    if (!ellipse_finite(x) || fabs(x) > 1.0e6) { e->theta_mech_rad = 0.0; e->theta_turns = 0; return; }
    n = floor((x + M_PI) / (2.0 * M_PI));
    x -= n * (2.0 * M_PI);
    e->theta_turns += (long)n;
    /* Guard the boundaries against rounding in the subtraction above. */
    if (x <= -M_PI) { x += 2.0 * M_PI; e->theta_turns -= 1; }
    if (x > M_PI)   { x -= 2.0 * M_PI; e->theta_turns += 1; }
    e->theta_mech_rad = x;
}

/* Slot directions, CCW from +x. Nominal design 0, 45, 180, 225 deg.
 * Slot -> ADC mapping is in simuser_yzk.c: {ADC4, ADC5, ADC7, ADC6}
 * (2026-11-25: ADC6 is the 225 deg probe, ADC7 the 180 deg probe).
 * 2026-12-01: a 16-pose hand turn on the board showed +-4.7 deg mech error with a
 * 90 deg period and a fitted center wandering +-0.5 mm with the nominal angles.
 * Least-squares fit of all 64 ray coordinates (slot 0 = reference) gave the real
 * beam directions below; replaying the same data with them leaves ~0.6 deg p-p and
 * a center within +-0.18 mm. An equivalent fit (nominal angles + lateral beam
 * offsets -2.0/+1.1/-0.9/+1.3 mm) agrees within +-0.7 deg, so the default is
 * adequate either way. Editable live via YZK_CTRL.ellipse.probe_deg[].
 */
static const REAL ellipse_probe_deg_initial[4] = {0.0, 55.97, 184.18, 236.89};

/* Refresh cached cos/sin when probe_deg[] was edited. FALSE if an angle is unusable. */
static BOOL ellipse_refresh_probes(YZK_EllipseAngle *e)
{
    int i;
    REAL r;
    for (i = 0; i < 4; ++i) {
        if (!ellipse_finite(e->probe_deg[i]) || fabs(e->probe_deg[i]) > 720.0) return FALSE;
    }
    for (i = 0; i < 4; ++i) {
        if (e->probe_deg[i] == e->probe_deg_used[i]) continue;
        r = e->probe_deg[i] * (M_PI / 180.0);
        e->probe_dx[i] = cos(r);
        e->probe_dy[i] = sin(r);
        e->probe_deg_used[i] = e->probe_deg[i];
    }
    return TRUE;
}
/* Default voltage-to-ray calibration (still requires calibrated = 1 after power-up).
 * 2026-12-01 board rotation sweep (sweep_result OK, span 1.342..1.347 V, rotor resting
 * on the touchdown bearing). Old placeholders from the cylinder calibration were
 * long {2.540329928, 3.765825622, 3.955954788, 2.335962587},
 * short {1.206996595, 2.432492288, 2.622621455, 1.002629253}.
 */
static const REAL ellipse_v_long_initial[4]  = {3.32316875, 3.38728714, 3.28744364, 3.10817075};
static const REAL ellipse_v_short_initial[4] = {1.97826529, 2.04564023, 1.93995714, 1.76225579};

/* Pivoted 3x3 solve. Unknowns are dx, dy and the double-angle phase step. */
static BOOL ellipse_solve3(REAL h[3][3], REAL g[3], REAL step[3])
{
    REAL m[3][4], temp, factor;
    int row, col, pivot, k;
    for (row = 0; row < 3; ++row) {
        for (col = 0; col < 3; ++col) m[row][col] = h[row][col];
        m[row][3] = -g[row];
    }
    for (col = 0; col < 3; ++col) {
        pivot = col;
        for (row = col + 1; row < 3; ++row)
            if (fabs(m[row][col]) > fabs(m[pivot][col])) pivot = row;
        if (!ellipse_finite(m[pivot][col]) || fabs(m[pivot][col]) < 1e-10) return FALSE;
        for (k = col; k < 4; ++k) {
            temp = m[col][k]; m[col][k] = m[pivot][k]; m[pivot][k] = temp;
        }
        factor = m[col][col];
        for (k = col; k < 4; ++k) m[col][k] /= factor;
        for (row = 0; row < 3; ++row) {
            if (row == col) continue;
            factor = m[row][col];
            for (k = col; k < 4; ++k) m[row][k] -= factor * m[col][k];
        }
    }
    for (row = 0; row < 3; ++row) {
        step[row] = m[row][3];
        if (!ellipse_finite(step[row])) return FALSE;
    }
    return TRUE;
}

/* Residual is the same dimensionless ellipse-equation error used by model_error.
 * Center and phase are fitted together; the Jacobian includes the normalization.
 */
static REAL ellipse_fit_error(const REAL px[4], const REAL py[4], REAL c, REAL d,
                              REAL cx, REAL cy, REAL phase, REAL h[3][3], REAL g[3])
{
    REAL u = cos(phase), v = sin(phase), qxx = c + d * u, qxy = d * v, qyy = c - d * u;
    REAL x, y, rho2, f, scale, residual, j[3], error = 0.0;
    int i, row, col;
    if (h != 0) {
        for (row = 0; row < 3; ++row) {
            g[row] = 0.0;
            for (col = 0; col < 3; ++col) h[row][col] = 0.0;
        }
    }
    for (i = 0; i < 4; ++i) {
        x = px[i] - cx; y = py[i] - cy;
        rho2 = x * x + y * y;
        if (rho2 < 1e-6 || !ellipse_finite(rho2)) return FLT_MAX;
        f = qxx * x * x + 2.0 * qxy * x * y + qyy * y * y - 1.0;
        scale = 1.0 / (d * rho2);
        residual = f * scale;
        error += residual * residual;
        if (h == 0) continue;
        j[0] = -2.0 * (qxx * x + qxy * y) * scale + residual * 2.0 * x / rho2;
        j[1] = -2.0 * (qxy * x + qyy * y) * scale + residual * 2.0 * y / rho2;
        j[2] = (-(x * x - y * y) * v + 2.0 * x * y * u) / rho2;
        for (row = 0; row < 3; ++row) {
            g[row] += j[row] * residual;
            for (col = 0; col < 3; ++col) h[row][col] += j[row] * j[col];
        }
    }
    return ellipse_finite(error) ? error : FLT_MAX;
}

static BOOL ellipse_fit_pose(YZK_EllipseAngle *e, const REAL px[4], const REAL py[4],
                             REAL c, REAL d, REAL *cx, REAL *cy, REAL *phase)
{
    REAL h[3][3], g[3], step[3], error, trial_error, fraction, tx, ty, tp;
    int iter, search;
    e->fit_iterations = 0U;
    for (iter = 0; iter < 8; ++iter) {
        error = ellipse_fit_error(px, py, c, d, *cx, *cy, *phase, h, g);
        if (error == FLT_MAX) return FALSE;
        if (error < 1e-10) return TRUE;
        /* Small diagonal damping keeps the solve well defined for noisy data. */
        h[0][0] += 1e-7; h[1][1] += 1e-7; h[2][2] += 1e-7;
        if (!ellipse_solve3(h, g, step)) return FALSE;
        fraction = 1.0;
        /* Avoid jumping to a distant ellipse branch in one iteration. */
        if (fabs(step[2]) > 0.5) fraction = 0.5 / fabs(step[2]);
        for (search = 0; search < 6; ++search) {
            tx = *cx + fraction * step[0];
            ty = *cy + fraction * step[1];
            tp = *phase + fraction * step[2];
            trial_error = ellipse_fit_error(px, py, c, d, tx, ty, tp, 0, 0);
            if (trial_error <= error) break;
            fraction *= 0.5;
        }
        e->fit_iterations = (unsigned int)(iter + 1);
        if (trial_error > error) return TRUE; /* Stationary noisy fit; final residual decides validity. */
        *cx = tx; *cy = ty; *phase = tp;
        if (fabs(fraction * step[0]) < 1e-4 && fabs(fraction * step[1]) < 1e-4 &&
            fabs(fraction * step[2]) < 1e-5) return TRUE;
    }
    return TRUE;
}

void YZK_EllipseInit(YZK_EllipseAngle *e)
{
    int i;
    memset(e, 0, sizeof(*e));
    for (i = 0; i < 4; ++i) {
        e->voltage_min_v[i] = 0.0;
        e->voltage_max_v[i] = 5.0;
        e->distance_sign[i] = -1.0; /* Increasing distance gives decreasing voltage. */
        e->v_long_v[i] = ellipse_v_long_initial[i];
        e->v_short_v[i] = ellipse_v_short_initial[i];
        e->probe_deg[i] = ellipse_probe_deg_initial[i];
        e->probe_deg_used[i] = 0.0;
        e->probe_dx[i] = 1.0; /* replaced below unless the angle is 0 */
        e->probe_dy[i] = 0.0;
    }
    (void)ellipse_refresh_probes(e);
    e->radius_tolerance_mm = 0.5;
    e->max_model_error = 0.2;
    e->max_center_offset_mm = 3.0;
    e->sweep_filter_alpha = 0.03;
    e->sweep_span_nominal_v = 8.0 / 6.0; /* (a - b) / 6 mm/V */
    e->sweep_span_tolerance = 0.35;
    e->sweep_span_match = 0.80;
    e->sweep_turn_margin = 0.2;
    e->sweep_min_extremes = 2U;
    e->sweep_spread_max = 0.15;
    e->sweep_min_extreme_gap = 1000UL;
    e->sweep_min_samples = 20000UL;
    e->status = YZK_ELLIPSE_NEEDS_CALIBRATION;
}

/* Rotation-sweep calibration. With the rotor turning about the fixed origin,
 * each probe's ray coordinate runs exactly between b (short axis facing it)
 * and a (long axis facing it), whatever its mounting distance or sensor gain.
 * The filtered voltage at the peaks and valleys therefore gives the two points
 * of a linear voltage-to-ray map per channel. No known pose and no fixture is needed.
 *
 * Each turn shows every probe two peaks and two valleys (180 deg apart). All
 * confirmed ones are averaged (noise), and their spread is checked: a reversed
 * rotation creates a false turning point that disagrees with the real ones.
 * A rotor offset C during the sweep is NOT removed: it acts like moving the
 * origin by C while the beams still pass through the old origin. Host test:
 * 0.25 mm -> about 0.1 deg mech, 0.5 mm -> about 0.3 deg mech worst case.
 */
void YZK_EllipseSweepUpdate(YZK_EllipseAngle *e, REAL a, REAL b)
{
    int i;
    REAL v, f, span, smin, smax, nominal, alpha, margin, vlong, vshort, worst;
    BOOL bad;
    unsigned int mask;
    (void)a; (void)b;

    if (e->sweep_abort) {
        e->sweep_abort = FALSE;
        e->sweep_start = FALSE;
        e->sweep_finish = FALSE;
        e->sweep_active = FALSE;
        e->sweep_result = YZK_SWEEP_NONE;
        return;
    }
    if (e->sweep_start) {
        e->sweep_start = FALSE;
        e->sweep_finish = FALSE;
        e->sweep_active = TRUE;
        e->sweep_result = YZK_SWEEP_RUNNING;
        e->sweep_samples = 0UL;
        e->sweep_coverage_mask = 0U;
        e->sweep_min_gap_seen = 0xFFFFFFFFUL;
        for (i = 0; i < 4; ++i) {
            e->sweep_last_extreme[i] = 0UL;
            e->sweep_span_v[i] = 0.0;
            e->sweep_dir[i] = 0;
            e->sweep_sum_max_v[i] = 0.0;
            e->sweep_sum_min_v[i] = 0.0;
            e->sweep_n_max[i] = 0U;
            e->sweep_n_min[i] = 0U;
            e->sweep_spread_v[i] = 0.0;
        }
    }
    if (!e->sweep_active) {
        e->sweep_finish = FALSE;
        return;
    }

    alpha = e->sweep_filter_alpha;
    if (!ellipse_finite(alpha) || alpha <= 0.0 || alpha > 1.0) alpha = 1.0;
    margin = e->sweep_turn_margin * e->sweep_span_nominal_v;
    bad = FALSE;
    for (i = 0; i < 4; ++i) {
        v = e->voltage_v[i];
        if (!ellipse_finite(v) || v < e->voltage_min_v[i] || v > e->voltage_max_v[i]) bad = TRUE;
    }
    if (bad || !ellipse_finite(margin) || margin <= 0.0) {
        /* A probe left its valid window: extremes would be clipped, so stop. */
        e->sweep_active = FALSE;
        e->sweep_finish = FALSE;
        e->sweep_result = YZK_SWEEP_BAD_VOLTAGE;
        return;
    }

    for (i = 0; i < 4; ++i) {
        v = e->voltage_v[i];
        if (e->sweep_samples == 0UL) {
            e->sweep_filt_v[i] = v;
            e->sweep_vmax_v[i] = v;
            e->sweep_vmin_v[i] = v;
            continue;
        }
        f = e->sweep_filt_v[i] += alpha * (v - e->sweep_filt_v[i]);
        if (f > e->sweep_vmax_v[i]) e->sweep_vmax_v[i] = f;
        if (f < e->sweep_vmin_v[i]) e->sweep_vmin_v[i] = f;
        /* Hysteresis peak/valley detector. */
        if (e->sweep_dir[i] == 0) {
            if (f - e->sweep_vmin_v[i] >= margin)      { e->sweep_dir[i] = 1;  e->sweep_local_v[i] = f; }
            else if (e->sweep_vmax_v[i] - f >= margin) { e->sweep_dir[i] = -1; e->sweep_local_v[i] = f; }
        } else if (e->sweep_dir[i] > 0) {
            if (f > e->sweep_local_v[i]) {
                e->sweep_local_v[i] = f;
            } else if (e->sweep_local_v[i] - f >= margin) {
                f = e->sweep_local_v[i];
                if (e->sweep_n_max[i] == 0U || f > e->sweep_peak_hi_v[i]) e->sweep_peak_hi_v[i] = f;
                if (e->sweep_n_max[i] == 0U || f < e->sweep_peak_lo_v[i]) e->sweep_peak_lo_v[i] = f;
                e->sweep_sum_max_v[i] += f;
                e->sweep_n_max[i]++;
                if (e->sweep_n_max[i] + e->sweep_n_min[i] > 1U &&
                    e->sweep_samples - e->sweep_last_extreme[i] < e->sweep_min_gap_seen)
                    e->sweep_min_gap_seen = e->sweep_samples - e->sweep_last_extreme[i];
                e->sweep_last_extreme[i] = e->sweep_samples;
                f = e->sweep_filt_v[i];
                e->sweep_dir[i] = -1;
                e->sweep_local_v[i] = f;
            }
        } else {
            if (f < e->sweep_local_v[i]) {
                e->sweep_local_v[i] = f;
            } else if (f - e->sweep_local_v[i] >= margin) {
                f = e->sweep_local_v[i];
                if (e->sweep_n_min[i] == 0U || f > e->sweep_valley_hi_v[i]) e->sweep_valley_hi_v[i] = f;
                if (e->sweep_n_min[i] == 0U || f < e->sweep_valley_lo_v[i]) e->sweep_valley_lo_v[i] = f;
                e->sweep_sum_min_v[i] += f;
                e->sweep_n_min[i]++;
                if (e->sweep_n_max[i] + e->sweep_n_min[i] > 1U &&
                    e->sweep_samples - e->sweep_last_extreme[i] < e->sweep_min_gap_seen)
                    e->sweep_min_gap_seen = e->sweep_samples - e->sweep_last_extreme[i];
                e->sweep_last_extreme[i] = e->sweep_samples;
                f = e->sweep_filt_v[i];
                e->sweep_dir[i] = 1;
                e->sweep_local_v[i] = f;
            }
        }
    }
    e->sweep_samples++;

    if (!e->sweep_finish) return;
    e->sweep_finish = FALSE;
    e->sweep_active = FALSE;

    if (e->sweep_samples < e->sweep_min_samples) {
        e->sweep_result = YZK_SWEEP_TOO_FEW_SAMPLES;
        return;
    }
    mask = 0U;
    nominal = e->sweep_span_nominal_v;
    worst = 0.0;
    for (i = 0; i < 4; ++i) {
        if (e->sweep_n_max[i] >= e->sweep_min_extremes && e->sweep_n_max[i] > 0U) mask |= 1U << i;
        if (e->sweep_n_min[i] >= e->sweep_min_extremes && e->sweep_n_min[i] > 0U) mask |= 1U << (4 + i);
        span = 0.0;
        if (e->sweep_n_max[i] > 0U) span = e->sweep_peak_hi_v[i] - e->sweep_peak_lo_v[i];
        if (e->sweep_n_min[i] > 0U && e->sweep_valley_hi_v[i] - e->sweep_valley_lo_v[i] > span)
            span = e->sweep_valley_hi_v[i] - e->sweep_valley_lo_v[i];
        e->sweep_spread_v[i] = span;
        if (span > worst) worst = span;
    }
    e->sweep_coverage_mask = mask;
    if (mask != 0xFFU) {
        e->sweep_result = YZK_SWEEP_NOT_COVERED;
        return;
    }
    if (e->sweep_min_gap_seen < e->sweep_min_extreme_gap) {
        e->sweep_result = YZK_SWEEP_TOO_FAST;
        return;
    }
    if (!ellipse_finite(nominal) || nominal <= 0.0 || worst > e->sweep_spread_max * nominal) {
        e->sweep_result = YZK_SWEEP_INCONSISTENT;
        return;
    }
    smin = FLT_MAX; smax = 0.0;
    for (i = 0; i < 4; ++i) {
        span = e->sweep_sum_max_v[i] / (REAL)e->sweep_n_max[i] -
               e->sweep_sum_min_v[i] / (REAL)e->sweep_n_min[i];
        e->sweep_span_v[i] = span;
        if (span < smin) smin = span;
        if (span > smax) smax = span;
    }
    if (!ellipse_finite(nominal) || nominal <= 0.0 ||
        smin < nominal * (1.0 - e->sweep_span_tolerance) ||
        smax > nominal * (1.0 + e->sweep_span_tolerance)) {
        e->sweep_result = YZK_SWEEP_SPAN_RANGE;
        return;
    }
    if (smin < e->sweep_span_match * smax) {
        e->sweep_result = YZK_SWEEP_SPAN_MISMATCH;
        return;
    }
    for (i = 0; i < 4; ++i) {
        vlong = e->sweep_sum_max_v[i] / (REAL)e->sweep_n_max[i];   /* peak */
        vshort = e->sweep_sum_min_v[i] / (REAL)e->sweep_n_min[i];  /* valley */
        if (e->distance_sign[i] < 0.0) { /* closer -> higher voltage */
            e->v_long_v[i] = vlong;
            e->v_short_v[i] = vshort;
        } else {
            e->v_long_v[i] = vshort;
            e->v_short_v[i] = vlong;
        }
    }
    /* Restart branch tracking and center seed with the new map. */
    e->initialized = FALSE;
    e->center_mm[0] = 0.0;
    e->center_mm[1] = 0.0;
    e->calibrated = TRUE;
    e->sweep_result = YZK_SWEEP_OK;
}

/* Body of the estimator. It never writes e->valid: the public wrapper writes it
 * exactly once per call, so a debugger reading mid-interrupt never sees a
 * transient 0 (the old code cleared valid at entry and set it at the very end).
 */
static BOOL ellipse_update_body(YZK_EllipseAngle *e, REAL a, REAL b)
{
    int i;
    REAL c, d, span, px[4], py[4], u, v, error, base, k;
    REAL radius, cx, cy, phase, rho2, z, ac, as, vspan;
    REAL aa, ab, bb, zu, zv, det;

    e->candidate_available = FALSE;
    e->invalid_mask = 0U;
    e->fit_iterations = 0U;
    if (!ellipse_finite(a) || !ellipse_finite(b) || b <= 0.0 || a <= b ||
        !ellipse_finite(e->radius_tolerance_mm) || e->radius_tolerance_mm < 0.0 ||
        !ellipse_finite(e->max_model_error) || e->max_model_error <= 0.0 ||
        !ellipse_finite(e->max_center_offset_mm) || e->max_center_offset_mm <= 0.0 ||
        e->max_center_offset_mm >= b || !ellipse_refresh_probes(e)) {
        e->status = YZK_ELLIPSE_BAD_CONFIG;
        return FALSE;
    }
    c = 0.5 * (1.0 / (a * a) + 1.0 / (b * b));
    d = 0.5 * (1.0 / (a * a) - 1.0 / (b * b));
    if (!ellipse_finite(c) || !ellipse_finite(d) || fabs(d) < 1e-12) {
        e->status = YZK_ELLIPSE_BAD_CONFIG;
        return FALSE;
    }

    for (i = 0; i < 4; ++i) {
        span = e->voltage_max_v[i] - e->voltage_min_v[i];
        vspan = e->v_long_v[i] - e->v_short_v[i];
        if (!ellipse_finite(e->voltage_min_v[i]) ||
            !ellipse_finite(e->voltage_max_v[i]) || !ellipse_finite(span) || span <= 0.0 ||
            !ellipse_finite(vspan) || fabs(vspan) < 1e-3) {
            e->status = YZK_ELLIPSE_BAD_CONFIG;
            return FALSE;
        }
        if (!ellipse_finite(e->voltage_v[i]) ||
            e->voltage_v[i] < e->voltage_min_v[i] ||
            e->voltage_v[i] > e->voltage_max_v[i]) {
            e->invalid_mask |= 1U << i;
        }
    }
    if (e->invalid_mask != 0U) {
        e->status = YZK_ELLIPSE_VOLTAGE_RANGE;
        return FALSE;
    }
    if (!e->calibrated) {
        e->status = YZK_ELLIPSE_NEEDS_CALIBRATION;
        return FALSE;
    }

    for (i = 0; i < 4; ++i) {
        /* Linear map calibrated by the rotation sweep: v_short -> b, v_long -> a. */
        e->radius_mm[i] = b + (a - b) * (e->voltage_v[i] - e->v_short_v[i]) /
                              (e->v_long_v[i] - e->v_short_v[i]);
        if (!ellipse_finite(e->radius_mm[i]) || e->radius_mm[i] <= 0.0) {
            e->invalid_mask |= 1U << i;
        }
        px[i] = e->radius_mm[i] * e->probe_dx[i];
        py[i] = e->radius_mm[i] * e->probe_dy[i];
    }
    if (e->invalid_mask != 0U) {
        e->status = YZK_ELLIPSE_RADIUS_RANGE;
        return FALSE;
    }

    cx = e->initialized ? e->center_mm[0] : 0.0;
    cy = e->initialized ? e->center_mm[1] : 0.0;
    /* Seed from this sample using the previous center. This avoids a stationary
     * point at the old phase after a large manual turn or rejected samples.
     */
    aa = ab = bb = zu = zv = 0.0;
    for (i = 0; i < 4; ++i) {
        ac = px[i] - cx; as = py[i] - cy;
        rho2 = ac * ac + as * as;
        if (!ellipse_finite(rho2) || rho2 < 1e-6) {
            e->status = YZK_ELLIPSE_FIT_FAILED;
            return FALSE;
        }
        z = (1.0 / rho2 - c) / d;
        radius = (ac * ac - as * as) / rho2;
        as = 2.0 * ac * as / rho2;
        ac = radius;
        aa += ac * ac; ab += ac * as; bb += as * as;
        zu += ac * z; zv += as * z;
    }
    det = aa * bb - ab * ab;
    if (!ellipse_finite(det) || det < 1e-6) {
        e->status = YZK_ELLIPSE_FIT_FAILED;
        return FALSE;
    }
    u = (zu * bb - zv * ab) / det;
    v = (zv * aa - zu * ab) / det;
    phase = atan2(v, u);
    if (!ellipse_fit_pose(e, px, py, c, d, &cx, &cy, &phase)) {
        e->status = YZK_ELLIPSE_FIT_FAILED;
        return FALSE;
    }
    e->candidate_center_mm[0] = cx;
    e->candidate_center_mm[1] = cy;
    if (!ellipse_finite(cx) || !ellipse_finite(cy)) {
        e->status = YZK_ELLIPSE_CENTER_RANGE;
        return FALSE;
    }
    u = e->cos2_raw = cos(phase);
    v = e->sin2_raw = sin(phase);
    base = 0.5 * atan2(v, u);
    e->candidate_axis_deg = base * (180.0 / M_PI);
    if (e->candidate_axis_deg < 0.0) e->candidate_axis_deg += 180.0;
    if (e->candidate_axis_deg >= 180.0) e->candidate_axis_deg -= 180.0;
    e->candidate_available = ellipse_finite(base);
    e->phase_norm = sqrt(u * u + v * v);
    error = 0.0;
    for (i = 0; i < 4; ++i) {
        px[i] -= cx; py[i] -= cy;
        rho2 = px[i] * px[i] + py[i] * py[i];
        if (!ellipse_finite(rho2) || rho2 < 1e-6) {
            e->model_error = FLT_MAX;
            e->status = YZK_ELLIPSE_FIT_FAILED;
            return FALSE;
        }
        e->center_radius_mm[i] = sqrt(rho2);
        if (e->center_radius_mm[i] < b - e->radius_tolerance_mm ||
            e->center_radius_mm[i] > a + e->radius_tolerance_mm) e->invalid_mask |= 1U << i;
        z = (1.0 / rho2 - c) / d;
        ac = (px[i] * px[i] - py[i] * py[i]) / rho2;
        as = 2.0 * px[i] * py[i] / rho2;
        error += (z - ac * u - as * v) * (z - ac * u - as * v);
    }
    e->model_error = sqrt(0.25 * error);
    /* Refresh fit diagnostics before rejecting an excessive candidate center.
     * The accepted center/angle below still retain their previous valid values.
     */
    if (cx * cx + cy * cy > e->max_center_offset_mm * e->max_center_offset_mm) {
        e->status = YZK_ELLIPSE_CENTER_RANGE;
        return FALSE;
    }
    if (e->invalid_mask != 0U) {
        e->status = YZK_ELLIPSE_RADIUS_RANGE;
        return FALSE;
    }
    if (!ellipse_finite(e->model_error) || e->model_error > e->max_model_error) {
        e->status = YZK_ELLIPSE_MODEL_MISMATCH;
        return FALSE;
    }

    e->theta_base_rad = base;
    /* A non-finite stored angle (e.g. edited from the debugger) restarts the branch. */
    if (e->initialized && ellipse_finite(e->theta_mech_rad)) {
        k = floor((e->theta_mech_rad - base) / M_PI + 0.5);
        e->theta_mech_rad = base + k * M_PI;
    } else {
        e->theta_mech_rad = base;
        e->theta_turns = 0;
        e->initialized = TRUE;
    }
    /* The previous value is bounded, so k stays within a few half turns and
     * the result can be folded back in one step.
     */
    ellipse_normalize_mech(e);
    e->axis_deg = e->candidate_axis_deg;
    e->center_mm[0] = cx;
    e->center_mm[1] = cy;
    e->status = YZK_ELLIPSE_OK;
    return TRUE;
}

BOOL YZK_EllipseUpdate(YZK_EllipseAngle *e, REAL a, REAL b)
{
    BOOL ok;
    unsigned int k;
    if (e->status_count_reset) {
        e->status_count_reset = FALSE;
        for (k = 0U; k < YZK_ELLIPSE_STATUS_COUNT; ++k) e->status_count[k] = 0UL;
    }
    ok = ellipse_update_body(e, a, b);
    e->valid = ok;
    k = (unsigned int)e->status;
    if (k < YZK_ELLIPSE_STATUS_COUNT) e->status_count[k]++;
    return ok;
}

/* Called after the update from the same interrupt and the same ADC input bank.
 * Records rejected samples too, without changing the estimator or its validity.
 */
void YZK_EllipseCaptureSample(YZK_EllipseAngle *e, const REAL adc_raw[4], REAL a, REAL b)
{
    YZK_EllipseCapture *s;
    int i;
    if (!e->capture_request) return;
    if (e->capture_slot >= YZK_ELLIPSE_CAPTURE_SLOTS) {
        e->capture_error = 1U;
        e->capture_request = FALSE;
        return;
    }
    if (!ellipse_finite(e->capture_reference_axis_deg)) {
        e->capture_error = 2U;
        e->capture_request = FALSE;
        return;
    }
    s = &e->captures[e->capture_slot];
    s->ready = FALSE;
    s->reference_axis_deg = e->capture_reference_axis_deg;
    for (i = 0; i < 4; ++i) {
        s->adc_raw[i] = (Uint16)adc_raw[i];
        s->voltage_v[i] = e->voltage_v[i];
        s->v_long_v[i] = e->v_long_v[i];
        s->v_short_v[i] = e->v_short_v[i];
        s->radius_mm[i] = e->radius_mm[i];
        s->center_radius_mm[i] = e->center_radius_mm[i];
    }
    for (i = 0; i < 2; ++i) {
        s->candidate_center_mm[i] = e->candidate_center_mm[i];
    }
    s->candidate_axis_deg = e->candidate_axis_deg;
    s->candidate_available = e->candidate_available;
    s->model_error = e->model_error;
    s->accepted_axis_deg = e->axis_deg;
    s->semi_major_mm = a;
    s->semi_minor_mm = b;
    s->max_center_offset_mm = e->max_center_offset_mm;
    s->fit_iterations = e->fit_iterations;
    s->valid = e->valid;
    s->status = e->status;
    s->ready = TRUE;
    e->capture_error = 0U;
    e->capture_request = FALSE;
}
