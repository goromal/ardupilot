#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_INDI_ENABLED

#include "AC_INDI_Rotor.h"

namespace {

constexpr uint8_t N = AC_INDI_RotorAllocator::NUM_MOTORS;

void thrust_range(const float t[N], float &lo, float &hi)
{
    lo = t[0];
    hi = t[0];
    for (uint8_t i = 1; i < N; i++) {
        lo = MIN(lo, t[i]);
        hi = MAX(hi, t[i]);
    }
}

bool fits(const float t[N])
{
    float lo, hi;
    thrust_range(t, lo, hi);
    return lo >= 0.0f && hi <= 1.0f;
}

// Shift all motors by the same amount so the command fits [0,1]. Only called
// when the spread is <= 1, so one shift always suffices.
void shift_into_range(float t[N])
{
    float lo, hi;
    thrust_range(t, lo, hi);
    float shift = 0.0f;
    if (lo < 0.0f) {
        shift = -lo;
    } else if (hi > 1.0f) {
        shift = 1.0f - hi;
    }
    for (uint8_t i = 0; i < N; i++) {
        t[i] += shift;
    }
}

float spread(const float t[N])
{
    float lo, hi;
    thrust_range(t, lo, hi);
    return hi - lo;
}

}  // namespace

void AC_INDI_RotorAllocator::set_factors(const float roll_f[N], const float pitch_f[N],
                                         const float yaw_f[N])
{
    for (uint8_t i = 0; i < N; i++) {
        _rf[i] = roll_f[i];
        _pf[i] = pitch_f[i];
        _yf[i] = yaw_f[i];
    }
}

void AC_INDI_RotorAllocator::compose(const float base[N], const Vector3f &du, float t[N]) const
{
    for (uint8_t i = 0; i < N; i++) {
        t[i] = base[i] + _rf[i] * du.x + _pf[i] * du.y + _yf[i] * du.z;
    }
}

AC_INDI_RotorAllocator::Saturation AC_INDI_RotorAllocator::allocate(
    const float t_state[N], const Vector3f &du, float collective, float t_cmd[N]) const
{
    // Measured differential state around the absolute collective demand.
    float mean = 0.0f;
    for (uint8_t i = 0; i < N; i++) {
        mean += t_state[i];
    }
    mean /= N;
    float base[N];
    for (uint8_t i = 0; i < N; i++) {
        base[i] = t_state[i] + (collective - mean);
    }

    compose(base, du, t_cmd);
    if (fits(t_cmd)) {
        return Saturation::NONE;
    }

    // (1) Shed only as much of the yaw increment as needed: keep tilt and
    // thrust, give yaw the remaining headroom. Dropping all of it would stall
    // yaw entirely, since the next increment starts from the unchanged yaw
    // state. The feasible yaw fractions form an interval containing 0
    // whenever the tilt-only command fits, so bisection finds the largest.
    const Vector3f du_tilt(du.x, du.y, 0.0f);
    compose(base, du_tilt, t_cmd);
    if (fits(t_cmd)) {
        float k_lo = 0.0f, k_hi = 1.0f;
        for (uint8_t iter = 0; iter < 16; iter++) {
            const float k = 0.5f * (k_lo + k_hi);
            compose(base, Vector3f(du.x, du.y, du.z * k), t_cmd);
            if (fits(t_cmd)) {
                k_lo = k;
            } else {
                k_hi = k;
            }
        }
        compose(base, Vector3f(du.x, du.y, du.z * k_lo), t_cmd);
        return Saturation::YAW_SHED;
    }

    // (2) Give up collective accuracy to keep the full tilt increment.
    if (spread(t_cmd) <= 1.0f) {
        shift_into_range(t_cmd);
        return Saturation::COLLECTIVE_SHIFT;
    }

    // (3) Scale the tilt increment down until the spread fits, then shift.
    // spread(k) is continuous and spread(0) is the state's own spread.
    compose(base, Vector3f(), t_cmd);
    if (spread(t_cmd) > 1.0f) {
        // (4) The state alone does not fit: clip per motor.
        for (uint8_t i = 0; i < N; i++) {
            t_cmd[i] = constrain_float(t_cmd[i], 0.0f, 1.0f);
        }
        return Saturation::CLIPPED;
    }
    float k_lo = 0.0f, k_hi = 1.0f;
    for (uint8_t iter = 0; iter < 16; iter++) {
        const float k = 0.5f * (k_lo + k_hi);
        compose(base, du_tilt * k, t_cmd);
        if (spread(t_cmd) <= 1.0f) {
            k_lo = k;
        } else {
            k_hi = k;
        }
    }
    compose(base, du_tilt * k_lo, t_cmd);
    shift_into_range(t_cmd);
    return Saturation::TILT_SCALED;
}

Vector3f AC_INDI_RotorAllocator::project(const float t[N]) const
{
    float rx = 0, ry = 0, rz = 0, rf2 = 0, pf2 = 0, yf2 = 0;
    for (uint8_t i = 0; i < N; i++) {
        rx += _rf[i] * t[i];  rf2 += _rf[i] * _rf[i];
        ry += _pf[i] * t[i];  pf2 += _pf[i] * _pf[i];
        rz += _yf[i] * t[i];  yf2 += _yf[i] * _yf[i];
    }
    return Vector3f(rf2 > 1e-6f ? rx / rf2 : 0.0f,
                    pf2 > 1e-6f ? ry / pf2 : 0.0f,
                    yf2 > 1e-6f ? rz / yf2 : 0.0f);
}

void AC_INDI_RotorSpeedLoop::configure(float kp, float ki, float ff_a, float ff_b,
                                       float ff_c, float omega_max)
{
    _kp = kp;
    _ki = ki;
    _ff_a = ff_a;
    _ff_b = ff_b;
    _ff_c = ff_c;
    _omega_max = is_positive(omega_max) ? omega_max : 1.0f;
    reset();
}

void AC_INDI_RotorSpeedLoop::reset()
{
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        _integral[i] = 0.0f;
    }
}

float AC_INDI_RotorSpeedLoop::feed_forward(float omega) const
{
    const float x = omega / _omega_max;
    return _ff_a * x * x + _ff_b * x + _ff_c;
}

float AC_INDI_RotorSpeedLoop::step(uint8_t i, float dt, float omega_des, float omega_meas)
{
    if (i >= NUM_MOTORS) {
        return 0.0f;
    }
    const float e = (omega_des - omega_meas) / _omega_max;
    const float ff = feed_forward(omega_des);
    const float a_unclamped = ff + _kp * e + _ki * _integral[i];
    // Anti-windup: integrate only when the output is not pushing further into
    // the limit the error is asking for.
    const bool pushing_high = a_unclamped >= 1.0f && e > 0.0f;
    const bool pushing_low = a_unclamped <= 0.0f && e < 0.0f;
    if (!is_zero(_ki) && !pushing_high && !pushing_low) {
        _integral[i] += e * dt;
    }
    return constrain_float(ff + _kp * e + _ki * _integral[i], 0.0f, 1.0f);
}

#endif  // AP_CUSTOMCONTROL_INDI_ENABLED
