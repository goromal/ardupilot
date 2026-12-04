#pragma once

#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_INDI_ENABLED

#include <AP_Math/AP_Math.h>

// Rotor-space INDI allocation and per-motor speed loop for a quadrotor.
//
// Units: normalized per-motor thrust t_i = Omega_i^2 / Omega_max^2 in [0,1].
// With a linear thrust map (MOT_THST_EXPO 0, MOT_SPIN_MIN 0, MOT_SPIN_MAX 1)
// this is also the actuator fraction the motors output, and a steady-state
// rotor runs at Omega = sqrt(t) * Omega_max.
//
// Both classes are pure math with no AP singletons, so they are unit-tested on
// the host (tests/test_indi_math.cpp).

// Allocates INDI body-axis increments onto rotors around the MEASURED rotor
// state, instead of around the previous mixer command:
//   t_cmd_i = t_state_i + (collective - mean(t_state)) + sum_axis f_axis,i * du_axis
// The collective is absolute (the stock throttle) and only the torques are
// incremental, so there is no incremental thrust state to wind up. The factor
// vectors are the stock mixer's own, so du keeps the mixer-normalized axis
// units the existing CC3_G1_* effectiveness gains are expressed in.
class AC_INDI_RotorAllocator {
public:
    static constexpr uint8_t NUM_MOTORS = 4;

    // Saturation handling applied, in priority order. Reported per tick.
    enum class Saturation : uint8_t {
        NONE = 0,             // command fits [0,1] as requested
        YAW_SHED = 1,         // yaw increment reduced to the remaining headroom
        COLLECTIVE_SHIFT = 2, // tilt alone does not fit: yaw dropped, collective shifted
        TILT_SCALED = 3,      // roll/pitch increments scaled down, collective shifted
        CLIPPED = 4,          // state spread alone exceeds [0,1]; per-motor clip
    };

    void set_factors(const float roll_f[NUM_MOTORS], const float pitch_f[NUM_MOTORS],
                     const float yaw_f[NUM_MOTORS]);

    // t_state   : phase-matched measured normalized thrust per motor
    // du        : roll/pitch/yaw increment in mixer-normalized axis units
    // collective: absolute collective thrust demand in [0,1]
    // t_cmd     : out, per-motor normalized thrust command in [0,1]
    Saturation allocate(const float t_state[NUM_MOTORS], const Vector3f &du,
                        float collective, float t_cmd[NUM_MOTORS]) const;

    // Body-axis projection of per-motor thrusts onto the factor vectors,
    // axis = sum(f_i t_i) / sum(f_i^2). Inverse of the differential part of
    // the allocation; used for logging and for the stock-mixer return value.
    Vector3f project(const float t[NUM_MOTORS]) const;

private:
    void compose(const float base[NUM_MOTORS], const Vector3f &du, float t[NUM_MOTORS]) const;

    float _rf[NUM_MOTORS] {};
    float _pf[NUM_MOTORS] {};
    float _yf[NUM_MOTORS] {};
};

// Per-motor rotor-speed loop: static feed-forward from the desired speed to
// the actuator, plus PI on the measured speed error.
//   a = FF(Omega_des) + kp*e + ki*integral(e),  e = (Omega_des - Omega_meas)/Omega_max
//   FF(Omega) = A*x^2 + B*x + C,  x = Omega/Omega_max
// With kp = ki = 0 the loop is pure feed-forward; with the simulator seed
// (A=1, B=C=0) that gives a = t_cmd exactly, i.e. rotor allocation with no
// speed loop -- the clean A/B baseline. The integrator is frozen while the
// output saturates in the direction of the error (anti-windup).
class AC_INDI_RotorSpeedLoop {
public:
    static constexpr uint8_t NUM_MOTORS = AC_INDI_RotorAllocator::NUM_MOTORS;

    void configure(float kp, float ki, float ff_a, float ff_b, float ff_c, float omega_max);
    void reset();

    float feed_forward(float omega) const;

    // Returns the actuator demand in [0,1] for motor i.
    float step(uint8_t i, float dt, float omega_des, float omega_meas);

private:
    float _kp = 0.0f;
    float _ki = 0.0f;
    float _ff_a = 1.0f;
    float _ff_b = 0.0f;
    float _ff_c = 0.0f;
    float _omega_max = 1.0f;
    float _integral[NUM_MOTORS] {};
};

#endif  // AP_CUSTOMCONTROL_INDI_ENABLED
