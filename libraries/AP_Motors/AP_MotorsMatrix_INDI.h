#pragma once

#include "AP_MotorsMatrix.h"

// Matrix mixer that accepts a per-motor actuator demand from the INDI custom
// controller. The stock mix always runs first (spool logic, limit flags and
// the fallback path stay unchanged); when a demand was set for this loop it
// then replaces each motor's thrust output. A demand older than
// DEMAND_TIMEOUT_US, or one already consumed, is ignored, so the stock mix
// resumes as soon as the controller stops providing one.
//
// Only allocated by Copter for quad frames when CC_TYPE selects INDI.
class AP_MotorsMatrix_INDI : public AP_MotorsMatrix {
public:
    AP_MotorsMatrix_INDI(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT) :
        AP_MotorsMatrix(speed_hz)
    {
        if (_indi_singleton != nullptr) {
            AP_HAL::panic("AP_MotorsMatrix_INDI must be singleton");
        }
        _indi_singleton = this;
    };

    static AP_MotorsMatrix_INDI *get_indi_singleton() {
        return _indi_singleton;
    }

    // Per-motor actuator demand in [0,1] (the value output_to_motors converts
    // to PWM), applied on the next output() call only.
    void set_actuator_demand(const float *actuator, uint8_t num_motors);

    // The base class exposes roll and pitch factors only.
    float get_yaw_factor(uint8_t i) const { return _yaw_factor[i]; }

protected:
    void output_armed_stabilizing() override;

private:
    static constexpr uint32_t DEMAND_TIMEOUT_US = 5000;

    float _demand[AP_MOTORS_MAX_NUM_MOTORS] {};
    uint8_t _demand_num_motors;
    uint32_t _demand_us;
    bool _demand_pending;

    static AP_MotorsMatrix_INDI *_indi_singleton;
};
