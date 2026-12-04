#include "AP_MotorsMatrix_INDI.h"

#include <AP_HAL/AP_HAL.h>

AP_MotorsMatrix_INDI *AP_MotorsMatrix_INDI::_indi_singleton;

void AP_MotorsMatrix_INDI::set_actuator_demand(const float *actuator, uint8_t num_motors)
{
    _demand_num_motors = MIN(num_motors, (uint8_t)AP_MOTORS_MAX_NUM_MOTORS);
    for (uint8_t i = 0; i < _demand_num_motors; i++) {
        _demand[i] = constrain_float(actuator[i], 0.0f, 1.0f);
    }
    _demand_us = AP_HAL::micros();
    _demand_pending = true;
}

void AP_MotorsMatrix_INDI::output_armed_stabilizing()
{
    AP_MotorsMatrix::output_armed_stabilizing();

    if (!_demand_pending) {
        return;
    }
    _demand_pending = false;
    if (AP_HAL::micros() - _demand_us > DEMAND_TIMEOUT_US) {
        return;
    }
    for (uint8_t i = 0; i < _demand_num_motors; i++) {
        if (motor_enabled[i]) {
            // output_to_motors applies thrust_to_actuator, so store the
            // thrust that maps back to exactly the demanded actuator value.
            _thrust_rpyt_out[i] = thr_lin.actuator_to_thrust(_demand[i]);
        }
    }
}
