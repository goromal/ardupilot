#pragma once

#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_INDI_ENABLED

#include <AP_Math/AP_Math.h>
#include "AC_CustomControl_OuterLoop.h"

// Latest differential-flatness setpoint from the mission computer, stamped on
// receipt, plus the controller state reported back to it. The MAVLink handler
// (FLAT_SETPOINT) writes the setpoint; the INDI outer loop reads it and writes
// the status; INDI_CONTROLLER_STATUS reports both. All three run on the main
// thread, so no locking is needed.
class AC_INDI_FlatSetpoint {
public:
    struct Setpoint {
        AC_INDI_OuterLoop::FlatOutput flat;  // NED, EKF origin
        uint32_t seq;                         // sender sequence number
        uint64_t sender_time_us;              // sender monotonic send time
        uint64_t receipt_us;                  // autopilot time of receipt
        uint8_t source_sysid;
    };

    // Controller state the INDI backend publishes every tick.
    struct ControllerState {
        bool outer_loop_active;
        bool rotor_mode;
        bool rpm_fallback;
    };

    static AC_INDI_FlatSetpoint &get();

    void update(const Setpoint &setpoint);

    // The latest setpoint, if one exists and is younger than max_age_us at now_us.
    bool get_fresh(uint64_t now_us, uint32_t max_age_us, Setpoint &out) const;

    bool have_setpoint() const { return _have; }
    uint32_t last_seq() const { return _latest.seq; }

    // Age of the latest setpoint in ms, saturated to UINT16_MAX (also when none).
    uint16_t age_ms(uint64_t now_us) const;

    void set_controller_state(const ControllerState &state) { _state = state; }
    const ControllerState &controller_state() const { return _state; }

private:
    Setpoint _latest {};
    bool _have = false;
    ControllerState _state {};
};

#endif  // AP_CUSTOMCONTROL_INDI_ENABLED
