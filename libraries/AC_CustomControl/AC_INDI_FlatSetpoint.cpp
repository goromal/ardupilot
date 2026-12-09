#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_INDI_ENABLED

#include "AC_INDI_FlatSetpoint.h"

AC_INDI_FlatSetpoint &AC_INDI_FlatSetpoint::get()
{
    static AC_INDI_FlatSetpoint instance;
    return instance;
}

void AC_INDI_FlatSetpoint::update(const Setpoint &setpoint)
{
    _latest = setpoint;
    _have = true;
}

bool AC_INDI_FlatSetpoint::get_fresh(uint64_t now_us, uint32_t max_age_us, Setpoint &out) const
{
    if (!_have || now_us < _latest.receipt_us || now_us - _latest.receipt_us > max_age_us) {
        return false;
    }
    out = _latest;
    return true;
}

uint16_t AC_INDI_FlatSetpoint::age_ms(uint64_t now_us) const
{
    if (!_have || now_us < _latest.receipt_us) {
        return UINT16_MAX;
    }
    const uint64_t age = (now_us - _latest.receipt_us) / 1000U;
    return age >= UINT16_MAX ? UINT16_MAX : uint16_t(age);
}

#endif  // AP_CUSTOMCONTROL_INDI_ENABLED
