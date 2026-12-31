// Included where the native ESC sensor table is defined. Firmware uses mV,
// mA and tenths of a degree; the bridge and simulation use SI display units.
#include "sim_types.hpp"
static bool sitlEsc;

void sitl_enable_esc(void) { sitlEsc = true; }

static uint32_t escUnsigned(double value)
{
    return value > 0 ? (uint32_t)MIN(value + 0.5, UINT32_MAX) : 0;
}

void sitl_update_esc(const SimImuState *imu, const double *erpm)
{
    escSensorData[0] = (escSensorData_t){
        .erpm = escUnsigned(erpm[0]),
        .voltage = escUnsigned(imu->esc_voltage_v * 1000.0),
        .current = escUnsigned(imu->esc_current_a * 1000.0),
        .consumption = escUnsigned(imu->esc_mah),
        .temperature = (int16_t)lrintf(constrainf(imu->esc_temp_c * 10.0f, -32768, 32767)),
        .pwm = escUnsigned(imu->esc_pwm_pct * 10.0),
        .throttle = escUnsigned(imu->esc_throttle_pct * 10.0),
        .temperature2 = (int16_t)lrintf(constrainf(imu->motor_temp_c * 10.0f, -32768, 32767)),
        .bec_current = escUnsigned(imu->bec_current_a * 1000.0),
        .status = imu->esc_status,
        .bec_voltage = escUnsigned(imu->bec_voltage_v * 1000.0)
    };
    // The tail is geared to the main motor. Only the RPM channel is separate.
    escSensorData[1] = (escSensorData_t){.erpm = escUnsigned(erpm[1])};
}
