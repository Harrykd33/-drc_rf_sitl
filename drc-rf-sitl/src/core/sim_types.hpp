#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct SimTuneAdvisorAxis {
    uint32_t ff_count;
    float ff_gain, ff_corr;
    uint16_t ff_lag_ms;
    float sp_gain[3], coll_gain[3];
    uint32_t sp_count[3], coll_count[3];
    uint32_t full_count, full_sat_count;
    float full_ratio, full_max_rate;
    uint16_t releases, big_rebounds;
    float mean_rebound, mean_overshoot, mean_counter, mean_iterm;
    uint32_t shake_count;
    float shake_rms;
    float track_rms, hold_err_rms, cw_rebound, ccw_rebound, cross_couple;
    float coll_err_corr, coll_iterm_corr, cyc_yaw_corr;
    uint16_t cw_releases, ccw_releases;
} SimTuneAdvisorAxis;

typedef struct SimTuneAdvisorSnapshot {
    uint64_t airframe_generation;
    uint32_t valid_samples;
    bool collecting, has_tune;
    uint8_t pid_profile, rate_profile; // One-based, like SimActuatorOut.
    uint16_t P[3], F[3], B[3];
    uint16_t I[3], D[3], O[2];
    uint8_t gyro_cutoff[3], dterm_cutoff[3], bterm_cutoff[3];
    int8_t rotation_sign;
    uint8_t yaw_cw_stop_gain;
    uint8_t yaw_ccw_stop_gain;
    uint8_t yaw_collective_ff_gain;
    uint8_t yaw_cyclic_ff_gain;
    uint8_t yaw_inertia_precomp_gain;
    uint8_t pitch_collective_ff_gain;
    uint8_t cross_coupling_gain;
    uint8_t cross_coupling_ratio;
    uint8_t relax_type, relax_cutoff[3], rates_type, rc_rate[3], s_rate[3];
    uint8_t cyclic_polar, cyclic_ring;
    SimTuneAdvisorAxis axis[3];
} SimTuneAdvisorSnapshot;

// FRD body axes. Signed sticks and aux in [-1,1], throttle in [0,1].
typedef struct SimRcInput {
    float roll, pitch, yaw, collective, throttle, aux[12];
} SimRcInput;

typedef struct SimImuState {
    float gyro_rad_s[3], accel_m_s2[3]; // specific force, stationary Z = -g
    float quat_ned[4]; // body to NED, wxyz
    float main_rpm, tail_rpm;
    float esc_voltage_v, esc_current_a, esc_mah, esc_temp_c;
    float bec_voltage_v;
    float altitude_m, vario_m_s; // AGL and climb rate, positive up
    float esc_pwm_pct, esc_throttle_pct, motor_temp_c, bec_current_a;
    uint32_t esc_status;
    int32_t pack_cells; // Effective simulated pack, independent of the saved RF profile.
} SimImuState;

typedef struct SimActuatorOut {
    float cyclic_servo[3], tail_servo; // pulse widths in us
    float tail_reverse_mid_us; // zero for normal virtual linkage
    int rf_ccw_yaw; // Rotorflight actuator to FRD conversion
    float gov_request_rpm, gov_setpoint_rpm, gov_load_ff, gov_limit;
    float esc_throttle; // normalized
    float tail_mid_us, tail_rate_hz, tail_speed_rpm;
    int pid_profile, rate_profile; // one-based Rotorflight selections
    int battery_cell_count, battery_capacity_mah; // zero inherits model values
    float main_gear_ratio, tail_gear_ratio; // pinion/main and tail/head, unity inherits model
    int main_motor_poles, tail_motor_poles; // 0 or 2 inherits model
} SimActuatorOut;

typedef enum SimDamageFlags {
    TAIL_BLADES_BROKEN = 1 << 0,
    SKIDS_BROKEN = 1 << 1,
    CATASTROPHIC_CRASH = 1 << 2
} SimDamageFlags;

typedef struct SimImpactMotion {
    double velocity_ned_m_s[3];
    float gyro_rad_s[3];
} SimImpactMotion;

typedef struct SimTelemetrySnapshot {
    uint64_t time_us;
    SimRcInput rc;
    SimImuState imu;
    SimActuatorOut actuators;
    double position_ned_m[3], velocity_ned_m_s[3];
    float command_dps[3];
    float main_rpm_ratio, blade_slap_intensity, tail_pitch_norm, motor_torque_load;
    float vortex_flutter_intensity, disk_loading_norm, airspeed_ned_m_s[3];
    float wind_ned_m_s[3];
    float ground_contact_impulse;
    float input_queue_ms;
    uint32_t clock_resyncs;
    float collective_deg, cyclic_lat_deg, cyclic_lon_deg, flap_cone_deg;
    float servo_angle_rad[4]; // S1, S2, S3, tail
    float swash_heave_m, swash_pitch_rad, swash_roll_rad;
    float rotor_azimuth_rad, tail_rotor_azimuth_rad; // rotor phases at the physics tick
    float flap_pitch_rad, flap_roll_rad, flap_cone_rad;
    float blade_phase_offset_rad; // mechanical advance relative to nominal
    float blade_feather_rad[2]; // Blade_1 at rotor_azimuth_rad; Blade_2 opposite
    float tail_pitch_rad, tail_slider_pos_m;
    float skid_compression_m[4]; // FL, FR, RL, RR for the helicopter
    float skid_flex_travel_m;
    double terrain_elevation_m;
    bool training_active, training_touchdown;
    double touchdown_vsi, touchdown_distance;
    float receiver_us[13]; // roll, pitch, yaw, collective, throttle, AUX1–8
    bool receiver_valid, armed;
    bool kevin_head;
    int32_t head_mode; // 0 default, 1 hinged, 2..5 tests C-F, 6 reserved, 7 H hard, 8 I medium, 9 J flex
    float flex_peak_m, flex_mean_m, flex_torsion_deg, flex_aoa_delta_deg, flex_inflow_delta_m_s, flex_osc_rms_m_s;
    int32_t kevin_bank; // 0 = Rotorflight, 1..3 = KevinDRC Stratos
    int32_t controller_target_rpm;
    char arm_block[32];
    int32_t airframe_mode;
    uint64_t airframe_generation;
    uint64_t reboot_count;
    bool waiting_for_msp;
    uint64_t airframe_request_id;
    float motor_rpm[4];
    uint32_t damage_flags;
    uint64_t crash_time_us;
    SimImpactMotion impact;
    bool package_model;
    double cg_height_agl_m;
} SimTelemetrySnapshot;
