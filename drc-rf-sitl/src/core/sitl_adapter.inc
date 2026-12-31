// Included in the SITL board translation unit to use its private clock and PWM state.
#include "sim_types.hpp"
#include "fc/init.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_rates.h"
#include "fc/runtime_config.h"
#include "io/serial.h"
#include "drivers/serial_tcp.h"
#include "flight/imu.h"
#include "fc/rc_modes.h"
#include "flight/motors.h"
#include "flight/servos.h"
#include "pg/governor.h"
#include "pg/telemetry.h"
#include "pg/battery.h"
#include "sensors/battery.h"
#include "telemetry/sensors.h"
#include "telemetry/smartport.h"
#include "sensors/acceleration.h"
#include "pg/accel.h"
#include "pg/pid.h"
#include "pg/pg_ids.h"
#include "pg/mixer.h"
#include "pg/blackbox.h"
#include "scheduler/scheduler.h"
#include "cli/cli.h"
#include "config/config.h"
#include "config/config_eeprom.h"
#include "flight/governor.h"
#include "flight/mixer.h"

#include "flight/pid.h"
static bool managed_usb;
static bool factory_defaults;
int drc_managed_rates(void) { return managed_usb; }
void rf_bridge_rates(float *rates) {
    for(int i=0;i<3;++i) rates[i]=pidGetSetpoint(i);
    if (managed_usb) rates[2] = -rates[2];
}
static float pulses[MAX_SUPPORTED_RC_CHANNEL_COUNT];
static bool fresh;
static bool test_profile;

static flightDynamicsTrims_t virtual_acc_trim;
static bool have_virtual_acc_trim;
void sitl_enable_managed_usb(void) { managed_usb = true; }
static int frsky_mode;
static bool arming_inhibited;
static bool single_switch;
static bool waiting_for_msp;
void sitl_msp_received(void) { waiting_for_msp = false; }
bool sitl_waiting_for_msp(void) { return waiting_for_msp; }
extern void sitl_clear_reboot_required(void);
void sitl_single_switch(bool active) { single_switch = active; }
bool sitl_single_switch_ready(void) {
    return managed_usb && !frsky_mode && single_switch && !arming_inhibited &&
           rcInput[5] >= 1500 && IS_RC_MODE_ACTIVE(BOXARM);
}

extern void sitl_set_altitude(float alt_m, float vario_m_s);
extern void sitl_enable_esc(void);
extern void sitl_update_esc(const SimImuState *, const double *);
extern bool sitl_frsky_input_waiting(void);

bool sitl_frsky_receiver(void) { return frsky_mode != 0; }

const serialPortConfig_t *sitl_frsky_config(serialPortFunction_e function)
{
    static const serialPortConfig_t sport = {.identifier = SERIAL_PORT_USART1, .functionMask = FUNCTION_TELEMETRY_SMARTPORT};
    static const serialPortConfig_t receiver = {.identifier = SERIAL_PORT_USART1, .functionMask = FUNCTION_RX_SERIAL};
    if (frsky_mode == 0 && function == FUNCTION_TELEMETRY_SMARTPORT) return &sport;
    if (frsky_mode != 0 && function == FUNCTION_RX_SERIAL) return &receiver;
    return NULL;
}

bool sitl_arming_inhibited(void) { return arming_inhibited; }
bool sitl_arm_switch_active(void) { return IS_RC_MODE_ACTIVE(BOXARM); }
void sitl_set_arming_inhibited(bool value) { arming_inhibited = value; }

void sitl_enable_test_profile(void) { test_profile = true; }

// Preserve user-selected slots and their intervals, including on older EEPROMs.
static void ensure_telemetry_sensors(const uint16_t *sensors, unsigned count)
{
    uint16_t *slots = telemetryConfigMutable()->telemetry_sensors;
    for (unsigned sensor = 0; sensor < count; ++sensor) {
        int freeSlot = -1;
        unsigned i = 0;
        for (; i < TELEM_SENSOR_SLOT_COUNT && slots[i] != sensors[sensor]; ++i) {
            if (slots[i] == TELEM_NONE && freeSlot < 0) freeSlot = i;
        }
        if (i == TELEM_SENSOR_SLOT_COUNT && freeSlot >= 0) slots[freeSlot] = sensors[sensor];
    }
}

void sitl_apply_test_profile(void)
{
    if (factory_defaults) {
        featureConfigSet(FEATURE_TELEMETRY | FEATURE_ESC_SENSOR);
        if (!batteryConfig()->batteryCapacity[0]) {
            batteryConfigMutable()->smartfuel_mode = SMARTFUEL_MODE_COMBINED;
        }
        const uint16_t defaultSensors[] = {
            TELEM_ESC1_VOLTAGE, TELEM_ESC1_CURRENT, TELEM_ESC1_CAPACITY,
            TELEM_ESC1_ERPM, TELEM_ESC2_ERPM, TELEM_ESC1_TEMP1, TELEM_ESC1_BEC_VOLTAGE,
            TELEM_ESC_TEMP, TELEM_MCU_TEMP, TELEM_MODEL_ID, TELEM_ALTITUDE,
            TELEM_VARIOMETER, TELEM_BEC_VOLTAGE, TELEM_BATTERY_CHARGE_LEVEL,
            TELEM_ESC1_POWER, TELEM_ESC1_THROTTLE, TELEM_ESC1_TEMP2,
            TELEM_ESC1_BEC_CURRENT, TELEM_ESC1_STATUS, TELEM_BATTERY_CELL_VOLTAGE
        };
        ensure_telemetry_sensors(defaultSensors, ARRAYLEN(defaultSensors));
    }

    const uint16_t coreSimSensors[] = {
        TELEM_BATTERY_VOLTAGE, TELEM_BATTERY_CURRENT, TELEM_BATTERY_CONSUMPTION,
        TELEM_BATTERY_CHARGE_LEVEL, TELEM_BATTERY_CELL_VOLTAGE,
        TELEM_THROTTLE_CONTROL, TELEM_ESC1_THROTTLE, TELEM_ESC1_POWER,
        TELEM_ESC1_TEMP1, TELEM_ESC1_TEMP2, TELEM_ESC_TEMP, TELEM_MCU_TEMP,
        TELEM_BEC_VOLTAGE, TELEM_ESC1_BEC_VOLTAGE, TELEM_ESC1_BEC_CURRENT,
        TELEM_HEADSPEED, TELEM_ALTITUDE, TELEM_VARIOMETER,
        TELEM_MODEL_ID, TELEM_FLIGHT_MODE, TELEM_ARMING_FLAGS,
        TELEM_ARMING_DISABLE_FLAGS, TELEM_RESCUE_STATE, TELEM_GOVERNOR_STATE,
        TELEM_PID_PROFILE, TELEM_RATES_PROFILE, TELEM_BATTERY_PROFILE,
        TELEM_ADJFUNC, TELEM_SYSTEM_STATUS, TELEM_SYSTEM_CONFIG
    };
    ensure_telemetry_sensors(coreSimSensors, ARRAYLEN(coreSimSensors));
    if (frsky_mode == 0) featureConfigSet(FEATURE_TELEMETRY);

    if (!motorConfig()->motorPoleCount[0]) motorConfigMutable()->motorPoleCount[0] = 2;
    featureConfigClear(FEATURE_RX_PPM | FEATURE_RX_PARALLEL_PWM | FEATURE_RX_MSP | FEATURE_RX_SPI | FEATURE_RX_SERIAL);
    if (frsky_mode != 0) {
        featureConfigSet(FEATURE_RX_SERIAL);
        rxConfigMutable()->serialrx_provider = frsky_mode == 2 ? SERIALRX_FPORT : SERIALRX_FBUS;
        for (int i = 0; i < SERIAL_PORT_COUNT; ++i)
            serialConfigMutable()->portConfigs[i].functionMask &= ~FUNCTION_RX_SERIAL;
        // Reserve TCP 5763 for the legacy receiver stream.
        serialFindPortConfigurationMutable(SERIAL_PORT_USART3)->functionMask = FUNCTION_NONE;
    } else featureConfigSet(FEATURE_RX_MSP);
    featureInit();
    if (managed_usb && factory_defaults) {
        // Reset hardware routing only. Preserve RF servo calibration, travel,
        // mixer limits, geometry, trims and response for each helicopter.
        const pgn_t hardware[] = {PG_RX_CONFIG, PG_MOTOR_CONFIG,
            PG_SERVO_CONFIG, PG_GENERIC_MIXER_RULES};
        for (unsigned i = 0; i < ARRAYLEN(hardware); ++i) {
            const pgRegistry_t *group = pgFind(hardware[i]);
            if (group) pgReset(group);
        }
        mixerConfigMutable()->swash_type = SWASH_TYPE_120;
        mixerConfigMutable()->tail_rotor_mode = TAIL_MODE_VARIABLE;
        rcControlsConfigMutable()->rc_center = 1500;
        rcControlsConfigMutable()->rc_deflection = 500;
        rcControlsConfigMutable()->rc_min_throttle = 0; // RF derives an off zone below 1050 us
        rcControlsConfigMutable()->rc_max_throttle = 0;
        // pgReset uses generic defaults. SITL's frequency sensor expects
        // the virtual two-pole motor from target/SITL/config.c.
        motorConfigMutable()->motorPoleCount[0] = 2;
        // Bootstrap a factory mixer once. Installed models use their own
        // calibrated rates. A reversed cyclic feedback axis is unstable.
        const unsigned channels[] = {MIXER_IN_STABILIZED_ROLL, MIXER_IN_STABILIZED_PITCH,
            MIXER_IN_STABILIZED_YAW, MIXER_IN_STABILIZED_COLLECTIVE};
        bool factory = true;
        for (int i=0;i<4;++i) factory &= mixerInputs(channels[i])->rate == 250;
        for (int i=0;i<4;++i) {
            mixerInput_t *channel = mixerInputsMutable(channels[i]);
            if (factory || !channel->rate) channel->rate = i==2 ? 500 : 1000;
            if (i!=2 && channel->rate<0) channel->rate = -channel->rate;
        }
        if (!isModeActivationConditionPresent(BOXARM)) {
            for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; ++i) {
                modeActivationCondition_t *mode = modeActivationConditionsMutable(i);
                if (isRangeUsable(&mode->range) || mode->linkedTo) continue;
                *mode = (modeActivationCondition_t){
                    .modeId = BOXARM, .auxChannelIndex = 0, .range = {75, 110}
                };
                break;
            }
        }
        analyzeModeActivationConditions();
        featureConfigSet(FEATURE_GOVERNOR | FEATURE_FREQ_SENSOR);
        featureInit();
        if (governorConfig()->gov_mode == GOV_MODE_NONE) {
            governorConfigMutable()->gov_mode = GOV_MODE_ELECTRIC;
            governorConfigMutable()->gov_startup_time = 15;
            governorConfigMutable()->gov_spoolup_time = 25;
            for (int i = 0; i < PID_PROFILE_COUNT; ++i)
                if (pidProfiles(i)->governor.headspeed == 1000)
                    pidProfilesMutable(i)->governor.headspeed = 2000;
        }
    }
    // Use the same 120-degree mechanical calibration for the regression rig.
    if (!test_profile) return;
    mixerInputsMutable(MIXER_IN_STABILIZED_ROLL)->rate = 1000;
    mixerInputsMutable(MIXER_IN_STABILIZED_PITCH)->rate = 1000;
    *modeActivationConditionsMutable(0) = (modeActivationCondition_t){
        .modeId = BOXARM, .auxChannelIndex = 0, .range = {50, 110}
    };
    *modeActivationConditionsMutable(1) = (modeActivationCondition_t){
        .modeId = BOXANGLE, .auxChannelIndex = 1, .range = {50, 110}
    };

    mixerInputsMutable(MIXER_IN_STABILIZED_COLLECTIVE)->rate = 1000;
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_NONE;
    featureConfigSet(FEATURE_GOVERNOR | FEATURE_FREQ_SENSOR);
    featureInit();
    governorConfigMutable()->gov_mode = GOV_MODE_ELECTRIC;
    governorConfigMutable()->gov_startup_time = 15;
    governorConfigMutable()->gov_spoolup_time = 25;
    for (int i = 0; i < PID_PROFILE_COUNT; ++i)
        pidProfilesMutable(i)->governor.headspeed = 2000;
}

static float readPulse(const rxRuntimeState_t *state, uint8_t channel)
{
    return channel < MAX_SUPPORTED_RC_CHANNEL_COUNT ? pulses[channel] : 1500;
}

static uint8_t readFrame(rxRuntimeState_t *state)
{
    if (!fresh) return RX_FRAME_PENDING;
    fresh = false;
    return RX_FRAME_COMPLETE;
}

void sitl_stop(void)
{
    if (!bridgeTcpStarted) return;
    __atomic_store_n(&workerRunning, false, __ATOMIC_RELEASE);
    pthread_join(tcpWorker, NULL);
    bridgeTcpStarted = 0;
}

static void install_rx_hooks(void)
{
    if (frsky_mode == 0) {
        rxRuntimeState.rxProvider = RX_PROVIDER_MSP;
        rxRuntimeState.rcReadRawFn = readPulse;
        rxRuntimeState.rcFrameStatusFn = readFrame;
    }
}

int sitl_start(const char *path, bool embedded, int receiver_mode)
{
    strcpy(bridgePath, path);
    bridgeEmbedded = embedded;
    frsky_mode = receiver_mode;
    sitl_enable_esc();
    if (embedded) {
        if (setjmp(bridgeJump) != 0) {
            sitl_stop();
            return -1;
        }
    }
    FILE *existing = fopen(path, "rb");
    factory_defaults = !existing;
    if (existing) fclose(existing);
    bridgeResetRequested = 0;
    single_switch = false;
    waiting_for_msp = false;
    arming_inhibited = false;
    __atomic_store_n(&workerRunning, true, __ATOMIC_RELEASE);
    init();
    // This task also detects pack presence when beeper/OSD alerts are off.
    setTaskEnabled(TASK_BATTERY_ALERTS, true);
    // init() saved generic defaults before the simulator's factory hook.
    if (factory_defaults && managed_usb) writeEEPROM();
    factory_defaults = false;
    if ((test_profile || managed_usb) && !accHasBeenCalibrated()) accStartCalibration();
    install_rx_hooks();
    __atomic_store_n(&lockstepStarted, true, __ATOMIC_RELEASE);
    return 0;
}

int sitl_stop_reason(void) { return bridgeResetRequested; }

void sitl_refresh_smartport_sensors(void);
void sitl_disconnect_msp_clients(void);

static void refresh_loaded_config(void)
{
    sitl_apply_test_profile();
    // All packages share one simulated IMU. Reuse its completed native calibration.
    if (managed_usb && !accHasBeenCalibrated()) {
        if (have_virtual_acc_trim) accelerometerConfigMutable()->accZero = virtual_acc_trim;
        else accStartCalibration();
    }
    analyzeModeActivationConditions();
    batteryInit();
    mixerInit();
    motorInit();
    servoInit();
    rpmSourceInit();
    const uint8_t configuredMode = governorConfig()->gov_mode;
    if (!featureIsEnabled(FEATURE_GOVERNOR)) governorConfigMutable()->gov_mode = GOV_MODE_NONE;
    governorInit(currentPidProfile);
    governorConfigMutable()->gov_mode = configuredMode;
    // motorInit resets the SITL PWM device. Complete the same device startup
    // as fc/init.c after every package switch. ARM still gates motor output.
    motorPostInit();
    motorEnable();
    legacySensorInit();
    sitl_refresh_smartport_sensors();
    install_rx_hooks();
}

bool sitl_select_eeprom(const char *path, bool fresh)
{
    if (cliMode || ARMING_FLAG(ARMED)) return false;
    if (managed_usb && accHasBeenCalibrated()) {
        virtual_acc_trim = accelerometerConfig()->accZero;
        have_virtual_acc_trim = true;
    }
    char previous[sizeof bridgePath];
    strcpy(previous, bridgePath);
    if (setjmp(bridgeJump) != 0) {
        factory_defaults = false;
        strcpy(bridgePath, previous);
        eepromUnlocked = false;
        return false;
    }
    strcpy(bridgePath, path);
    if (fresh) {
        memset(eepromData, 0, sizeof eepromData);
        eepromUnlocked = false;
        resetConfig();
        featureInit();
        factory_defaults = true;
        refresh_loaded_config();
        factory_defaults = false;
        return true;
    }
    // readEEPROM decodes the RAM image. Read the selected file explicitly
    // since the normal startup file read only happens in initEEPROM().
    uint8_t image[sizeof eepromData];
    FILE *file = fopen(path, "rb");
    bool complete = false;
    if (file) {
        complete = fread(image, 1, sizeof image, file) == sizeof image &&
                   fgetc(file) == EOF && !ferror(file);
        fclose(file);
    }
    if (complete) {
        memcpy(eepromData, image, sizeof image);
        eepromUnlocked = false;
    }
    if (complete && isEEPROMVersionValid() && isEEPROMStructureValid() && readEEPROM()) {
        refresh_loaded_config();
        return true;
    }
    strcpy(bridgePath, previous);
    return false;
}

bool sitl_commit_eeprom(void)
{
    if (cliMode || ARMING_FLAG(ARMED)) return false;
    if (setjmp(bridgeJump) != 0) {
        eepromUnlocked = false;
        return false;
    }
    sitl_apply_test_profile();
    writeEEPROM();
    if (!readEEPROM()) return false;
    refresh_loaded_config();
    return true;
}

void sitl_suspend_flight(void)
{
    if (ARMING_FLAG(ARMED)) disarm(DISARM_REASON_SWITCH);
    setArmingDisabled(ARMING_DISABLED_ARM_SWITCH);
}

bool sitl_soft_reboot(void)
{
    sitl_suspend_flight();
    bridgeResetRequested = 0;
    cliMode = false;
    unsetArmingDisabled(ARMING_DISABLED_CLI);
    fresh = false;
    // Reuse the checked file reload without restarting the TCP worker.
    char path[sizeof bridgePath];
    strcpy(path, bridgePath);
    if (!sitl_select_eeprom(path, false)) return false;
    sitl_disconnect_msp_clients();
    sitl_clear_reboot_required();
    waiting_for_msp = true;
    return true;
}

void sitl_read_receiver(float *out, bool *valid, bool *armed, char *block)
{
    *valid = rxIsReceivingSignal();
    *armed = ARMING_FLAG(ARMED);
    const unsigned flags = getArmingDisableFlags();
    const char *reason = flags ? armingDisableFlagNames[__builtin_ctz(flags)] : "";
    snprintf(block, 32, "%s", reason ? reason : "");
    for (int i = 0; i < 13; ++i)
        out[i] = (i < rxRuntimeState.channelCount) ? rcInput[i] : 1000;
}

float sitl_sync_motors(void);
void sitl_sync_battery(void);
void sitl_sync_pack_cells(int cells, float voltage);

void sitl_tick(uint32_t dt, const float *rc, bool rc_valid, const SimImuState *imu, SimActuatorOut *out)
{
    // Firmware reset paths assume they cannot return to CLI/MSP. Escape only
    // across Rotorflight C frames on the simulation thread.
    if (bridgeEmbedded) {
        switch (setjmp(bridgeJump)) {
            case 1: bridgeResetRequested = 1; return;
            case 2: bridgeResetRequested = 2; return;
            default: break;
        }
    }
    __atomic_add_fetch(&simClockNs, (uint64_t)dt * 1000, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < MIN(17, MAX_SUPPORTED_RC_CHANNEL_COUNT); ++i) {
        unsigned slot = i < RX_MAPPABLE_CHANNEL_COUNT ? rxConfig()->rcmap[i] : i;
        if (slot < MAX_SUPPORTED_RC_CHANNEL_COUNT) pulses[slot] = rc[i];
    }
    fresh = rc_valid;
    if (frsky_mode != 0) tcpProcessRxCallbacks();
    if (imu->quat_ned[0] || imu->quat_ned[1] || imu->quat_ned[2] || imu->quat_ned[3])
        imuSetAttitudeQuat(imu->quat_ned[0], imu->quat_ned[1], imu->quat_ned[2], imu->quat_ned[3]);
    const float *g = imu->gyro_rad_s, *a = imu->accel_m_s2;
    const float scale = GYRO_SCALE * RAD2DEG;
    if (fakeGyroDev) fakeGyroSet(fakeGyroDev, constrain(g[0]*scale,-32767,32767),
        constrain(g[1]*scale,-32767,32767), constrain((managed_usb ? -g[2] : g[2])*scale,-32767,32767));
    if (fakeAccDev) fakeAccSet(fakeAccDev, constrain(-a[0]*ACC_SCALE,-32767,32767),
        constrain(-a[1]*ACC_SCALE,-32767,32767), constrain(-a[2]*ACC_SCALE,-32767,32767));
    sitl_set_altitude(imu->altitude_m, imu->vario_m_s);
    const float mcu_temp_c = 28.0f + fmaxf(0.0f, (imu->esc_temp_c - 25.0f) * 0.35f);
    fdm_packet packet = {
        .vbat = imu->esc_voltage_v, .ibat = imu->esc_current_a,
        .vbec = imu->bec_voltage_v, .vbus = 5.0f,
        .mcu_vref = 3.3f, .mcu_temp = mcu_temp_c
    };
    sitl_sync_battery();
    sitl_sync_pack_cells(imu->pack_cells, imu->esc_voltage_v);
    const float tailRatio = sitl_sync_motors();
    const float ratios[] = {getMainGearRatio(), getTailGearRatio()};
    const float rpm[] = {imu->main_rpm, imu->tail_rpm};
    for (int i = 0; i < 2; ++i)
        if (ratios[i] > 0) packet.motor_erpm[i] = rpm[i] * MAX(1, motorConfig()->motorPoleCount[i]/2) / ratios[i];
    // PACK includes the MCU and rail fields as well as battery voltage/current.
    updateFdmTail(&packet, FDM_PACKET_SIZE_PACK);
    sitl_update_esc(imu, packet.motor_erpm);
    // A physical S.Port poll needs a prompt turn-around, independent of the
    // low-priority telemetry task's regular cadence.
    if (frsky_mode == 0 && sitl_frsky_input_waiting()) handleSmartPortTelemetry(micros());
    // Each pass runs at most one background task. Only the first can run a due gyro.
    for (int i = 0; i < 8 && !bridgeResetRequested; ++i) scheduler();
    refreshPwmPacket(motorIsEnabled());
    for (int i = 0; i < 3; ++i) {
        float pulse = pwmPkt.servo[i];
        if (managed_usb && pulse>0 && (servoParams(i)->flags & SERVO_FLAG_REVERSED))
            pulse = 2.f*servoParams(i)->mid - pulse;
        out->cyclic_servo[i] = pulse;
    }
    // RF gyro yaw is CCW positive. Pair the sensor conversion with the
    // virtual linkage conversion so the gyro still opposes disturbances.
    out->rf_ccw_yaw = managed_usb;
    const servoParam_t *tail = servoParams(3);
    out->tail_mid_us = tail->mid;
    out->tail_rate_hz = tail->rate;
    out->tail_speed_rpm = imu->tail_rpm;
    out->tail_servo = pwmPkt.servo[3];
    // A live negative SY rate also reverses the virtual tail linkage.
    // Decode the two independent reversals exactly once at the plant.
    const bool tailReversed = (servoParams(3)->flags & SERVO_FLAG_REVERSED) != 0;
    const bool mixerReversed = mixerInputs(MIXER_IN_STABILIZED_YAW)->rate < 0;
    out->tail_reverse_mid_us = managed_usb && (tailReversed != mixerReversed)
        ? servoParams(3)->mid : 0;
    // On the bench, show the RC commands used by the Rates preview.
    // RF arming wiggles and disarmed passthrough do not represent flight.
    if (managed_usb && rc_valid && !ARMING_FLAG(ARMED) && imu->main_rpm < 50) {
        const float roll = getRcDeflection(0);
        const float pitch = -getRcDeflection(1);
        // Preview a unit yaw demand through the same SY limits, calibration
        // and center trim as the variable-pitch tail in flight.
        const mixerInput_t *sy = mixerInputs(MIXER_IN_STABILIZED_YAW);
        const float demand = fminf(sy->max, fmaxf(sy->min, -1000.f*getRcDeflection(2)));
        const float yaw = (demand*.001f*sy->rate + mixerConfig()->tail_center_trim)*.001f;
        // Follow the active Rates curve and SC limits without arming wiggles.
        const mixerInput_t *sc = mixerInputs(MIXER_IN_STABILIZED_COLLECTIVE);
        const float requested = applyRatesCurve(FD_COLL, getRcDeflection(3));
        const float collective = fminf(sc->max, fmaxf(sc->min, requested)) * .001f;
        const float center = 1500.f + .25f * collective * sc->rate;
        out->cyclic_servo[0] = center - 500.f*pitch;
        out->cyclic_servo[1] = center + 250.f*pitch + 433.0127f*roll;
        out->cyclic_servo[2] = center + 250.f*pitch - 433.0127f*roll;
        const float shaft = tailReversed ? -yaw : yaw;
        const float offset = shaft*(shaft>0 ? tail->rpos : tail->rneg);
        out->tail_servo = tail->mid + constrainf(offset,tail->min,tail->max);
    }
    govLogData_t governorLog = {0};
    getGovernorLogData(&governorLog);
    out->pid_profile = getCurrentPidProfileIndex()+1;
    out->rate_profile = getCurrentControlRateProfileIndex()+1;
    const uint8_t batProfile = batteryConfig()->batteryProfile;
    out->battery_cell_count = batteryConfig()->batteryCellCount[batProfile];
    out->battery_capacity_mah = batteryConfig()->batteryCapacity[batProfile];
    out->main_gear_ratio = getMainGearRatio();
    out->tail_gear_ratio = tailRatio;
    out->main_motor_poles = motorConfig()->motorPoleCount[0];
    out->tail_motor_poles = motorConfig()->motorPoleCount[1];
    out->gov_request_rpm = governorConfig()->gov_mode >= GOV_MODE_ELECTRIC ? governorLog.requestHS : 0;
    out->gov_setpoint_rpm = governorConfig()->gov_mode >= GOV_MODE_ELECTRIC ? governorLog.targetHS : 0;
    out->gov_load_ff = 0;
    out->gov_limit = 1;
    if (out->gov_request_rpm>0 && getGovernorState()==GOV_STATE_ACTIVE && ARMING_FLAG(ARMED)) {
        out->gov_load_ff = constrainf(currentPidProfile->governor.f_gain / 10.f,0,1);
        out->gov_limit = constrainf(currentPidProfile->governor.max_throttle / 100.f,0,1);
    }
    out->esc_throttle = ARMING_FLAG(ARMED) ? pwmPkt.motor_speed[0] : 0.0f;
}








