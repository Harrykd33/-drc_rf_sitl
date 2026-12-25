#include "rf_bridge.hpp"
#include "host_serial.hpp"
#include <algorithm>
#include <atomic>
#include <cstring>

extern "C" {
#include "flight/tune_advisor.h"
int sitl_start(const char *, bool embedded, int receiver_mode);
void sitl_read_receiver(float *, bool *, bool *, char *);
void sitl_suspend_flight();
bool sitl_soft_reboot();
bool sitl_waiting_for_msp();
void sitl_single_switch(bool);
void sitl_set_arming_inhibited(bool);
bool sitl_arm_switch_active();
int sitl_cli_capture(const char *, char *, size_t);
bool sitl_select_eeprom(const char *, bool);
bool sitl_commit_eeprom();
int sitl_stop_reason();
void sitl_stop();
void sitl_tick(uint32_t, const float *, bool, const SimImuState *, SimActuatorOut *);
void sitl_enable_test_profile();
void sitl_enable_managed_usb();
}

static std::atomic_flag claimed;
static bool ready;
static SimRcInput sticks{};
static bool sticks_valid = true;

void rf_bridge_clear_tune_advisor() {
    if (ready) tuneAdvisorReset();
}

void rf_bridge_read_tune_advisor(SimTuneAdvisorSnapshot *out) {
    if (!out) return;
    *out = {};
    if (!ready) return;
    static_assert(XYZ_AXIS_COUNT == 3 && TA_SP_BAND_COUNT == 3 && TA_COLL_BAND_COUNT == 3 && TA_SAMPLE_HZ == 100);
    tuneAdvisorTune_t tune{};
    out->has_tune = tuneAdvisorGetTune(&tune);
    if (!out->has_tune) tuneAdvisorReadTune(&tune);
    out->valid_samples = tuneAdvisorGetValidSamples();
    out->collecting = tuneAdvisorIsCollecting();
    out->pid_profile = tune.pidProfile + 1;
    out->rate_profile = tune.rateProfile + 1;
    out->rotation_sign = tune.rotationSign;
    out->yaw_cw_stop_gain = tune.yawCwStopGain;
    out->yaw_ccw_stop_gain = tune.yawCcwStopGain;
    out->yaw_collective_ff_gain = tune.yawCollectiveFfGain;
    out->yaw_cyclic_ff_gain = tune.yawCyclicFfGain;
    out->yaw_inertia_precomp_gain = tune.yawInertiaPrecompGain;
    out->pitch_collective_ff_gain = tune.pitchCollectiveFfGain;
    out->cross_coupling_gain = tune.crossCouplingGain;
    out->cross_coupling_ratio = tune.crossCouplingRatio;
    out->relax_type = tune.relaxType;
    out->rates_type = tune.ratesType;
    out->cyclic_polar = tune.cyclicPolar;
    out->cyclic_ring = tune.cyclicRing;
    for (int i = 0; i < 3; ++i) {
        out->I[i] = tune.I[i];
        out->D[i] = tune.D[i];
        out->gyro_cutoff[i] = tune.gyroCutoff[i];
        out->dterm_cutoff[i] = tune.dtermCutoff[i];
        out->bterm_cutoff[i] = tune.btermCutoff[i];
        if (i < 2) out->O[i] = tune.O[i];
        out->P[i] = tune.P[i];
        out->F[i] = tune.F[i];
        out->B[i] = tune.B[i];
        out->relax_cutoff[i] = tune.relaxCutoff[i];
        out->rc_rate[i] = tune.rcRate[i];
        out->s_rate[i] = tune.sRate[i];
        tuneAdvisorAxis_t a{};
        tuneAdvisorGetAxis(i, &a);
        auto& axis = out->axis[i];
        axis.track_rms = a.trackRms;
        axis.hold_err_rms = a.holdErrRms;
        axis.cw_rebound = a.cwRebound;
        axis.ccw_rebound = a.ccwRebound;
        axis.cross_couple = a.crossCouple;
        axis.coll_err_corr = a.collErrCorr;
        axis.coll_iterm_corr = a.collItermCorr;
        axis.cyc_yaw_corr = a.cycYawCorr;
        axis.cw_releases = a.cwReleases;
        axis.ccw_releases = a.ccwReleases;
        axis.ff_count = a.ffCount;
        axis.ff_gain = a.ffGain;
        axis.ff_corr = a.ffCorr;
        axis.ff_lag_ms = a.ffLagMs;
        for (int band = 0; band < 3; ++band) {
            axis.sp_gain[band] = a.spBand[band].gain;
            axis.sp_count[band] = a.spBand[band].count;
            axis.coll_gain[band] = a.collBand[band].gain;
            axis.coll_count[band] = a.collBand[band].count;
        }
        axis.full_count = a.fullCount;
        axis.full_sat_count = a.fullSatCount;
        axis.full_ratio = a.fullRatio;
        axis.full_max_rate = a.fullMaxRate;
        axis.releases = a.releases;
        axis.big_rebounds = a.bigRebounds;
        axis.mean_rebound = a.meanRebound;
        axis.mean_overshoot = a.meanOvershoot;
        axis.mean_counter = a.meanCounter;
        axis.mean_iterm = a.meanIterm;
        axis.shake_count = a.shakeCount;
        axis.shake_rms = a.shakeRms;
    }
}

void rf_bridge_use_managed_usb() {
    if (!ready) sitl_enable_managed_usb();
}

void rf_bridge_use_hover_test_profile() {
    if (!ready) sitl_enable_test_profile();
}

static int start(const char *path, bool embedded, FrskyProtocol protocol) {
    if (!path || !*path || std::strlen(path) >= 4096 || claimed.test_and_set()) return -1;
    if (sitl_start(path, embedded, static_cast<int>(protocol))) return -1;
    ready = true;
    return 0;
}

int rf_bridge_init(const char *path) { return start(path, false, FrskyProtocol::SmartPort); }
int rf_bridge_init_embedded(const char *path, FrskyProtocol protocol) { return start(path, true, protocol); }
void rf_bridge_read_receiver(SimTelemetrySnapshot& snapshot) {
    sitl_read_receiver(snapshot.receiver_us, &snapshot.receiver_valid, &snapshot.armed, snapshot.arm_block);
    snapshot.waiting_for_msp = sitl_waiting_for_msp();
}
void rf_bridge_suspend_flight() { if (ready) sitl_suspend_flight(); }
bool rf_bridge_soft_reboot() { return ready && sitl_soft_reboot(); }
void rf_bridge_single_switch(bool active) { if (ready) sitl_single_switch(active); }
void rf_bridge_set_arming_inhibited(bool inhibited) { if (ready) sitl_set_arming_inhibited(inhibited); }
bool rf_bridge_arm_switch_active() { return ready && sitl_arm_switch_active(); }
bool rf_bridge_select_eeprom(const char *path, bool fresh) {
    return ready && path && *path && std::strlen(path) < 4096 && sitl_select_eeprom(path, fresh);
}
bool rf_bridge_commit_eeprom() { return ready && sitl_commit_eeprom(); }
int rf_bridge_exec_cli(const char *commands, char *response, size_t capacity) {
    if (!response || !capacity) return 1;
    response[0] = '\0';
    return ready && commands ? sitl_cli_capture(commands, response, capacity) : 1;
}
int rf_bridge_stop_reason() { return sitl_stop_reason(); }

void rf_bridge_shutdown() {
    if (ready) sitl_stop();
    disconnect_host_serial();
    ready = false;
    claimed.clear();
}

void rf_bridge_set_rc(const SimRcInput *rc) {
    if (rc) sticks = *rc;
}

void rf_bridge_set_rc_valid(bool valid) { sticks_valid = valid; }

void rf_bridge_step(uint32_t dt, const SimImuState *imu, SimActuatorOut *out) {
    if (!out) return;
    *out = {};
    if (!ready || !dt || !imu) return;
    auto pulse = [](float x) { return 1500.f + 500.f * std::clamp(x, -1.f, 1.f); };
    float channels[17] = {pulse(sticks.roll), pulse(sticks.pitch), pulse(sticks.yaw),
                          pulse(sticks.collective), pulse(2 * sticks.throttle - 1)};
    std::transform(sticks.aux, sticks.aux + 12, channels + 5, pulse);
    pump_host_serial_rx();
    sitl_tick(dt, channels, sticks_valid, imu, out);
    pump_host_serial_tx();
}
