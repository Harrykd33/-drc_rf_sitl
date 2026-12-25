#pragma once
#include "sim_types.hpp"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
// One firmware instance per process. Call on the simulation thread.
// Returns zero on successful initialization.
int rf_bridge_init(const char *eeprom_path);
void rf_bridge_rates(float *rates);
void rf_bridge_read_tune_advisor(SimTuneAdvisorSnapshot *out);
void rf_bridge_clear_tune_advisor(void);
void rf_bridge_set_rc(const SimRcInput *rc);
void rf_bridge_set_rc_valid(bool valid);
void rf_bridge_step(uint32_t dt_us, const SimImuState *imu, SimActuatorOut *out);
// Runs on the simulation thread. Returns 0 on success, 1 on rejected
// commands or a busy/armed controller, and 2 if the output was truncated.
int rf_bridge_exec_cli(const char *commands_text, char *out_response, size_t max_len);
#ifdef __cplusplus
}
// Opt in before initialization. Used by the headless flight verification only.
void rf_bridge_use_hover_test_profile();
void rf_bridge_use_managed_usb();
enum class FrskyProtocol { SmartPort, Fbus, Fport };
int rf_bridge_init_embedded(const char *eeprom_path, FrskyProtocol protocol = FrskyProtocol::SmartPort);
void rf_bridge_read_receiver(SimTelemetrySnapshot& snapshot);
void rf_bridge_suspend_flight();
bool rf_bridge_soft_reboot();
void rf_bridge_single_switch(bool active);
void rf_bridge_set_arming_inhibited(bool inhibited);
bool rf_bridge_arm_switch_active();
bool rf_bridge_select_eeprom(const char *path, bool fresh);
bool rf_bridge_commit_eeprom();
int rf_bridge_stop_reason(); // 0 running, 1 reboot requested, 2 fatal firmware error
void rf_bridge_shutdown();
#endif
