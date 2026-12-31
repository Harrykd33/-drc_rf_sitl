function(embed path)
  file(READ "${path}" body)
  get_filename_component(name "${path}" NAME)
  if(name STREQUAL "target.c")
    # All stock SITL timer pointers are null. RF limits a shared timer to
    # its slowest servo, so give Servo 4 an independent virtual timer.
    set(tail_channel ".tag = 0x14, .usageFlags = TIM_USE_SERVO")
    string(FIND "${body}" "${tail_channel}" tail_hook)
    if(tail_hook EQUAL -1)
      message(FATAL_ERROR "Rotorflight SITL servo 4 timer table changed")
    endif()
    string(REPLACE "const timerHardware_t timerHardware[" "static TIM_TypeDef drcTailTimer;\nconst timerHardware_t timerHardware[" body "${body}")
    string(REPLACE "${tail_channel}" "${tail_channel}, .tim = &drcTailTimer" body "${body}")
    string(FIND "${body}" "// Endpoints:" start)
    string(FIND "${body}" "// No RTC chip" end)
    string(SUBSTRING "${body}" 0 ${start} prefix)
    string(SUBSTRING "${body}" ${end} -1 suffix)
    set(body "${prefix}\n#ifdef USE_RTC_TIME\n${suffix}")
    string(REPLACE "static const char tmpName[] = EEPROM_FILENAME \".tmp\";" "char tmpName[4100]; snprintf(tmpName,sizeof tmpName,\"%s.tmp\",bridgePath);" body "${body}")
    string(REPLACE "EEPROM_FILENAME" "bridgePath" body "${body}")
    string(REPLACE "static void pwmCompleteMotorUpdate(void)\n{" "static void pwmCompleteMotorUpdate(void)\n{ return;" body "${body}")
    string(REPLACE "pthread_join(udpWorker, NULL);" "" body "${body}")
    string(REPLACE "static volatile bool workerRunning = true;" "static bool workerRunning = true;" body "${body}")
    string(REPLACE "while (workerRunning)" "while (__atomic_load_n(&workerRunning, __ATOMIC_ACQUIRE))" body "${body}")
    string(REPLACE "workerRunning = false;" "__atomic_store_n(&workerRunning, false, __ATOMIC_RELEASE);" body "${body}")
    string(REPLACE "    signal(SIG" "    if (!bridgeEmbedded) signal(SIG" body "${body}")
    string(REPLACE "    // Wait until tcpThread()" "    bridgeTcpStarted = 1;\n    // Wait until tcpThread()" body "${body}")
    string(REPLACE "exit(1);" "sitl_fatal_error();" body "${body}")
    string(REPLACE "void systemResetHard(void){" "void systemResetHard(void){\n    if (bridgeEmbedded) longjmp(bridgeJump, 1);" body "${body}")
    string(REPLACE "void delay(uint32_t ms) {" "void delay(uint32_t ms) { if (simLockstepActive()) { microsleep(ms * 1000); return; }" body "${body}")
    set(body "#include <setjmp.h>\n#include <stdlib.h>\nstatic char bridgePath[4096];\nstatic int bridgeEmbedded, bridgeResetRequested, bridgeTcpStarted;\nstatic jmp_buf bridgeJump;\nvoid sitl_fatal_error(void) {\n    if (bridgeEmbedded) longjmp(bridgeJump, 2);\n    exit(1);\n}\n${body}\n#include \"sitl_adapter.inc\"\n")
  elseif(name STREQUAL "serial_tcp.c")
    string(REPLACE "serial_tcp.h" "drivers/serial_tcp.h" body "${body}")
    string(REPLACE "0.0.0.0" "127.0.0.1" body "${body}")
    string(REPLACE "static const struct serialPortVTable tcpVTable;" "#include \"sitl_frsky_tcp.inc\"\nstatic const struct serialPortVTable tcpVTable;" body "${body}")
    string(REPLACE "[SERIAL_PORT_COUNT]" "[SERIAL_PORT_COUNT + 1]" body "${body}")
    string(REPLACE "id < SERIAL_PORT_COUNT" "id <= SERIAL_PORT_COUNT" body "${body}")
    string(REPLACE "    tcpDataIn(s, (uint8_t*)e->data, e->size);" "    if (s->id != SERIAL_PORT_COUNT || !sitl_host_serial_active())\n        tcpDataIn(s, (uint8_t*)e->data, e->size);" body "${body}")
    string(REPLACE "    const unsigned port = BASE_PORT + simInstancePortOffset() + id + 1;" "    const unsigned port = BASE_PORT + simInstancePortOffset() + (id == SERIAL_PORT_COUNT && sitl_frsky_receiver() ? 3 : id + 1);" body "${body}")
    string(REPLACE "    tcpDataOut(s);\n}" "    if (s->id == SERIAL_PORT_COUNT) sitl_host_serial_output(ch);\n    tcpDataOut(s);\n}" body "${body}")
    set(body "${body}\nvoid sitl_frsky_input(uint8_t *data, int size) {\n    if (tcpPortInitialized[SERIAL_PORT_COUNT]) tcpDataIn(&tcpSerialPorts[SERIAL_PORT_COUNT], data, size);\n}\nbool sitl_frsky_input_waiting(void) {\n    return tcpPortInitialized[SERIAL_PORT_COUNT] && tcpTotalRxBytesWaiting(&tcpSerialPorts[SERIAL_PORT_COUNT].port);\n}\n")
    string(APPEND body [=[
void sitl_disconnect_msp_clients(void)
{
    simDyadLock();
    // Leave the listeners and the extra FrSky UART at SERIAL_PORT_COUNT intact.
    for (int id = 0; id < SERIAL_PORT_COUNT; ++id) {
        tcpPort_t *s = &tcpSerialPorts[id];
        if (tcpPortInitialized[id] && s->conn) dyad_end(s->conn);
    }
    simDyadUnlock();
}
]=])
  elseif(name STREQUAL "smartport.c")
    # ScheduleInit retains active flags, and sensor initialization mutates intervals.
    set(hook "static void INIT_CODE initSmartPortSensors(void)\n{")
    string(FIND "${body}" "${hook}" offset)
    if(offset EQUAL -1)
      message(FATAL_ERROR "Rotorflight SmartPort initialization hook changed")
    endif()
    set(reset_table [=[
    static telemetrySensor_t defaults[ARRAYLEN(smartportTelemetrySensors)];
    static bool saved;
    if (!saved) {
        memcpy(defaults, smartportTelemetrySensors, sizeof(defaults));
        saved = true;
    } else {
        memcpy(smartportTelemetrySensors, defaults, sizeof(defaults));
    }
]=])
    string(REPLACE "${hook}" "${hook}\n${reset_table}" body "${body}")
    string(APPEND body [=[
void sitl_refresh_smartport_sensors(void)
{
#ifdef USE_TELEMETRY_SMARTPORT
    if (telemetryState != TELEMETRY_STATE_UNINITIALIZED) initSmartPortSensors();
#endif
}
]=])
  elseif(name STREQUAL "position.c")
    set(position_hook "void positionUpdate(void)\n{")
    string(FIND "${body}" "${position_hook}" position_offset)
    if(position_offset EQUAL -1)
      message(FATAL_ERROR "Rotorflight positionUpdate hook changed")
    endif()
    string(REPLACE "${position_hook}" "static bool sitlAltActive;
void sitl_set_altitude(float alt_m, float vario_m_s)
{
    sitlAltActive = true;
    alt.altitude = alt_m;
    alt.variometer = vario_m_s;
}

${position_hook}
    if (sitlAltActive) return;" body "${body}")
  elseif(name STREQUAL "adc_fake.c")
    # platform.h has already included the generated SITL target header.
    string(REPLACE "#include \"target/SITL/target.h\"" "" body "${body}")
  elseif(name STREQUAL "serial.c")
    string(REPLACE "const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)\n{" "const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)\n{\n    extern const serialPortConfig_t *sitl_frsky_config(serialPortFunction_e);\n    const serialPortConfig_t *frsky = sitl_frsky_config(function);\n    if (frsky) return frsky;" body "${body}")
    string(REPLACE "    if (!serialPortUsage || serialPortUsage->function != FUNCTION_NONE) {" "    extern const serialPortConfig_t *sitl_frsky_config(serialPortFunction_e);\n    if (identifier == SERIAL_PORT_USART1 && sitl_frsky_config(function)) {\n        serialPort_t *frsky = serTcpOpen(SERIAL_PORT_COUNT, rxCallback, rxCallbackData, baudRate, mode, options);\n        if (frsky) frsky->identifier = identifier;\n        return frsky;\n    }\n    if (!serialPortUsage || serialPortUsage->function != FUNCTION_NONE) {" body "${body}")
  elseif(name STREQUAL "motors.c")
    string(APPEND body "\n#include \"sitl_motors.inc\"\n")
  elseif(name STREQUAL "battery.c")
    # The virtual ESC is active even when the EEPROM disables physical ESC UARTs.
    string(REPLACE "featureIsEnabled(FEATURE_ESC_SENSOR)" "(featureIsEnabled(FEATURE_ESC_SENSOR) || isEscSensorActive())" body "${body}")
    set(presence "if (getBatteryProfileCellCount() != 0)")
    string(FIND "${body}" "${presence}" pos)
    if(pos EQUAL -1)
      message(FATAL_ERROR "Rotorflight battery presence hook changed")
    endif()
    string(REPLACE "${presence}" "if (sitlPackCells) batteryCellCount = sitlPackCells; else ${presence}" body "${body}")
    string(REPLACE "static uint8_t batteryCellCount;" "#include \"sensors/esc_sensor.h\"\nstatic uint8_t sitlPackCells;\nstatic uint8_t batteryCellCount;" body "${body}")
    string(APPEND body "\n#include \"sitl_battery.inc\"\n")
  elseif(name STREQUAL "esc_sensor.c")
    string(REPLACE "#include \"esc_sensor.h\"" "#include \"sensors/esc_sensor.h\"" body "${body}")
    string(REPLACE "bool isEscSensorActive(void)\n{" "#include \"sitl_esc.inc\"\nbool isEscSensorActive(void)\n{\n    if (sitlEsc) return true;" body "${body}")
    string(REPLACE "escSensorData_t * getEscSensorData(uint8_t motorNumber)\n{" "escSensorData_t * getEscSensorData(uint8_t motorNumber)\n{\n    if (sitlEsc) {\n        if (motorNumber == ESC_SENSOR_COMBINED) return &escSensorData[0];\n        return motorNumber < ARRAYLEN(escSensorData) ? &escSensorData[motorNumber] : NULL;\n    }" body "${body}")
    string(REPLACE "bool INIT_CODE escSensorInit(void)\n{" "bool INIT_CODE escSensorInit(void)\n{\n    if (sitlEsc) return true;" body "${body}")
    string(REPLACE "void escSensorProcess(timeUs_t currentTimeUs)\n{" "void escSensorProcess(timeUs_t currentTimeUs)\n{\n    if (sitlEsc) return;" body "${body}")
  elseif(name STREQUAL "pid.c")
    string(REPLACE "#include \"pid.h\"" "#include \"pg/pid.h\"" body "${body}")
    string(REPLACE "PID_PROCESS_DENOM_DEFAULT" "1" body "${body}")
  elseif(name STREQUAL "gyro_init.c")
    string(REPLACE "return mpuGyroReadRegister(&gyroDevByInstance(whichSensor)->dev, reg);" "return 0; /* no hardware registers */" body "${body}")
  elseif(name STREQUAL "fbus.c")
    # TCP batching can split a frame across several 500 us simulation ticks.
    string(REPLACE "#define FBUS_RX_TIMEOUT 120" "#define FBUS_RX_TIMEOUT 4000" body "${body}")
  elseif(name STREQUAL "mixer.c")
    # Keep explicit overrides and startup wiggles ahead of bench passthrough.
    # Only the stabilized swash and yaw mixer inputs accept sticks disarmed.
    string(REPLACE "    }\n\n    mixerApplyInputLimit(index, value);" "        else if (index >= MIXER_IN_STABILIZED_ROLL && index <= MIXER_IN_STABILIZED_COLLECTIVE && rxIsReceivingSignal()) {\n            if (index != MIXER_IN_STABILIZED_COLLECTIVE) {\n                value = getRcDeflection(index - MIXER_IN_STABILIZED_ROLL);\n                if (index == MIXER_IN_STABILIZED_YAW) value = -value;\n            }\n        }\n    }\n\n    mixerApplyInputLimit(index, value);" body "${body}")
  elseif(name STREQUAL "msp_serial.c")
    string(REPLACE "const mspResult_e status = mspProcessCommandFn(" "extern void sitl_msp_received(void);\n    sitl_msp_received();\n    const mspResult_e status = mspProcessCommandFn(" body "${body}")
    # A soft reset returns to the same serial session. Consume the pending
    # request before CLI entry or longjmp so it cannot fire on every poll.
    string(REPLACE "switch(mspPort->pendingRequest) {" "const int request = mspPort->pendingRequest;\n    mspPort->pendingRequest = MSP_PENDING_NONE;\n    switch(request) {" body "${body}")
  elseif(name STREQUAL "msp.c")
    # Only the embedded simulator disarms before Configurator writes.
    string(REPLACE "case MSP_EEPROM_WRITE:" "case MSP_EEPROM_WRITE: { extern void sitl_suspend_flight(void); sitl_suspend_flight(); }" body "${body}")
  elseif(name STREQUAL "core.c")
    string(REPLACE "if (!isThrottleOff()) {" "extern bool sitl_single_switch_ready(void);\n        if (!isThrottleOff() && !sitl_single_switch_ready()) {" body "${body}")
    # Servo inspection is available during motor boot grace in SITL.
    string(REPLACE "#include \"core.h\"" "#include \"fc/core.h\"" body "${body}")
    string(REPLACE "void tryArm(void)\n{" "void tryArm(void)\n{\n    extern bool sitl_arming_inhibited(void);\n    if (sitl_arming_inhibited()) return;" body "${body}")
    string(REPLACE "    if (motorsGraceOver) {\n#ifdef USE_SERVOS\n        servoUpdate();\n#endif" "#ifdef USE_SERVOS\n    servoUpdate();\n#endif\n    if (motorsGraceOver) {" body "${body}")
  elseif(name STREQUAL "cli.c")
    string(REPLACE "cliMode = true;" "bufferIndex = 0; cliBuffer[0] = 0; cliMode = true;" body "${body}")
    string(REPLACE "#include \"cli.h\"" "#include \"cli/cli.h\"" body "${body}")
    string(REPLACE "bool cliMode = false;" "bool cliMode = false;\nstatic bool embeddedCli, embeddedCliError;" body "${body}")
    string(REPLACE "static void cliPrompt(void)\n{" "static void cliPrompt(void)\n{\n    if (embeddedCli) return;" body "${body}")
    string(REPLACE "static void cliPrintErrorVa(const char *cmdName, const char *format, va_list va)\n{" "static void cliPrintErrorVa(const char *cmdName, const char *format, va_list va)\n{\n    if (embeddedCli) embeddedCliError = true;" body "${body}")
    string(REPLACE "cliBuffer[bufferIndex++] = c;\n        cliWrite(c);" "cliBuffer[bufferIndex++] = c;\n        if (!embeddedCli) cliWrite(c);" body "${body}")
    string(REPLACE "static void cliSave(const char *cmdName, char *cmdline)\n{" "static void cliSave(const char *cmdName, char *cmdline)\n{\n    if (embeddedCli) { tryPrepareSave(cmdName); return; }" body "${body}")
    string(REPLACE "if (saveConfigs && tryPrepareSave(cmdName))" "if (!embeddedCli && saveConfigs && tryPrepareSave(cmdName))" body "${body}")
    set(body "${body}\n#include \"sitl_cli_capture.inc\"\n")
  elseif(name STREQUAL "config.c")
    set(body "${body}\nvoid sitl_clear_reboot_required(void) { rebootRequired = false; unsetArmingDisabled(ARMING_DISABLED_REBOOT_REQUIRED); }\n")
    string(REPLACE "#include \"config.h\"" "#include \"config/config.h\"" body "${body}")
    string(REPLACE "pidConfigMutable()->pid_process_denom = pidDenom;" "pidConfigMutable()->pid_process_denom = pidDenom = 1;" body "${body}")
  elseif(name STREQUAL "init.c")
    string(REPLACE "systemState |= SYSTEM_STATE_CONFIG_LOADED;" "extern void sitl_apply_test_profile(void);\n    sitl_apply_test_profile();\n    systemState |= SYSTEM_STATE_CONFIG_LOADED;" body "${body}")
    string(REPLACE "#include \"init.h\"" "#include \"fc/init.h\"" body "${body}")
    string(REPLACE "writeUnmodifiedConfigToEEPROM();\n        systemResetHard();" "writeUnmodifiedConfigToEEPROM();\n        extern void sitl_fatal_error(void);\n        if (!readEEPROM()) sitl_fatal_error();" body "${body}")
  else()
    string(REPLACE "gyroSampleRateHz = 4000" "gyroSampleRateHz = 2000" body "${body}")
  endif()
  file(CONFIGURE OUTPUT "${name}" CONTENT "@body@" @ONLY)
  set(generated ${generated} "${CMAKE_CURRENT_BINARY_DIR}/${name}" PARENT_SCOPE)
endfunction()
embed("${board}/target.c")
list(REMOVE_ITEM sources "${main}/flight/position.c")
embed("${main}/flight/position.c")
list(REMOVE_ITEM sources "${board}/adc_fake.c")
embed("${board}/adc_fake.c")
embed("${main}/drivers/serial_tcp.c")
list(REMOVE_ITEM sources "${main}/telemetry/smartport.c")
embed("${main}/telemetry/smartport.c")
set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/smartport.c" PROPERTIES INCLUDE_DIRECTORIES "${main}/telemetry")
embed("${main}/drivers/accgyro/accgyro_fake.c")
list(REMOVE_ITEM sources "${main}/io/serial.c" "${main}/sensors/esc_sensor.c")
embed("${main}/io/serial.c")
embed("${main}/sensors/esc_sensor.c")
list(REMOVE_ITEM sources "${main}/flight/motors.c" "${main}/sensors/battery.c")
embed("${main}/flight/motors.c")
embed("${main}/sensors/battery.c")
set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/motors.c" PROPERTIES INCLUDE_DIRECTORIES "${main}/flight")
set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/battery.c" PROPERTIES INCLUDE_DIRECTORIES "${main}/sensors")

list(REMOVE_ITEM sources "${main}/pg/pid.c")
embed("${main}/pg/pid.c")


list(REMOVE_ITEM sources "${main}/drivers/dma_common.c" "${main}/sensors/gyro_init.c" "${main}/config/config.c")
embed("${main}/sensors/gyro_init.c")
embed("${main}/config/config.c")

list(REMOVE_ITEM sources "${main}/fc/init.c")
embed("${main}/fc/init.c")
list(REMOVE_ITEM sources "${main}/rx/fbus.c")
embed("${main}/rx/fbus.c")
list(REMOVE_ITEM sources "${main}/cli/cli.c")
embed("${main}/cli/cli.c")
list(REMOVE_ITEM sources "${main}/flight/mixer.c" "${main}/fc/core.c")
embed("${main}/flight/mixer.c")
embed("${main}/fc/core.c")
list(REMOVE_ITEM sources "${main}/msp/msp.c")
embed("${main}/msp/msp.c")
list(REMOVE_ITEM sources "${main}/msp/msp_serial.c")
embed("${main}/msp/msp_serial.c")
set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/msp_serial.c" PROPERTIES INCLUDE_DIRECTORIES "${main}/msp")
set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/msp.c" PROPERTIES INCLUDE_DIRECTORIES "${main}/msp")
