// Refresh the caches normally populated at boot without resetting the PWM device.
float sitl_sync_motors(void)
{
    const motorConfig_t *cfg = motorConfig();
    mainGearRatio = fmaxf(cfg->mainRotorGearRatio[0], 1) / fmaxf(cfg->mainRotorGearRatio[1], 1);
    const float tail = fmaxf(cfg->tailRotorGearRatio[0], 1) / fmaxf(cfg->tailRotorGearRatio[1], 1);
    tailGearRatio = mixerMotorizedTail() ? tail : mainGearRatio / tail;

    static uint8_t poles[2];
    if (poles[0] != cfg->motorPoleCount[0] || poles[1] != cfg->motorPoleCount[1]) {
        poles[0] = cfg->motorPoleCount[0];
        poles[1] = cfg->motorPoleCount[1];
        rpmSourceInit();
    }
    // Physics needs the Motors tab value before RF folds in the main reduction.
    return tail;
}
