// Edits within the selected profile do not trigger changeBatteryProfile().
void sitl_sync_battery(void)
{
    static int cells = -1, capacity = -1;
    if (ARMING_FLAG(ARMED) || batteryProfileChanged) return;
    const int nextCells = getBatteryProfileCellCount();
    const int nextCapacity = getBatteryCapacity();
    if (nextCells == cells && nextCapacity == capacity) return;
    if (cells >= 0) {
        pendingBatteryProfile = batteryConfig()->batteryProfile;
        applyBatteryProfile();
    }
    cells = nextCells;
    capacity = nextCapacity;
}

// Keep the runtime divider and alarm thresholds in sync with the simulated
// pack. Never write the override to the RF profile: Auto must recover it.
void sitl_sync_pack_cells(int cells, float voltage)
{
    sitlPackCells = cells >= 1 && cells <= BATTERY_CELL_COUNT_MAX ? cells : 0;
    // Native presence detection initializes SmartFuel only after the supply
    // stabilizes. Subsequent pack changes keep the live state and alarms.
    if (!sitlPackCells || !batteryCellCount || batteryCellCount == cells) return;
    // A pack swap is a discontinuity, not discharge. Seed the native damped
    // low-pass at its new DC equilibrium so the divider and voltage change
    // together without a false low-cell reading in SmartFuel or the alarms.
    if (voltage > 0 && voltage <= cells * 5.0f &&
        (batteryConfig()->voltageMeterSource == VOLTAGE_METER_ESC ||
         batteryConfig()->voltageMeterSource == VOLTAGE_METER_ADC)) {
        const float mv = voltage * 1000.0f;
        if (voltageFilter.apply == (filterApplyFn)biquadFilterApplyTF2) {
            biquadFilter_t *f = &voltageFilter.data.sos;
            f->x1 = (1.0f - f->b0) * mv;
            f->x2 = (f->b2 - f->a2) * mv;
            f->y1 = mv;
        }
        batteryVoltage = lrintf(mv);
    }
    batteryCellCount = cells;
    batteryWarningVoltage = cells * getBatteryWarningCellVoltage();
    batteryCriticalVoltage = cells * getBatteryMinCellVoltage();
    const unsigned hysteresis = batteryConfig()->vbathysteresis;
    batteryWarningHysteresisVoltage = batteryWarningVoltage > hysteresis ? batteryWarningVoltage - hysteresis : 0;
    batteryCriticalHysteresisVoltage = batteryCriticalVoltage > hysteresis ? batteryCriticalVoltage - hysteresis : 0;
}
