#pragma once

#include <cstdint>

/**
* Battery Monitoring System
*
* Samples the 4S LiPo pack voltage and optional ACS72981LLRATR-100U3 current
* sensor through separate analog inputs. Maintains independent rolling averages
* and classifies voltage into a coarse state the flight software can act on.
*
* BATTERY_PIN is PIN_A9. The measured divider resistances are R1 = 9980 ohms
* from the pin to ground and R2 = 49800 ohms from pack positive to the pin.
* DIVIDER_RATIO = (R1 + R2) / R1 is approximately 5.990. With the Teensy 4.1's
* 3.3 V ADC reference the measurement ceiling is about 19.77 V; a fully charged
* 16.8 V pack puts about 2.805 V on the pin and is within the ADC range.
*
* At a 3.3 V sensor supply, the current sensor outputs 0.33 V at 0 A and rises
* by 0.0264 V/A, reaching 2.97 V at 100 A. Offset and sensitivity scale with
* supply voltage. Small negative readings from noise/offset are retained; this
* is a unidirectional sensor, not a calibrated reverse-current measurement.
*
* See docs/battery/batteryinfo.md for wiring, formulas, calibration and limits.
*
* @warning CURRENT_PIN in battery.cpp is -1 (unassigned). Until assigned,
*          setup() reports this over USB, getCurrent() returns 0.0 A and
*          isCurrentValid() returns false. Voltage monitoring still operates.
*/
namespace Battery {

    /**
     * Set the ADC to 12-bit resolution, configure each assigned analog input,
     * reset the filters and take one immediate priming sample per input.
     *
     * Call once during startup. Each unassigned pin is reported over USB and
     * skipped independently. There is no startup zero-current calibration:
     * electronics may already be drawing real current through the sensor.
     *
     * @return False only for unrecoverable failure, which puts the vehicle in
     *         FAULT_ERROR. Currently always returns true; an unassigned pin is
     *         reported through setupComplete() (voltage) and isCurrentValid().
     * @warning analogReadResolution() is a global ADC setting, not per-pin. It
     *          changes the resolution seen by every analogRead() in the program.
     */
    bool setup();

    /**
     * Sample each configured input and update its independent rolling average.
     *
     * Call every pass from loop(). Does nothing until setup() has run
     * successfully. At most one sample per input is taken every 10 ms, with
     * no catch-up bursts after a delayed loop. Both filters are exponential
     * moving averages with a 16-sample weight (about 155 ms time constant at
     * 100 Hz). Current samples are checked before entering the filter.
     */
    void update();

    /**
     * @return True once the voltage input has been configured. False if
     *         BATTERY_PIN is unassigned or setup() has not run. This retains
     *         its voltage-only meaning; use isCurrentValid() for current.
     */
    bool setupComplete();

    /**
     * The smoothed pack voltage.
     *
     * This is the rolling average maintained by update(), not an instantaneous
     * reading, so it lags a real change by roughly the filter's time constant.
     *
     * @return Pack voltage in volts, nominal ADC span 0.0-19.77 with the
     *         configured divider/reference. Returns 0.0 before the first sample.
     */
    float getVoltage();

    /**
     * The cached, smoothed current in amperes; does not trigger an ADC read.
     *
     *     sensorVoltage = (float(rawCurrent) / ADC_STEPS) * V_REF
     *     currentAmps = (sensorVoltage - CURRENT_ZERO_V) / CURRENT_SENSITIVITY
     *
     * CURRENT_ZERO_V includes an adjustable zero-output trim. Sensitivity is
     * 0.0264 V/A at a 3.3 V sensor supply and scales with that supply.
     *
     * @return Last good rolling current, or 0.0 before any usable sample.
     *         Signed and unclamped: small negative values can occur at zero
     *         load, and the plausibility allowance permits values just outside
     *         the sensor's specified 0-100 A range.
     * @warning Check isCurrentValid() before using this value. A rejected sample
     *          retains the previous value with validity false. The first usable
     *          sample after recovery re-primes the filter.
     */
    float getCurrent();

    /**
     * Whether the latest attempted current sample passed basic plausibility.
     *
     * @return False before setup, with CURRENT_PIN unassigned, before a usable
     *         sample, at either ADC rail, or outside -5 to 105 A. The 5 A margin
     *         is a configurable software allowance for noise/offset/gain error;
     *         it does not extend the sensor's calibrated 0-100 A range.
     * @warning A floating/disconnected input can produce plausible readings.
     *          This check cannot prove sensor health, detect every wiring fault,
     *          or protect against short current spikes between samples.
     */
    bool isCurrentValid();

    /**
     * Position within the mapped voltage window, as a percentage.
     *
     * Derived from getVoltage() over the 13.09 V - 16.5 V range:
     *
     *     percent = (voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE) * 100.0f
     *
     * This is not true battery state of charge. 0% is the bottom of the mapped
     * window, not an empty pack: 13.09 V is 3.27 V per cell, which still holds
     * usable charge. It is a linear map of voltage, and a LiPo's discharge curve
     * is not linear.
     *
     * @return Percentage of the mapped window. Nominally 0.0-100.0, but NOT
     *         clamped: a voltage inside the fault tolerance but below 13.09 V
     *         yields a negative value, down to about -9.6% at the lower fault
     *         threshold. Above 16.5 V it exceeds 100%, reaching about 112.1%
     *         at the upper fault threshold. Callers needing bounds must clamp it.
     */
    float getPercent();

    /**
     * Coarse battery state, in ascending order of remaining charge.
     *
     * FAULT_ERROR:      Reading outside the configured voltage range. Possible
     *                   causes include a deeply discharged pack, disconnected
     *                   sense line, unassigned pin, or measurement error.
     * CRITICAL_BATTERY: 20% or less of the mapped window; plan landing.
     * LOW_BATTERY:      20-40%. Wrap up flight operations and prepare to land.
     * MIDPOINT:         40-60%.
     * MAXIMUM:          Above 60% within the valid voltage range. Can exceed
     *                   100% of the map; it does NOT mean fully charged.
     */
    enum class BatteryStates : uint8_t {
        FAULT_ERROR,
        CRITICAL_BATTERY,
        LOW_BATTERY,
        MIDPOINT,
        MAXIMUM,
    };

    /**
     * Classify the current smoothed voltage.
     *
     * Range-checks the voltage before mapping it, so a reading more than 2.5%
     * outside the 13.09 V - 16.5 V window returns FAULT_ERROR rather than being
     * reported as a charge level.
     *
     * @return The matching BatteryStates value. Thresholds are on the mapped
     *         percentage from getPercent(), not on true state of charge.
     * @warning There is no hysteresis. A pack sitting on a threshold will
     *          alternate between two states on successive calls.
     */
    BatteryStates getBatteryState();
}
