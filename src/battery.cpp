#include "battery.h"

#include "usb.h"

#include <Arduino.h>

namespace Battery {
    static constexpr int BATTERY_PIN = PIN_A9; // Battery voltage divider input
    static constexpr int CURRENT_PIN = PIN_A3; // ACS72981 analog output, pin 17;
    static constexpr int ADC_RESOLUTION_BITS = 12;
    static constexpr int ADC_STEPS = (1 << ADC_RESOLUTION_BITS) - 1; // Maximum 12-bit code: 4095
    static constexpr float V_REF = 3.3f; // ADC reference voltage, in volts
    static constexpr float VOLTAGE_ALPHA = 1.0f / 16.0f; // 16-sample equivalent rolling average
    static constexpr float CURRENT_ALPHA = 1.0f / 16.0f;
    static constexpr int MIN_SAMPLE_PERIOD_MS = 10; // At most 100 samples per second per input

    // Resistance values measured with a multimeter (nominally 10k lower, 50k upper).
    static constexpr float R1 = 9980.0f; // Ohms: analog input to ground (lower resistor)
    static constexpr float R2 = 49800.0f; // Ohms: battery positive to analog input (upper resistor)
    // Vpin = Vpack * R1 / (R1 + R2); Vpack = Vpin * DIVIDER_RATIO.
    static constexpr float DIVIDER_RATIO = (R1 + R2) / R1;

    // ACS72981LLRATR-100U3: unidirectional 0-100 A, with ratiometric output.
    // Sensitivity is specified at 3.3 V. Keep the actual sensor supply separate
    // from the ADC reference so either can be trimmed against a meter.
    static constexpr float CURRENT_SUPPLY_V = 3.3f;
    static constexpr float CURRENT_NOMINAL_SUPPLY_V = 3.3f;
    static constexpr float CURRENT_NOMINAL_SENSITIVITY = 0.0264f; // Volts per amp at nominal supply
    static constexpr float CURRENT_OFFSET_TRIM_V = 0.0f; // Measured zero output minus CURRENT_SUPPLY_V / 10
    // Vzero = Vsupply / 10 + offset trim; sensitivity scales with Vsupply.
    static constexpr float CURRENT_ZERO_V = CURRENT_SUPPLY_V / 10.0f + CURRENT_OFFSET_TRIM_V;
    static constexpr float CURRENT_SENSITIVITY =
        CURRENT_NOMINAL_SENSITIVITY * CURRENT_SUPPLY_V / CURRENT_NOMINAL_SUPPLY_V;

    static constexpr float MIN_CURRENT = 0.0f; // Nominal measurement range, in amperes
    static constexpr float MAX_CURRENT = 100.0f;
    // A 5 A plausibility allowance accommodates zero noise and gain/offset error.
    // This is a software tolerance to verify on the bench, not a sensor accuracy
    // specification or permission to operate beyond the nominal 0-100 A range.
    static constexpr float CURRENT_VALIDITY_MARGIN_A = 5.0f;
    static constexpr float MIN_VALID_CURRENT = MIN_CURRENT - CURRENT_VALIDITY_MARGIN_A;
    static constexpr float MAX_VALID_CURRENT = MAX_CURRENT + CURRENT_VALIDITY_MARGIN_A;

    static constexpr float MIN_VOLTAGE = 13.09f; // Minimum voltage for 4S LiPo, based on chart
    static constexpr float MAX_VOLTAGE = 16.5f; // Maximum voltage for 4S LiPo, got from charging our battery to full
    static constexpr float NOMINAL_VOLTAGE = 14.8f; // Nominal voltage for 4S LiPo, mostly for reference, not used in calculation
    static constexpr float VOLTAGE_ERROR_MARGIN = 0.025f; // Allow 2.5% measurement error at the voltage limits
    static constexpr float MIN_VALID_VOLTAGE = MIN_VOLTAGE * (1.0f - VOLTAGE_ERROR_MARGIN);
    static constexpr float MAX_VALID_VOLTAGE = MAX_VOLTAGE * (1.0f + VOLTAGE_ERROR_MARGIN);

    static float rollingVoltage = 0.0f;
    static bool rollingVoltageInitialized = false;
    static bool initialized = false; // Voltage input configured; setupComplete() keeps this meaning
    static float rollingCurrent = 0.0f;
    static bool rollingCurrentInitialized = false;
    static bool currentInitialized = false; // Independent of voltage configuration
    static bool currentSampleValid = false;
    static elapsedMillis battSample = 0;

    bool setup() {
        initialized = false;
        currentInitialized = false;
        rollingVoltage = 0.0f;
        rollingVoltageInitialized = false;
        rollingCurrent = 0.0f;
        rollingCurrentInitialized = false;
        currentSampleValid = false;

        // ADC resolution is global. Configure it once for both analog inputs.
        analogReadResolution(ADC_RESOLUTION_BITS);

        if (BATTERY_PIN >= 0) {
            pinMode(BATTERY_PIN, INPUT);
            initialized = true;
        } else {
            USB::sendText("DRONE: Battery pin not configured. Please set BATTERY_PIN in battery.cpp");
        }

        if (CURRENT_PIN >= 0) {
            pinMode(CURRENT_PIN, INPUT);
            currentInitialized = true;
        } else {
            USB::sendText("DRONE: Current pin not configured. Please set CURRENT_PIN in battery.cpp");
        }

        // Prime configured inputs immediately without waiting or auto-zeroing
        // away the real current already drawn by the electronics at startup.
        battSample = MIN_SAMPLE_PERIOD_MS;
        update();
        return true;
    }

    bool setupComplete() {return initialized;}

    float getVoltage() {
        return rollingVoltage;
    }

    float getCurrent() {
        return rollingCurrent;
    }

    bool isCurrentValid() {
        return currentInitialized && currentSampleValid;
    }

    static void sampleCurrent() {
        const int rawCurrent = analogRead(CURRENT_PIN);
        // ADC code -> pin voltage -> amperes. The current signal does not pass
        // through the battery voltage divider, so DIVIDER_RATIO is not used.
        const float sensorVoltage = (static_cast<float>(rawCurrent) / ADC_STEPS) * V_REF;
        const float currentAmps = (sensorVoltage - CURRENT_ZERO_V) / CURRENT_SENSITIVITY;

        // Check each raw sample before smoothing so a fault is not averaged into
        // a plausible reading. Retain small negative values from noise/offset;
        // clamping them to zero would bias the average upward at low currents.
        currentSampleValid = rawCurrent > 0 && rawCurrent < ADC_STEPS &&
                             currentAmps >= MIN_VALID_CURRENT && currentAmps <= MAX_VALID_CURRENT;
        if (!currentSampleValid) {
            // Keep the last good value, but invalidate it. Re-prime on recovery
            // rather than blend a new reading with a value from before the fault.
            rollingCurrentInitialized = false;
            return;
        }

        if (!rollingCurrentInitialized) {
            rollingCurrent = currentAmps;
            rollingCurrentInitialized = true;
        } else {
            rollingCurrent += CURRENT_ALPHA * (currentAmps - rollingCurrent);
        }
    }

    void update() {
        if (!initialized && !currentInitialized) {
            return;
        }

        if (battSample < MIN_SAMPLE_PERIOD_MS) {return;}

        // Start a fresh interval after servicing. A delayed loop must not cause
        // repeated catch-up reads less than 10 ms apart.
        battSample = 0;

        if (initialized) {
            const int rawValue = analogRead(BATTERY_PIN);
            // Cast before division to preserve fractional ADC codes.
            const float voltage = (static_cast<float>(rawValue) / ADC_STEPS) * V_REF * DIVIDER_RATIO;

            if (!rollingVoltageInitialized) {
                rollingVoltage = voltage;
                rollingVoltageInitialized = true;
            } else {
                rollingVoltage += VOLTAGE_ALPHA * (voltage - rollingVoltage);
            }
        }

        if (currentInitialized) {
            sampleCurrent();
        }
    }

    static float calculatePercent(float voltage) {
        return (voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE) * 100.0f;
    }

    float getPercent() {
        return calculatePercent(getVoltage());
    }

    Battery::BatteryStates getBatteryState() {
        float voltage = getVoltage();
        if (voltage < MIN_VALID_VOLTAGE || voltage > MAX_VALID_VOLTAGE) {
            return BatteryStates::FAULT_ERROR;
        }

        float percent = calculatePercent(voltage);

        if (percent <= 20.0f) {
            return BatteryStates::CRITICAL_BATTERY;
        } else if (percent <= 40.0f) {
            return BatteryStates::LOW_BATTERY;
        } else if (percent <= 60.0f) {
            return BatteryStates::MIDPOINT;// midway between 20&100, the safe % levels.
        } else {
            return BatteryStates::MAXIMUM;
        }
    }
} // namespace Battery
