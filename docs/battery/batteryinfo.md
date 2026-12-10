## Battery Monitor Use Case

The Battery Monitor module samples the 4S LiPo pack voltage and an optional
ACS72981LLRATR-100U3 current sensor through separate 12-bit analog inputs. It
maintains independent rolling averages for voltage and current. Only voltage feeds
the existing percentage map and `BatteryStates` classification (`MAXIMUM`,
`MIDPOINT`, `LOW_BATTERY`, `CRITICAL_BATTERY`, or `FAULT_ERROR`).

`Battery::update()` is called every pass from `loop()` and samples each configured
input at most once every 10 ms. Both getters return cached values and do not trigger
an ADC conversion. Voltage, percentage and battery state use the same voltage sample.

> [!IMPORTANT]
> **Voltage is assigned to `PIN_A9`; `CURRENT_PIN` is `-1` (unassigned).** Setup
> reports the unassigned current pin over USB and skips current ADC reads. Voltage
> monitoring operates independently. Until current is configured and a usable sample
> is taken, `getCurrent()` returns `0.0 A` and `isCurrentValid()` returns false.

## Voltage Hardware and Conversion

The Teensy 4.1 analog input range is 0-3.3 V; `analogReference()` has no effect on
this board. Do not drive an analog input above 3.3 V. See the
[PJRC analog input reference](https://www.pjrc.com/store/teensy41.html#analog).
A 4S pack reaches 16.8 V fully charged, so the voltage input uses this divider:

```
   Pack +
      |
   R2 = 49,800 ohms (upper, measured; nominally 50k)
      |
      +────────────>  PIN_A9       about 2.805 V at a 16.8 V pack
      |
   R1 = 9,980 ohms (lower, measured; nominally 10k)
      |
     GND  (common with Pack -)
```

The resistor names match `battery.cpp`: **R1 is the lower resistor and R2 is the
upper resistor**. Use the measured resistances of the fitted hardware.

### Variables

| Variable | Value | Meaning |
| :--- | :--- | :--- |
| `BATTERY_PIN` | `PIN_A9` | Voltage divider analog input |
| `ADC_RESOLUTION_BITS` | 12 | Shared ADC output resolution |
| `ADC_STEPS` | `(1 << ADC_RESOLUTION_BITS) - 1` = 4095 | Maximum ADC code |
| `V_REF` | 3.3 V | ADC reference used for conversion |
| `R1` | 9,980 ohms | Lower resistor, input to ground |
| `R2` | 49,800 ohms | Upper resistor, battery positive to input |
| `DIVIDER_RATIO` | `(R1 + R2) / R1` = approximately 5.990 | Recovers pack voltage from pin voltage |

### Formulas

```text
pinVoltage = packVoltage * R1 / (R1 + R2)
DIVIDER_RATIO = (R1 + R2) / R1
voltage = (float(rawValue) / ADC_STEPS) * V_REF * DIVIDER_RATIO
```

The cast to `float` must happen before division to retain fractional ADC values.
`V_REF` is the ADC reference, not the pack voltage or percentage-map ceiling.

| Quantity | Value | Note |
| :--- | :--- | :--- |
| Divider output at 16.50 V | approximately 2.755 V | Below the ADC reference |
| Divider output at 16.80 V | approximately 2.805 V | Full 4S pack is within the ADC range |
| ADC measurement ceiling | approximately 19.77 V | `V_REF * DIVIDER_RATIO`; not a permitted pack operating voltage |
| Nominal ADC step at the pack | approximately 4.83 mV | `V_REF * DIVIDER_RATIO / ADC_STEPS`; not measurement accuracy |
| Divider drain at 16.5 V | approximately 276 microamps | About 6.62 mAh per day while connected |
| Source impedance seen by the ADC | approximately 8.31 kilohms | `R1 * R2 / (R1 + R2)` |

### Consequences to be aware of

**The ADC ceiling and the percentage-map ceiling are different.** A full 16.8 V
pack can be measured without ADC saturation. `MAX_VOLTAGE` remains 16.5 V because
it defines the existing percentage map. The upper fault threshold, 16.9125 V, is
also within the measurable ADC span and can now trigger.

**Verify the assembled divider against a meter.** Resistor tolerance, reference
voltage error and ADC acquisition affect accuracy. Keep `R1`, `R2` and `V_REF`
consistent with the hardware. The nominal 12-bit step is not an accuracy guarantee.

**Check settling and switching noise.** The divider's source impedance is about
8.31 kilohms. Validate voltage readings when switching between ADC channels and
when the ESCs operate. If a reservoir/filter capacitor is needed on the voltage
input, it belongs across the lower resistor, **R1**, from the input to ground.

**The divider draws current while connected across the pack.** At 16.5 V this
is about 276 microamps, or 46.4 mAh per week. Disconnect the pack for storage.

## ACS72981LLRATR-100U3 Current Monitor

This is the **3.3 V, unidirectional 0-100 A** sensor variant. At nominal supply,
its output is 0.33 V at zero current and increases by 26.4 mV/A, reaching 2.97 V
at 100 A. Both the zero output and sensitivity scale with sensor supply voltage.
See the [Allegro datasheet, X100U3 characteristics on page 12](https://www.allegromicro.com/-/media/files/datasheets/acs72981-datasheet.pdf#page=12).

### Connections

| Connection | Wiring |
| :--- | :--- |
| Sensor `VCC` | Regulated 3.3 V; `CURRENT_SUPPLY_V` must match the actual supply |
| Sensor signal `GND` | Controller ground |
| Sensor `VIOUT` | A separate ADC input assigned to `CURRENT_PIN`; no battery divider scaling |
| Primary current path `IP+` to `IP-` | In series with the monitored feed, with discharge current flowing in the positive direction |

Place the sensor before the load branches if it should measure total battery
current. Branch placement measures only that branch. Confirm carrier wiring,
decoupling, filtering, conductor sizing and cooling against the actual assembly;
the 100 A measurement range alone does not establish its continuous thermal rating.
Keep the analog input within the controller's 0-3.3 V range.

### Variables

| Variable | Value or definition | Meaning |
| :--- | :--- | :--- |
| `CURRENT_PIN` | `-1` | Placeholder; disables current reads until an ADC input is assigned |
| `CURRENT_SUPPLY_V` | 3.3 V | Actual sensor supply used by the conversion |
| `CURRENT_NOMINAL_SUPPLY_V` | 3.3 V | Supply at which nominal sensitivity is specified |
| `CURRENT_NOMINAL_SENSITIVITY` | 0.0264 V/A | Sensitivity at nominal supply; adjustable after calibration |
| `CURRENT_OFFSET_TRIM_V` | 0 V | Additive correction to expected zero-current output |
| `CURRENT_ZERO_V` | `CURRENT_SUPPLY_V / 10 + CURRENT_OFFSET_TRIM_V` | Expected zero-current output |
| `CURRENT_SENSITIVITY` | `CURRENT_NOMINAL_SENSITIVITY * CURRENT_SUPPLY_V / CURRENT_NOMINAL_SUPPLY_V` | Supply-adjusted volts per amp |
| `MIN_CURRENT`, `MAX_CURRENT` | 0 A, 100 A | Nominal measurement range |
| `CURRENT_VALIDITY_MARGIN_A` | 5 A | Software plausibility allowance; verify on the bench |
| `MIN_VALID_CURRENT`, `MAX_VALID_CURRENT` | -5 A, 105 A | Inclusive software plausibility bounds |
| `CURRENT_ALPHA` | `1 / 16` | Independent current filter weight |

`V_REF` and `ADC_STEPS` are shared with the voltage conversion. Sensor supply and
ADC reference are separate quantities even when both nominally equal 3.3 V.

### Formulas

```text
CURRENT_ZERO_V = CURRENT_SUPPLY_V / 10 + CURRENT_OFFSET_TRIM_V
CURRENT_SENSITIVITY = CURRENT_NOMINAL_SENSITIVITY * CURRENT_SUPPLY_V / CURRENT_NOMINAL_SUPPLY_V

sensorVoltage = (float(rawCurrent) / ADC_STEPS) * V_REF
currentAmps = (sensorVoltage - CURRENT_ZERO_V) / CURRENT_SENSITIVITY

rollingCurrent = currentAmps                            (first usable sample)
rollingCurrent += CURRENT_ALPHA * (currentAmps - rollingCurrent)  (later samples)
```

Unlike the voltage calculation, the current calculation does not use
`DIVIDER_RATIO`. With nominal settings:

| Sensor output | Calculated current |
| :--- | :--- |
| 0.330 V | 0 A |
| 1.650 V | 50 A |
| 2.970 V | 100 A |

The nominal ADC increment corresponds to approximately 0.0305 A per code. Actual
accuracy is limited by sensor error, noise, supply/reference error and calibration.

### Availability and Invalid Samples

Always check `Battery::isCurrentValid()` before using `Battery::getCurrent()`.

| Condition | `getCurrent()` | `isCurrentValid()` |
| :--- | :--- | :--- |
| Before setup, or `CURRENT_PIN = -1` | 0 A | false |
| Configured, but no usable sample yet | 0 A | false |
| Latest sample passes checks | Cached rolling current | true |
| Latest sample fails checks | Last good value, or 0 A if none | false |

Each sample is rejected before filtering if its ADC code is at either rail
(`<= 0` or `>= 4095`), or its calculated current is outside -5 to 105 A. Invalid
samples never enter the average. Recovery starts the filter from the first usable
reading so an old value does not delay recovery.

The 5 A allowance is a software plausibility choice for noise and gain/offset
error, **not** a datasheet accuracy specification, an overcurrent threshold, or
an extension of the calibrated 0-100 A range. Small negative readings are retained
to avoid positive bias from clipping noise at zero; they do not establish accurate
reverse-current measurement. A disconnected, floating input can produce plausible
readings, so this check cannot detect every wiring fault. Validity describes the
latest attempted sample and does not include a separate sample-age timeout.

Current configuration and validity are independent of voltage. An unassigned or
invalid current input does not change `BatteryStates`, prevent voltage updates,
or fail startup. `setupComplete()` continues to report voltage configuration only.
An unassigned voltage input likewise does not prevent a configured current input
from sampling; voltage then returns zero and its battery state is `FAULT_ERROR`.

### Calibration and Bench Checks

There is no automatic startup zeroing: electronics and ESCs can draw real current
even when disarmed. With the sensor powered and **zero current through its primary
conductor**, measure the output and set:

```text
CURRENT_OFFSET_TRIM_V = measuredZeroOutput - CURRENT_SUPPLY_V / 10
```

Then apply a known load and compare against a suitable reference meter. If a gain
correction is needed, derive the sensitivity from:

```text
measuredSensitivity = (loadedOutput - measuredZeroOutput) / referenceCurrent
CURRENT_NOMINAL_SENSITIVITY = measuredSensitivity * CURRENT_NOMINAL_SUPPLY_V / CURRENT_SUPPLY_V
```

These are compile-time adjustments, not values stored in flash by a calibration
command. Check zero, a known load, channel settling, invalid inputs and recovery,
and operation with ESC switching noise. Use simulated ADC inputs to verify
0/50/100 A conversion without requiring a 100 A bench load. Check current input
filtering on the actual hardware; digital smoothing alone does not prevent aliasing.
The sample interval and filter make this a monitor, not fast overcurrent protection.

## Battery Voltage Specifications & Safety Guide

This implementation monitors a standard **4S LiPo battery** configured with custom
operating thresholds mapped to preserve battery health.

* **Nominal Voltage:** 14.8V (3.70V per cell) — reference only, not used in any calculation
* **Percentage-map maximum (100%):** 16.5V (4.125V per cell); the ADC can measure higher
* **Minimum Mapped Voltage (0%):** 13.09V (3.27V per cell)
* **Fault Tolerance:** Readings below approximately 12.76V or above 16.91V are treated
  as `FAULT_ERROR`, using a 2.5% margin around the mapped voltage limits. Normal
  bounds are 13.09–16.50V.

### Capacity Mapping Reference Table

The percentage below is **position within the mapped voltage window**, not true state
of charge. 0% is the bottom of the window, not an empty pack — 3.27V per cell still
holds usable charge. The mapping is linear in voltage, while a LiPo's real discharge
curve is not, so these figures will not match the state-of-charge chart alongside this
document.

| Mapped Capacity (%) | Total 4S Pack Voltage | Per-Cell Voltage | System Logic State (`BatteryStates`) |
| :--- | :--- | :--- | :--- |
| **60.1% – 100.0%** | **15.15V – 16.50V** | 3.79V – 4.13V | `MAXIMUM` |
| **40.1% – 60.0%** | **14.46V – 15.14V** | 3.62V – 3.78V | `MIDPOINT` |
| **20.1% – 40.0%** | **13.78V – 14.45V** | 3.45V – 3.61V | `LOW_BATTERY` |
| **0.0% – 20.0%** | **13.09V – 13.77V** | 3.27V – 3.44V | `CRITICAL_BATTERY` |
| **Out of Bounds** | **< 12.76V or > 16.91V** | N/A | `FAULT_ERROR` |

`MAXIMUM` names the top band, not a full charge — a pack at 61% of the window reports
`MAXIMUM`.

`Battery::getPercent()` returns this figure **unclamped**. Within the fault tolerance
it can range from about -9.6% at the lower fault threshold to 112.1% at the upper
threshold. A 16.8 V full pack maps to about 108.8%. Callers that need a bounded
0-100 value must clamp it themselves. `getBatteryState()` range-checks voltage
before mapping; readings between 16.5 V and the upper fault threshold are `MAXIMUM`.

### Smoothing

`update()` uses independent exponential moving averages with a 16-sample weight
(`VOLTAGE_ALPHA = CURRENT_ALPHA = 1/16`). Each filter is initialized directly from
its first usable sample. Voltage sag under load and current switching noise are
smoothed rather than presented as instantaneous readings.

The shared timer permits one sample per configured input every
`MIN_SAMPLE_PERIOD_MS` (10 ms). It restarts after each sampling pass so a delayed
loop does not cause catch-up bursts. At 100 Hz, the filter time constant is
`-0.010 / ln(15/16)`, about 155 ms, and a step takes about 465 ms to reach 95%.
Slower loop servicing increases those times. Filtering does not guarantee a response
within the 100 ms telemetry interval. Current validity checks happen before its
filter, so a rejected sample sets validity false on that sampling pass.

There is **no hysteresis** on the state thresholds. A pack sitting on a boundary will
alternate between two adjacent states on successive calls. Anything that triggers an
irreversible action on `LOW_BATTERY` or `CRITICAL_BATTERY` should debounce the state
itself.

### Critical Health Guidelines

* **Safe Operating Target:** Maintain battery levels within the `MAXIMUM` or `MIDPOINT`
  states during standard flight operations.
* **Low Battery Alert:** Entering `LOW_BATTERY` (13.78V–14.45V / 20%–40%) signals that
  flight operations should wrap up and the drone should prepare to land immediately.
* **Critical Battery Boundary:** `CRITICAL_BATTERY` is the project's lowest voltage
  band (20% or less). Follow the pack manufacturer's limits and plan landing;
  this voltage-only map does not measure individual-cell condition.
* **Fault Handling:** Voltage readings more than 2.5% below 13.09V or above 16.50V
  return `FAULT_ERROR` to flag hardware disconnects or invalid sensor readings.
  Readings within that tolerance remain `CRITICAL_BATTERY` or `MAXIMUM` as appropriate.
  `FAULT_ERROR` indicates voltage outside the configured window; a deeply discharged
  pack can also cross the lower bound, so this is not a diagnosis of a wiring fault.
  Both bounds are reachable with the configured divider. See
  [Voltage Hardware and Conversion](#voltage-hardware-and-conversion).

## Integration

| Where | Call |
| :--- | :--- |
| [`src/drone.cpp`](../../src/drone.cpp) | `Battery::setup()` in the `BOOT` startup stage |
| [`src/main.cpp`](../../src/main.cpp) | `Battery::update()` every pass through `loop()` |
| [`src/radio.cpp`](../../src/radio.cpp) | `Battery::getVoltage()` into the `STATUS2` `voltage` field |
| [`src/usb.cpp`](../../src/usb.cpp) | `Battery::getVoltage()` into the USB telemetry `voltage` field |

`getCurrent()` and `isCurrentValid()` are available to firmware callers. Current is
not included in USB or radio telemetry. There is no consumed-mAh integration,
power calculation, current-based state of charge or automatic overcurrent action.

Both telemetry fields are `uint16_t` carrying **millivolts**: the float from
`getVoltage()` is packed through `Radio::floatToFixedU()` with
`RADIO_VOLTAGE_SCALE = 1000.0f`, matching the `RADIO_*_SCALE` convention the other
fixed-point fields follow. Ground-station software divides by 1000 to display volts.

The unsigned packer clamps to 0–65535 rather than wrapping, which matters because a
negative value converted through the signed `floatToFixed()` would land near 65535 and
read as a plausible ~65 V pack. At 1 mV resolution the field covers 0–65.535 V, so a
fully charged 4S pack (16.8 V → 16800) leaves substantial headroom.

The module does not report through `ErrorHandler`; `setup()` uses `USB::sendText()`
only, so an unassigned pin is visible on the bench but does not reach the ground
station. `ErrorHandler` is entirely commented out in
[`include/error.h`](../../include/error.h) at present, so there is nothing to call yet.
