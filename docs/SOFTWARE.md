# HACKberry Software Overview

**Written by Kimi 3.1**

This document describes the software contained in this repository, with particular attention to its control flow, signal processing, servo outputs, calibration, and differences between firmware variants. It is based directly on the Arduino sketches in [`HACKberry_program`](../HACKberry_program/) and the licensing information in the repository [`README`](../README.md).

## 1. Executive summary

HACKberry's embedded software is written for an **Arduino Micro** and uses the standard Arduino `Servo` library. It is a relatively small, single-threaded embedded controller with no operating system, task scheduler, network stack, persistent storage, or separate application layer.

The firmware controls three hobby servos:

1. **Index finger servo**
2. **Other-fingers servo**, which operates the middle, ring, and little fingers together
3. **Thumb servo**

The index and other fingers share a normalized internal `position` value from `0` to `100`. By convention in the sketches:

- `position = 0` corresponds to the open end of the index/other-finger command range.
- `position = 100` corresponds to the closed end of that range.
- The thumb is controlled separately as a binary open/closed state.
- The other-fingers servo can be left at its last commanded position by a software lock.

Depending on the sketch, sensor input is either:

- One analog channel with proportional, speed-based opening and closing; or
- Two analog channels with threshold-based opening and closing.

All sketches implement calibration, button handling, handedness-dependent servo direction, and serial diagnostics, although the details differ.

## 2. Repository layout

| File | Purpose |
| --- | --- |
| `HACKberry_program/Hackberryv3.0.ino` | Single-sensor controller with reversible sensor interpretation and separate right/left button pin mappings |
| `HACKberry_program/HackberryMk2v1.0.ino` | Mk2 single-sensor controller with updated pins, servo ranges, and an unused extra-button placeholder |
| `HACKberry_program/Extra/HackberryV3.1_Mk2_EMG.ino` | Experimental two-channel variant using fixed-speed, threshold-based control |

There are no separate source modules, build configuration files, automated tests, or host-side programs in the repository. Each `.ino` file is a complete sketch containing its own configuration, hardware interface, controller, and diagnostics.

According to the root `README.md`, the Arduino sketches are released under **GNU GPL version 3**. This software license is distinct from the licenses applied to the hardware and 3D data.

## 3. Common architecture

Each sketch follows the standard Arduino execution model:

```text
Power on / reset
      |
      v
   setup()                 Run once: configure pins, servo outputs, and options
      |
      v
    loop()
      |
      +--> Wait-for-calibration state
      |      - Command the hand open
      |      - Wait for the calibration button
      |
      +--> calibration()
      |      - Establish sensor minimum and maximum values
      |      - Run for approximately four seconds
      |
      +--> Main control state (infinite loop)
             - Read and debounce buttons
             - Read and process sensor input
             - Update normalized finger position
             - Write servo commands
             - Optionally print diagnostics
             - Allow recalibration
```

The main control state is implemented as a `while (1)` loop inside `loop()`, rather than by repeatedly returning from `loop()`. Calibration is a blocking function: normal button and servo processing is suspended while it runs.

### 3.1 Logical outputs versus physical motion

The software does not model individual finger joints. It sends angles to three servos, and the mechanical linkages convert those angles into finger movement. Consequently:

- The three non-thumb/non-index fingers are not independently addressable in software.
- The index and other fingers normally follow the same normalized `position`, but have different servo endpoints.
- The thumb has only two commanded positions in these sketches.
- Servo angle and anatomical joint angle are not interchangeable.

## 4. Firmware variants at a glance

| Feature | `Hackberryv3.0.ino` | `HackberryMk2v1.0.ino` | `HackberryV3.1_Mk2_EMG.ino` |
| --- | --- | --- | --- |
| Sensor channels | 1 | 1 | 2 |
| Sensor input | `A0` | `A1` | `A1` and `A2` |
| Finger update | Sensor-dependent speed | Sensor-dependent speed | Fixed speed of 4 by default |
| Opening direction | Integrated into speed control | Integrated into speed control | Explicit second-channel test |
| Sensor reversal option | Yes | No | No |
| Index servo pin | `3` | `5` | `5` |
| Other-fingers servo pin | `5` | `6` | `6` |
| Thumb servo pin | `6` | `9` | `9` |
| Default `isRight` | `1` | `0` | `1` |
| Serial diagnostics enabled | Yes | No | No |
| Extra/reverse button | Yes | Placeholder only | No |

## 5. Configuration and servo calibration constants

Each sketch defines open and closed servo commands using minimum and maximum integer values. These values are calibration settings for the mechanical assembly, not universal anatomical angles.

### 5.1 Default right-hand endpoints

| Servo | v3.0 open | v3.0 closed | Mk2 open | Mk2 closed | Extra open | Extra closed |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Thumb | 140 | 47 | 95 | 10 | 140 | 54 |
| Index | 130 | 27 | 100 | 0 | 140 | 23 |
| Other fingers | 145 | 105 | 75 | 20 | 120 | 65 |

For the Extra variant, minimum values are calculated at compile time from the following spans:

- Thumb: 86
- Index: 117
- Other fingers: 55

### 5.2 Handedness

The Boolean `isRight` changes the mapping between physical servo direction and logical hand motion.

For a right hand, the configured maximum is normally the open command and the minimum is the closed command. For a left hand, this association is reversed:

```cpp
if (isRight) {
    open  = outMax;
    close = outMin;
} else {
    open  = outMin;
    close = outMax;
}
```

This lets the same normalized `position` logic operate either hand while accommodating mirrored mechanics.

Handedness changes button pin assignments only in `Hackberryv3.0.ino`. The Mk2 and Extra sketches use the same button pins for both hands.

## 6. Pin assignments

### 6.1 `Hackberryv3.0.ino`

| Function | Right hand | Left hand |
| --- | --- | --- |
| Calibration button | `A6` | `11` |
| Reverse-direction button | `A5` | `10` |
| Thumb open/close button | `A4` | `8` |
| Other-fingers lock button | `A3` | `7` |
| Sensor | `A0` | `A0` |
| Index servo | `3` | `3` |
| Other-fingers servo | `5` | `5` |
| Thumb servo | `6` | `6` |

All button pins are configured with `INPUT_PULLUP`. A pressed button is therefore interpreted as `LOW`.

### 6.2 `HackberryMk2v1.0.ino`

| Function | Pin |
| --- | --- |
| Calibration button | `A6` |
| Reserved/unimplemented button | `A7` |
| Thumb open/close button | `A0` |
| Other-fingers lock button | `10` |
| Sensor | `A1` |
| Index servo | `5` |
| Other-fingers servo | `6` |
| Thumb servo | `9` |

The `readButton()` helper uses `digitalRead()` for pin numbers `0` through `19`; otherwise it performs an analog read and treats values above 512 as `HIGH`. Button pins use internal pull-ups and active-low logic.

### 6.3 `HackberryV3.1_Mk2_EMG.ino`

| Function | Pin |
| --- | --- |
| Calibration button | `A6` |
| Thumb open/close button | `A0` |
| Other-fingers lock button | `10` |
| First/flexion-side sensor | `A1` |
| Second/extension-side sensor | `A2` |
| Index servo | `5` |
| Other-fingers servo | `6` |
| Thumb servo | `9` |

The first sensor is described by a Japanese source comment as the palm-flexion-side sensor, and the second as the dorsiflexion/extension-side sensor. The filename identifies this variant as EMG-related, but the code itself only sees two generic analog inputs.

The thumb and other-fingers buttons are configured as inputs and then written `HIGH`, an older Arduino idiom for enabling pull-ups. Calibration uses the custom `DigitalRead()` function, which reads an analog value and thresholds it at 512.

## 7. Startup and initial calibration

Before entering normal control, all three sketches repeatedly command:

- Index open
- Other fingers open
- Thumb open

They wait in this state until the calibration input is active. The startup wait sends servo commands every approximately 10 ms.

After calibration begins:

1. The index and thumb are commanded open.
2. The other-fingers servo is commanded **closed**.
3. The normalized position is reset to zero.
4. The firmware waits 200 ms.
5. Initial sensor limits are established.
6. A four-second calibration window collects sensor extrema.
7. The index servo is driven during calibration according to the current sensor input.
8. Normal control resumes.

The initial sensor limits are:

```cpp
sensorMax = readSensor();
sensorMin = sensorMax - 50;
```

The Extra variant repeats this independently for its second sensor.

During the four-second window, new observed minima and maxima expand the range. Calibration values are held only in RAM; they are not written to EEPROM or flash and must be learned again after reset.

In the single-sensor variants, calibration moves only the index servo in response to the sensor. The other-fingers and thumb servos retain their initial calibration commands. The Extra variant behaves similarly, using its two-channel threshold controller for the index during calibration.

## 8. Single-sensor control algorithm

This section applies to `Hackberryv3.0.ino` and `HackberryMk2v1.0.ino`.

### 8.1 Sensor sampling

`readSensor()` takes ten successive `analogRead()` samples and returns their integer average:

```text
sensorValue = sum(10 analog samples) / 10
```

The result is clamped to the calibrated interval:

```text
sensorValue = min(max(sensorValue, sensorMin), sensorMax)
```

### 8.2 Sensor normalization

The sensor is mapped to a temporary value `tmpVal` in the range 0–100.

Default, non-reversed mapping:

```text
sensorValue = sensorMin -> tmpVal = 100
sensorValue = sensorMax -> tmpVal = 0
```

In v3.0, pressing the extra button toggles `isReversed`, which swaps this relationship:

```text
sensorValue = sensorMin -> tmpVal = 0
sensorValue = sensorMax -> tmpVal = 100
```

The implementation uses Arduino `map()`, so arithmetic and truncation are integer-based.

### 8.3 Speed selection

The normalized value determines a position increment:

| Condition | Selected speed | Effect |
| --- | ---: | --- |
| `tmpVal < 15` | `-3` | Move toward open |
| `15 <= tmpVal < 30` | `0` | Hold position |
| `tmpVal >= 30` | `map(tmpVal, 40, 100, 0, 6)` | Move toward close, with speed generally increasing with input |

The intended regions are reverse, dead zone, and proportional forward movement. Because Arduino `map()` uses integer arithmetic, values from 30 through 39 form a small integer-truncation transition region rather than an exact linear continuation from zero.

The new position is:

```text
position = clamp(previousPosition + speed, 0, 100)
```

This is an **integrating controller**: sensor input controls the rate of movement, not an absolute finger position. If the sensor remains in the closing region, the position advances by up to six units per control iteration until it reaches 100.

### 8.4 Servo output mapping

The index output is recalculated every iteration:

```text
outIndex = map(position, 0, 100, outIndexOpen, outIndexClose)
```

Unless the other-fingers lock is active, its output is calculated the same way using its own endpoints:

```text
outOther = map(position, 0, 100, outOtherOpen, outOtherClose)
```

The thumb does not use `position`:

```text
isThumbOpen == true  -> outThumbOpen
isThumbOpen == false -> outThumbClose
```

## 9. Two-channel control algorithm

`HackberryV3.1_Mk2_EMG.ino` replaces `sensorToPosition()` with direct threshold comparisons.

Each loop reads both channels and delays for 25 ms. Midpoints are calculated independently:

```text
threshold1 = sensorMin + (sensorMax  - sensorMin)  / 2
threshold2 = sensorMin2 + (sensorMax2 - sensorMin2) / 2
```

The control decision has strict priority:

```cpp
if (sensorValue > threshold1) {
    position = prePosition + speed;       // Move toward closed
} else if (sensorValue2 > threshold2) {
    position = prePosition - speed;       // Move toward open
} else {
    position = prePosition;               // Hold
}
position = constrain(position, 0, 100);
```

The actual sketch performs the clamp with explicit `if` statements rather than `constrain()`.

Important consequences:

- Channel 1 requests closing by increasing `position`.
- Channel 2 requests opening by decreasing `position`.
- If both channels exceed their thresholds, channel 1 wins.
- Values exactly equal to a threshold do not activate that channel.
- Motion is fixed-speed rather than proportional; `speed` defaults to `4`.
- The constants `speedMax`, `speedMin`, `speedReverse`, `thSpeedReverse`, and `thSpeedZero` remain in the file but are not used by this controller.

Servo mapping and thumb/other-fingers behavior are otherwise the same as in the single-sensor sketches.

## 10. Buttons and user functions

During normal operation, buttons are debounced by counting consecutive active control-loop iterations. A counter must reach 10 before the associated action occurs. If the input becomes inactive, its counter resets to zero.

This is iteration-based debouncing, not an exact millisecond duration. With the nominal 25 ms delay, ten iterations suggest roughly 250 ms, but analog sampling, serial output, and other processing make the real interval variable.

### 10.1 Calibration button

Ten active iterations invoke `calibration()` again. Calibration is blocking and resets the normalized position.

### 10.2 Thumb button

Ten active iterations toggle `isThumbOpen`. The firmware then busy-waits with 1 ms delays until the button is released. This prevents repeated toggling while the button remains held, but blocks all other processing during that time.

### 10.3 Other-fingers lock button

Ten active iterations toggle `isOtherLock`, followed by the same wait-for-release behaviour.

When locked, the firmware simply stops calling `servoOther.write()` with new position values. It does not send a separate mechanical lock command. The servo library continues to maintain the last attached servo output, so the intended effect is to preserve the last commanded angle while the index continues to move.

### 10.4 Reverse button in v3.0

Ten active iterations toggle `isReversed`, wait for release, and invert the sensor normalization used by the speed controller. It does not reverse the servo endpoint mapping itself.

### 10.5 Reserved button in Mk2

The Mk2 sketch reads `pinButtonTBD`, but its action block contains only a comment and a wait-for-release loop. It therefore has no user-visible function.

## 11. Timing and concurrency characteristics

The firmware is entirely sequential and blocking:

- The main single-sensor and Extra loops include `delay(25)`.
- The startup open-hand wait includes `delay(10)`.
- Calibration starts with `delay(200)` and lasts approximately four seconds.
- Thumb, lock, reverse, and reserved-button handlers can wait indefinitely for release.
- Analog reads are performed synchronously.
- Optional serial printing adds further execution time.

There are no interrupts or timers written explicitly in these sketches for control scheduling. The `Servo` library handles servo signal generation internally, while application logic runs in the foreground.

As a result, the code does not guarantee a hard real-time control frequency. The nominal 25 ms delay corresponds to at most about 40 iterations per second before other work is counted.

## 12. Serial diagnostics

All variants contain a `serialMonitor()` function that reports some combination of:

- Sensor minimum and maximum
- Current sensor reading
- Current speed
- Normalized position
- Index servo output
- Thumb state
- Other-fingers lock state

The v3.0 sketch enables diagnostics with `onSerial = 1`. Mk2 and Extra set `onSerial = 0`, so their diagnostic calls compile but do not print under the default configuration.

`Hackberryv3.0.ino` and the Extra sketch call `Serial.begin(9600)` unconditionally. Mk2 calls it only when `onSerial` is true.

There is no serial command parser or external control protocol; serial is used only for human-readable diagnostics.

## 13. Source-level issues and quirks

These observations describe the checked-in source as it exists. They are important when compiling, porting, or reproducing its behaviour.

### 13.1 Syntax error in v3.0

In `Hackberryv3.0.ino`, the thumb output line is malformed:

```cpp
if(isThumbOpen) servoThumb.write:     else servoThumb.write(outThumbClose);
```

Based on the equivalent Mk2 code, the intended statement was almost certainly:

```cpp
if(isThumbOpen) servoThumb.write(outThumbOpen);
else servoThumb.write(outThumbClose);
```

The checked-in v3.0 file therefore should not be expected to compile without correcting this line.

### 13.2 Uninitialized averaging accumulators

The Mk2 and Extra `readSensor()` functions declare:

```cpp
int i, sval;
```

They then use `sval += analogRead(...)` without first setting `sval = 0`. The Extra `readSensor2()` has the same issue. This produces undefined behaviour because the local accumulator has an indeterminate initial value.

The v3.0 implementation correctly declares:

```cpp
int i = 0, sval = 0;
```

### 13.3 Second-channel clamp in Extra

The Extra sketch clamps `sensorValue2` using `sensorMin` and `sensorMax`, which belong to channel 1:

```cpp
if (sensorValue2 < sensorMin) sensorValue2 = sensorMin;
else if (sensorValue2 > sensorMax) sensorValue2 = sensorMax;
```

The surrounding code maintains `sensorMin2` and `sensorMax2`, so this appears inconsistent with the intended independent two-channel processing. A port should decide explicitly whether to preserve or correct this behaviour.

### 13.4 Calibration range edge cases

None of the sketches guards against a zero-width or invalid calibration range. If `sensorMin == sensorMax`, the Arduino `map()` calculation can involve division by zero. Reliable sensor readings and a non-zero calibration span are therefore implicit assumptions.

### 13.5 Comments and implementation drift

Some pin comments do not match the active pin variables, particularly in the Extra sketch. The executable assignments, rather than nearby comments, should be treated as authoritative when reconstructing hardware connections.

The Extra sketch also leaves calibration-pin setup commented out, unlike the explicit `INPUT_PULLUP` configuration in Mk2.

## 14. Behavioural pseudocode

The common single-sensor controller can be summarized as follows:

```text
configure servos, buttons, sensor pin, and handedness

while calibration has not been requested:
    command index open
    command other fingers open
    command thumb open

run four-second calibration
position = 0

forever:
    update button states
    if recalibration requested:
        run calibration

    raw = average of ten sensor samples
    raw = clamp(raw, calibrated minimum, calibrated maximum)
    normalized = map sensor direction to 0..100

    if normalized is in reverse region:
        speed = -3
    else if normalized is in dead zone:
        speed = 0
    else:
        speed = integer-mapped forward speed

    position = clamp(position + speed, 0, 100)

    command index from position
    if other fingers are not locked:
        command other fingers from position
    command thumb from binary open/closed state

    optionally print diagnostics
    delay 25 ms
```

## 15. Implications for a MuJoCo simulation

For a software-faithful HACKberry simulation, the firmware and physical hand should be treated as separate layers:

```text
Synthetic or recorded sensor signal
              |
              v
Arduino-compatible control algorithm
              |
              v
Three commands: index, other fingers, thumb
              |
              v
Servo dynamics and mechanical transmission
              |
              v
MuJoCo joints, contacts, and grasped objects
```

The simulation should expose three high-level servo commands rather than assuming five independently actuated fingers. A useful controller interface would include:

- `position` in the range 0–100
- `isThumbOpen`
- `isOtherLock`
- Per-hand open/closed servo endpoints
- Calibrated sensor limits
- Variant-specific speed or threshold logic

For an initial model, servo commands can be converted directly into actuator targets. A more detailed model should reproduce the mechanical linkage between servo angle and joint angles. To emulate the firmware accurately, use integer `map()` semantics, the same threshold ordering, and the same blocking/calibration state transitions. For a cleaner research controller, these behaviours can instead be documented and deliberately replaced with time-based updates and bounded floating-point math.

## 16. Summary

The HACKberry firmware is a compact, sensor-driven, three-servo controller. Its central design is a normalized and integrated finger position shared by the index and grouped other fingers, with independent binary thumb positioning and an optional hold on the other-fingers servo. The single-sensor variants provide reverse, dead-zone, and speed-proportional regions, while the Extra variant uses two midpoint thresholds for fixed-speed bidirectional motion.

The software's main sophistication lies in its simple calibration and coordinated control of an underactuated mechanical hand, rather than in a large software architecture. When reproducing it, particular care is needed around handedness, integer mapping, blocking button behaviour, calibration assumptions, and the source-level inconsistencies identified above.
