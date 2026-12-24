# Wiring Guide — 2-DOF IK Robotic Arm

## Connection Table

| Arduino Pin | Wire Colour | Connects To |
|-------------|-------------|-------------|
| Pin 9       | Orange / Yellow | Servo 1 (Shoulder) — Signal |
| Pin 10      | Orange / Yellow | Servo 2 (Elbow) — Signal |
| GND         | Black | External 5V supply — Negative terminal |
| *(no connection)* | | External 5V supply Positive → Both servo Red (VCC) wires |
| *(no connection)* | | External 5V supply Negative → Both servo Brown/Black (GND) wires |

## ASCII Wiring Diagram

```
┌─────────────────────────────────────────────────────────────┐
│                        ARDUINO UNO                          │
│                                                             │
│   Pin 9  ──────────────────────────── SERVO 1 (Shoulder)   │
│                                       [Signal: Orange/Yel]  │
│   Pin 10 ──────────────────────────── SERVO 2 (Elbow)      │
│                                       [Signal: Orange/Yel]  │
│   GND ────────────┐                                         │
│                   │                                         │
└───────────────────┼─────────────────────────────────────────┘
                    │
                    │  (GND shared — CRITICAL)
                    │
┌───────────────────┼─────────────────────────────────────────┐
│  EXTERNAL         │                                         │
│  5V / 2A  ────────┘ (−) ────────────── Both servo GND      │
│  SUPPLY    ────────── (+) ────────────── Both servo VCC     │
│                                       [Red wires]           │
└─────────────────────────────────────────────────────────────┘
```

## ⚠️ Critical Power Warning

**DO NOT** power servos from the Arduino's 5V pin.

- Hobby servos can draw **500 mA – 1 A each at stall**
- The Arduino's onboard 5V regulator is rated for **~400 mA total**
- Overloading it causes **voltage drops, random resets, and permanent damage**

**Always use an external 5V 2A supply for the servos.**  
The only connection between the Arduino and the external supply is a **shared GND**.

## Servo Connector Pinout (Standard 3-Wire)

```
  Servo connector (looking at wire-end):
  ┌─────────────────────┐
  │  GND  VCC  Signal   │
  │  [●]  [●]   [●]    │
  │ Brown  Red  Orange  │
  └─────────────────────┘
  (colours may vary by brand — always verify with datasheet)
```

## Servo Signal Pins Used

| Joint | Pin | Servo Type (Recommended) |
|-------|-----|--------------------------|
| Shoulder (Joint 1) | **Pin 9** | MG996R (for heavier arms) or SG90 |
| Elbow (Joint 2) | **Pin 10** | SG90 (elbow load is lighter) |

> **Note:** The Servo library sends 50 pulses per second on these two pins, which is the standard signal for hobby servos.

## Mounting the Links on the Servos

The angles in the sketch are only right when the links sit on the servos the way the sketch expects. At the start it turns both servos to 90° for a moment. Fix the links so that they stand like this at 90°:

| Setting at the top of the sketch | Link 1 (shoulder to elbow) | Link 2 (elbow to tip) | Tip is then at |
|---|---|---|---|
| `ELBOW_UP = true` (as delivered) | straight up | level, pointing forward | x = 90, y = 120 |
| `ELBOW_UP = false` | level, pointing forward | straight up | x = 120, y = 90 |

### If a link is a few degrees off

The teeth on a servo horn do not allow every angle. Correct the rest at the top of `inverse_kinematics_arm.ino`:

```cpp
const float SHOULDER_OFFSET = ELBOW_UP ?   0.0 : 90.0;
const float ELBOW_OFFSET    = ELBOW_UP ? 180.0 :  0.0;
```

Look at the arm at 90° and 90°. If link 1 leans 5° forward instead of standing straight up, add 5 to `SHOULDER_OFFSET`. If link 2 hangs 5° down instead of being level, add 5 to `ELBOW_OFFSET`. If a link leans the other way, subtract.

### Which elbow side?

With `ELBOW_UP = true` the elbow never goes below the shoulder joint. With `false` the elbow hangs down: even for a point level with the shoulder it can go 90 mm below it, so the shoulder must stand that much higher above the table.
