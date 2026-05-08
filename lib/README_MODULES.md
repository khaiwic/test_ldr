# Line Sensor LDR - Module Structure

## 📁 Project Organization

```
line_sensor_ldr/
├── src/
│   └── main.cpp           ← Main entry point (34 lines only!)
│
├── lib/
│   ├── Config/
│   │   ├── Config.h       ← All pins, constants, PID coefficients
│   │   └── Config.cpp
│   │
│   ├── Motor/
│   │   ├── Motor.h        ← Motor control interface
│   │   └── Motor.cpp      ← Motor init, control, stop functions
│   │
│   ├── Encoder/
│   │   ├── Encoder.h      ← Encoder interface
│   │   └── Encoder.cpp    ← ISR handlers, encoder counting
│   │
│   ├── LineSensor/
│   │   ├── LineSensor.h   ← Sensor interface
│   │   └── LineSensor.cpp ← Calibration, readSensor logic
│   │
│   └── PIDController/
│       ├── PIDController.h ← PID control interface
│       └── PIDController.cpp ← PID task, PI encoder control
```

## 🎯 Module Responsibilities

### **Config** (Configuration)
- All hardware pin definitions
- PWM settings
- PID/PI coefficients
- Threshold constants
- Used by: All other modules

### **Motor** (Motor Control)
- `init()` - Setup PWM pins and channels
- `control(speedA, speedB)` - Set motor speed (-1023 to 1023)
- `stop()` - Emergency stop
- Dependencies: Config

### **Encoder** (Quadrature Encoder)
- `init()` - Setup encoder pins and ISR
- `getEncoderA()`, `getEncoderB()` - Read counts
- `resetEncoders()` - Reset counts
- Private ISR functions handle interrupts
- Dependencies: Config

### **LineSensor** (Line Following)
- `init()` - Setup sensor pins
- `calibrate()` - Interactive calibration (white → black)
- `readSensor()` - Return line error (-3 to +3)
- `isLostLine()` - Check if line is lost
- `printThresholds()` - Debug output
- Logic:
  - 1-3 sensors lit = narrow line (normal operation)
  - 4 sensors lit = medium line
  - 5+ sensors lit = intersection/crossline
- Dependencies: Config

### **PIDController** (Control Loop)
- `init()` - Initialize
- `startPIDTask()` - Start FreeRTOS task on Core 1
- `setGlobalError(float)` - Set line error from Core 0
- `setLostLineFlag(bool)` - Set lost line status
- Static `pidTask()` - Runs 100Hz (10ms interval)
  - Reads encoders
  - Calculates PID output
  - Calls Motor::control()
- Dependencies: Motor, Encoder, Config

## 🔄 Data Flow

```
Core 0 (loop):
  LineSensor::readSensor() → error
  PIDController::setGlobalError(error)
  PIDController::setLostLineFlag(is_lost)
  
Core 1 (task - 100Hz):
  Encoder::getEncoderA/B() → delta
  PIDController::pidTask()
    - Calculate PID output
    - Calculate PI error correction
    - Motor::control(pwmA, pwmB)
```

## 🐛 Debugging Tips

Each module prints its own tag:
- `[MOTOR]` - Motor activity
- `[ENCODER]` - Encoder counts & deltas
- `[LINESENSOR]` - Sensor readings & threshold
- `[PIDCONTROLLER]` - PID calculations & intersection detection

Serial output (115200 baud):
```
[MOTOR] PWM_A: 150, PWM_B: 150
[ENC] A:1234(Δ12) B:1250(Δ13) | err:-0.45 O:-2.25 | PWM A:148 B:152
[NARROW LINE] act=3, error=-0.50
```

## 📝 Modification Guide

To adjust PID gains:
- Edit `Config.h`: `KP_LINE`, `KI_LINE`, `KD_LINE`

To adjust encoder feedback:
- Edit `Config.h`: `KP_EC_A`, `KI_EC_A`, `KP_EC_B`, `KI_EC_B`

To adjust sensor sensitivity:
- Edit `LineSensor::calibrate()`: threshold formula
- Currently: `(Kmax*2 + Kmin*3) / 5` (60% toward black)

To add new functionality:
- Create new folder in `lib/`
- Add `YourModule.h` and `YourModule.cpp`
- Include in `main.cpp`
- Call init functions in `setup()`
