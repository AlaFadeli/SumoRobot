# ESP32 Sumo Robot - Development Guide

## Phase 1: Getting Started with ESP32 Connection

### 1. Project Structure
Your project directory should look like this:

```
/home/alaeddine/repos/automotive/projects/sumorobot/
├── platformio.ini      ; Project configuration
├── include/            ; Header files (.h)
│   ├── types.h
│   ├── sensors.h
│   ├── motors.h
│   └── strategy.h
├── src/                ; Source files (.cpp)
│   ├── main.cpp
│   ├── sensors.cpp
│   ├── motors.cpp
│   └── strategy.cpp
├── test/               ; Test scripts (optional)
└── .git/               ; Version control
```

### 2. platformio.ini Configuration
Your `platformio.ini` should minimally contain:

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
```

**Key settings explained:**
- `platform = espressif32`: The ESP32 microcontroller platform
- `board = esp32dev`: The generic ESP32 development board
- `framework = arduino`: Uses the Arduino framework (easiest for C++ beginners)
- `monitor_speed = 115200`: Serial monitor baud rate

### 3. First Program: Blink LED

The traditional "Hello World" of embedded systems is blinking the built-in LED.

**`src/main.cpp` - Minimal version:**

```cpp
#include <Arduino.h>

void setup() {
    // Initialize serial communication for debugging
    Serial.begin(115200);
    
    // Wait for serial port to connect (needed for native USB)
    while (!Serial) {
        delay(10);
    }
    
    Serial.println("ESP32 System Initialized");
}

void loop() {
    // Blink the built-in LED
    // Most ESP32 boards have LED_BUILTIN defined
    digitalWrite(LED_BUILTIN, HIGH);  // Turn LED on
    delay(500);                       // Wait 500ms
    digitalWrite(LED_BUILTIN, LOW);   // Turn LED off
    delay(500);                       // Wait 500ms
}
```

**How this works (C++ concepts for Python programmers):**
- `setup()` runs once when the ESP32 starts/resets
- `loop()` runs repeatedly forever
- `digitalWrite(pin, value)` sets a pin to HIGH (5V/3.3V) or LOW (0V)
- `delay(ms)` blocks execution for the specified milliseconds
- `Serial.print()` sends text over USB to your computer

### 4. Compiling and Uploading

**Terminal commands (as you specified):**

```bash
# From the project directory (/home/alaeddine/repos/automotive/projects/sumorobot/)
pio run          ; Compile the C++ code for ESP32
pio run -t upload ; Compile AND upload to the ESP32 board
```

**After uploading, monitor the serial output:**

```bash
pio device monitor -b 115200
```

This opens a terminal showing what the ESP32 is printing (your `Serial.println()` statements).

### 5. Verifying Your ESP32 Works

**Expected output in the serial monitor:**
```
ESP32 System Initialized
```
(appears once at startup)

The LED on your ESP32 board should be blinking on/off every 500ms.

### 6. ESP32 Pin Reference (Important for Sumo Robot)

The ESP32 has many GPIO pins. For sumo robotics, you'll typically use:

**Power Pins:**
- `VIN`: Input voltage (7-12V for motor driver power)
- `5V`: Regulated 5V output
- `3.3V`: Logic level voltage (sensors use this)
- `GND`: Ground (common with motor driver and sensors)

**Common GPIO Usage:**
- GPIO 2: Often used as boot mode pin, avoid using for outputs
- GPIO 4, 5, 18, 19, 21, 22, 23: Good for opponent IR sensors
- GPIO 32, 33, 34, 35: Analog input pins (can also be digital)
- GPIO 12, 13, 14, 27: PWM outputs (perfect for motor speed control)
- GPIO 25, 26: Can be used for additional I/O

**⚠️ Important: Do NOT connect motors directly to ESP32!**
- ESP32 GPIO pins provide MAXIMUM 12mA current
- Motors draw Amps - they will damage the ESP32
- ALWAYS use a motor driver (TB6612, DRV8833, or similar)

### 7. Next Steps Before Robot Logic

Before we implement the sumo robot logic, ensure you can:

1. ✅ **Blink the built-in LED** (you've done this with the minimal main.cpp)
2. ✅ **Read the serial monitor** - confirm `pio device monitor -b 115200` works
3. ✅ **Understand pin mapping** - which ESP32 GPIO goes where
4. ✅ **Compile without errors** - `pio run` succeeds

### 8. When You're Ready for Robot Logic

Once the basic ESP32 connection is working, we'll progress to:

**Phase 2: Motor Abstraction**
- Create functions to control left/right motor speed and direction
- Learn about PWM (Pulse Width Modulation) for motor speed control
- Simple: `set_motors(left_speed, left_dir, right_speed, right_dir)`

**Phase 3: Sensor Abstraction**
- Read IR opponent sensors connected to GPIO pins
- Read edge sensors for arena boundary detection
- Understand digital vs analog readings

**Phase 4: Finite State Machine**
- Implement the SEARCH → ATTACK → EDGE_ESCAPE logic
- State transitions based on sensor input

**Phase 5: Complete Autonomous Robot**
- Full sumo competition logic
- Decision making and strategy selection

---

**Ready to begin Phase 1?** 

Your task for now:
1. Confirm `platformio.ini` has the correct ESP32 settings
2. Create the minimal `src/main.cpp` with the blink sketch
3. Run `pio run -t upload` to upload to your ESP32
4. Run `pio device monitor -b 115200` to see the output
5. Confirm the built-in LED is blinking

Once you confirm these steps work, let me know and we'll proceed to Phase 2: Motor Abstraction.