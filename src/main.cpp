#include "types.h"
#include "motors.h"
#include "sensors.h"
#include <Arduino.h>

// ============================================================================
// TEST: Motor Logic Without Hardware
// ============================================================================
// Demonstrates motor functions work without physical hardware.
// Uses simulated state and prints commands to serial.
// ============================================================================

// Define a built-in LED pin for simulation (not needed on real ESP32,
// but helps when testing logic on Linux)
// On real ESP32: LED_BUILTIN is automatically defined by Arduino
// For now, we'll use GPIO 2 as a simulation pin
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

void setup() {
    // Initialize serial communication
    Serial.begin(115200);
    
    // Wait for serial port to connect
    while (!Serial) {
        delay(10);
    }
    
    Serial.println("=== Motor Logic Test (No Hardware) ===");
    
    // Initialize motor module
    motors_init();
    
    // Switch to simulated mode (prints commands instead of driving hardware)
    begin_simulated_motor_mode();
    
    // NOTE: We DO NOT blink LED here to avoid confusion.
    // The focus is on motor logic, not LED behavior.
    // If you want LED testing, see the separate ESP32 blink sketch.
    
    // ==========================================================================
    // TEST SEQUENCE: Demonstrate various motor commands
    // ==========================================================================
    
    // 1. Stop motors (initial state)
    Serial.println("TEST 1: Stop motors");
    stop_motors();
    safe_delay(1000);
    
    // 2. Forward full speed
    Serial.println("TEST 2: Forward full speed");
    {
        motor_command_t forward = {
            .left_dir = MOTOR_DIR_FORWARD,
            .right_dir = MOTOR_DIR_FORWARD,
            .left_speed = 255,
            .right_speed = 255
        };
        set_motors(forward);
        safe_delay(1000);
    }
    
    // 3. Left forward, right backward (turn in place right)
    Serial.println("TEST 3: Turn right in place");
    {
        motor_command_t turn_right = {
            .left_dir = MOTOR_DIR_FORWARD,
            .right_dir = MOTOR_DIR_BACKWARD,
            .left_speed = 150,
            .right_speed = 150
        };
        set_motors(turn_right);
        safe_delay(1000);
    }
    
    // 4. Stop
    Serial.println("TEST 4: Stop");
    stop_motors();
    safe_delay(1000);
    
    // 5. Set speed individually (left only)
    Serial.println("TEST 5: Set left speed only (100)");
    set_speed(100, LEFT);
    safe_delay(500);
    
    // 6. Set direction individually (right backward)
    Serial.println("TEST 6: Set right direction backward");
    set_direction(MOTOR_DIR_BACKWARD, RIGHT);
    safe_delay(500);
    
    // 7. Full stop
    Serial.println("TEST 7: Full stop");
    stop_motors();
    safe_delay(1000);
    
    // 8. Demonstrate BOTH motors
    Serial.println("TEST 8: Set speed for BOTH motors");
    set_speed(200, BOTH);
    safe_delay(500);
    
    Serial.println("=== Motor Test Complete ===");
    Serial.println("All commands printed above - no motors connected,");
    Serial.println("but the FSM logic can be tested safely.");
}

// ============================================================================
// loop - Empty for this test
// ============================================================================
void loop() {
    // Nothing to repeat in this test
}

// Helper function - same as in strategy.cpp
void safe_delay(uint32_t ms) {
    delay(ms);
}