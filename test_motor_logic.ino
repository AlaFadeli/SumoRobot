#include "types.h"
#include "motors.h"
#include "sensors.h"
#include <Arduino.h>

// ============================================================================
// TEST: Motor Logic Without Hardware
// ============================================================================
// This test demonstrates that motor functions work correctly
// without any physical hardware connected.
// It uses simulated state and prints commands to serial.
//
// Expected: You should see motor commands printed to serial monitor,
// but motors won't actually move (because none are connected!).
// ============================================================================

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
    
    // ==========================================================================
    // TEST SEQUENCE: Demonstrate various motor commands
    // ==========================================================================
    
    // 1. Stop motors (initial state)
    // Serial.println("TEST 1: Stop motors");
    stop_motors();
    safe_delay(1000);
    
    // 2. Forward full speed
    // Serial.println("TEST 2: Forward full speed");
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
    // Serial.println("TEST 3: Turn right in place");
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
    // Serial.println("TEST 4: Stop");
    stop_motors();
    safe_delay(1000);
    
    // 5. Set speed individually
    // Serial.println("TEST 5: Set left speed only");
    set_speed(100, LEFT);
    safe_delay(500);
    
    // 6. Set direction individually
    // Serial.println("TEST 6: Set right direction backward");
    set_direction(MOTOR_DIR_BACKWARD, RIGHT);
    safe_delay(500);
    
    // 7. Full stop
    // Serial.println("TEST 7: Full stop");
    stop_motors();
    safe_delay(1000);
    
    Serial.println("=== Motor Test Complete ===");
}

// ============================================================================
// loop - Empty for this test
// ============================================================================
void loop() {
    // Nothing to repeat in this test
}

// Helper function used (same as in strategy.cpp)
void safe_delay(uint32_t ms) {
    delay(ms);
}