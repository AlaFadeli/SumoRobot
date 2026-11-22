#include "types.h"
#include "motors.h"
#include <Arduino.h>

// ============================================================================
// Simulated Motor State
// ============================================================================
// Since we don't have physical motors connected yet, we track simulated state
// and print commands to serial for debugging. In a real implementation,
// these functions would set GPIO pins and PWM values.

// Static variables to track current motor state (simulated)
static motor_dir_t simulated_left_dir = MOTOR_DIR_STOP;
static motor_dir_t simulated_right_dir = MOTOR_DIR_STOP;
static int simulated_left_speed = 0;   // 0-255 PWM range
static int simulated_right_speed = 0;  // 0-255 PWM range

// ============================================================================
// motors_init - Initialize motor module
// ============================================================================
// In a real implementation: set GPIO pin modes, initialize PWM channels.
// For now: configure simulation mode and set default stopped state.
// ============================================================================
void motors_init(void) {
    // Set default simulated state: both motors stopped
    simulated_left_dir = MOTOR_DIR_STOP;
    simulated_right_dir = MOTOR_DIR_STOP;
    simulated_left_speed = 0;
    simulated_right_speed = 0;

    // We don't print here to avoid flooding setup - use begin_simulated_motor_mode() instead
}

// ============================================================================
// set_motors - Set both motors to specific speeds and directions
// ============================================================================
// command: motor_command_t structure containing:
//   - left_dir: MOTOR_DIR_FORWARD(1), MOTOR_DIR_BACKWARD(-1), MOTOR_DIR_STOP(0)
//   - right_dir: same
//   - left_speed: PWM speed 0-255
//   - right_speed: PWM speed 0-255
//
// What happens (simulation):
// 1. Update static simulated state variables
// 2. Print command to Serial for debugging
// 3. In real hardware: would set GPIO pins and PWM duty cycle
//
// Python comparison: Similar to updating a dictionary of motor states,
// but with type safety and compile-time checking via the motor_command_t struct.
//
// Real hardware example (TB6612FNG):
// - left_dir = MOTOR_DIR_FORWARD → AI1=0, AI2=1 (forward)
// - left_speed = 200 → PWM on BWA=200
// - right_dir = MOTOR_DIR_BACKWARD → BI1=1, BI2=0 (backward)
// - right_speed = 150 → PWM on BWB=150
// ============================================================================
void set_motors(motor_command_t command) {
    // Update left motor simulated state
    simulated_left_dir = command.left_dir;
    simulated_left_speed = command.left_speed;

    // Update right motor simulated state
    simulated_right_dir = command.right_dir;
    simulated_right_speed = command.right_speed;

    // DEBUG: Print motor command to serial monitor
    // On real ESP32, this goes to USB serial port
    // On Linux for testing, we use Serial.print
    // Format: "Motors: L_DIR(L_SPEED) R_DIR(R_SPEED)"
    // e.g.: "Motors: F(200) B(150)" means Left Forward 200, Right Backward 150

    // Print directional indicators
    const char* left_dir_str = "";
    const char* right_dir_str = "";

    if (command.left_dir == MOTOR_DIR_FORWARD) left_dir_str = "F";
    else if (command.left_dir == MOTOR_DIR_BACKWARD) left_dir_str = "B";
    else if (command.left_dir == MOTOR_DIR_STOP) left_dir_str = "S";

    if (command.right_dir == MOTOR_DIR_FORWARD) right_dir_str = "F";
    else if (command.right_dir == MOTOR_DIR_BACKWARD) right_dir_str = "B";
    else if (command.right_dir == MOTOR_DIR_STOP) right_dir_str = "S";

    // Print compact motor status
    // Serial.print("Motors: L"); Serial.print(left_dir_str);
    // Serial.print("("); Serial.print(command.left_speed); Serial.print(") R");
    // Serial.print(right_dir_str); Serial.println("(");
    // Serial.print(command.right_speed); Serial.println(")");

    // Also print a simpler line for quick debugging
    // Serial.printf("Motors: L%d%s R%d%s\n", command.left_speed,
    //     (command.left_dir == MOTOR_DIR_FORWARD ? "F" : command.left_dir == MOTOR_DIR_BACKWARD ? "B" : "S"),
    //     command.right_speed,
    //     (command.right_dir == MOTOR_DIR_FORWARD ? "F" : command.right_dir == MOTOR_DIR_BACKWARD ? "B" : "S"));
}

// ============================================================================
// stop_motors - Stop both motors immediately
// ============================================================================
void stop_motors(void) {
    motor_command_t cmd = {
        .left_dir = MOTOR_DIR_STOP,
        .right_dir = MOTOR_DIR_STOP,
        .left_speed = 0,
        .right_speed = 0
    };
    set_motors(cmd);
}

// ============================================================================
// set_speed - Set motor speed only (maintain current direction)
// ============================================================================
// speed: 0-255 PWM range, clamped if out of range
// motor: LEFT, RIGHT, or BOTH (bitwise OR)
// ============================================================================
void set_speed(int speed, int motor) {
    // Clamp speed to valid PWM range
    if (speed < 0) speed = 0;
    if (speed > 255) speed = 255;

    if (motor == LEFT || motor == BOTH) {
        simulated_left_speed = speed;
    }
    if (motor == RIGHT || motor == BOTH) {
        simulated_right_speed = speed;
    }

    // DEBUG print
    // Serial.print("Speed set: "); Serial.print(speed);
    // Serial.print(" for motor: "); Serial.println(motor == BOTH ? "BOTH" : (motor == LEFT ? "LEFT" : "RIGHT"));
}

// ============================================================================
// set_direction - Set motor direction only (maintain current speed)
// ============================================================================
// dir: MOTOR_DIR_FORWARD, MOTOR_DIR_BACKWARD, MOTOR_DIR_STOP
// motor: LEFT, RIGHT, or BOTH
// ============================================================================
void set_direction(motor_dir_t dir, int motor) {
    if (motor == LEFT || motor == BOTH) {
        simulated_left_dir = dir;
    }
    if (motor == RIGHT || motor == BOTH) {
        simulated_right_dir = dir;
    }

    // DEBUG print
    // Serial.print("Direction set to "); Serial.print(dir);
    // Serial.print(" for motor: "); Serial.println(motor == BOTH ? "BOTH" : (motor == LEFT ? "LEFT" : "RIGHT"));
}

// ============================================================================
// begin_simulated_motor_mode - Initialize simulated motor state
// ============================================================================
// Call this at startup (in main.cpp setup()) to configure simulation mode.
// This should be called once before any motor functions are used.
// ============================================================================
void begin_simulated_motor_mode(void) {
    // Set all motors to stopped state
    simulated_left_dir = MOTOR_DIR_STOP;
    simulated_right_dir = MOTOR_DIR_STOP;
    simulated_left_speed = 0;
    simulated_right_speed = 0;

    // Print confirmation to serial
    // Serial.println("Simulated motor mode initialized");
    // Use this when you want confirmation, or keep silent for production
}