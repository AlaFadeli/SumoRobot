#ifndef MOTORS_H
#define MOTORS_H

#include "types.h"
#include <cstdint>

// ============================================================================
// Motor Module Initialization
// ============================================================================
// Call this once at setup to prepare the motor driver.
// In a real implementation: set GPIO pin modes, initialize PWM channels.
// ============================================================================
void motors_init(void);

// ============================================================================
// Motor Control Functions
// ============================================================================

// ============================================================================
// set_motors - Send a command to both motors
// ============================================================================
// command: motor_command_t structure with:
//   - left_dir: MOTOR_DIR_FORWARD/MOTOR_DIR_BACKWARD/MOTOR_DIR_STOP
//   - right_dir: same
//   - left_speed: 0-255 PWM duty cycle
//   - right_speed: 0-255 PWM duty cycle
//
// This function encapsulates the motor command, making the FSM code cleaner.
// Instead of calling multiple functions to set each motor, the FSM just
// sends one command struct.
//
// Hardware implementation (when motors are connected):
// - Set left direction GPIO pin(s) HIGH/LOW based on left_dir
// - Set right direction GPIO pin(s) HIGH/LOW based on right_dir
// - Set left motor PWM duty cycle to left_speed (0-255)
// - Set right motor PWM duty cycle to right_speed (0-255)
// - Typical motor driver: TB6612FNG, DRV8833, BTS7960
//
// For NOW (simulation): This function prints the command to serial
// so we can test the FSM logic without any hardware connected.
// ============================================================================
void set_motors(motor_command_t command);

// ============================================================================
// stop_motors - Convenience function: stop both motors immediately
// ============================================================================
// Returns both motors to STOP state with 0 speed.
// Hardware: Set both direction pins to stop and PWM to 0.
// Simulation: Prints "Motors: STOP" to serial.
// ============================================================================
void stop_motors(void);

// ============================================================================
// set_speed - Set motor speed only (maintain current direction)
// ============================================================================
// speed: 0-255 PWM range (0 = stopped, 255 = full speed)
// motor: LEFT, RIGHT, or BOTH (use bitwise OR: LEFT | RIGHT)
// ============================================================================
void set_speed(int speed, int motor);

// ============================================================================
// set_direction - Set motor direction only (maintain current speed)
// ============================================================================
// dir: MOTOR_DIR_FORWARD, MOTOR_DIR_BACKWARD, MOTOR_DIR_STOP
// motor: LEFT, RIGHT, or BOTH
// ============================================================================
void set_direction(motor_dir_t dir, int motor);

// ============================================================================
// Simulated Motor Mode
// ============================================================================
// Initialize simulated motor state for testing without hardware.
// This sets up default stopped state and configures the simulation mode.
// ============================================================================
void begin_simulated_motor_mode(void);

// ============================================================================
// NOTE: When hardware becomes available, replace the simulation below
// with actual GPIO/PWM control. The function signatures remain identical.
// ============================================================================

#endif // MOTORS_H