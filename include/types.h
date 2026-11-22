#ifndef TYPES_H
#define TYPES_H

#include <cstdint>

// ============================================================================
// C++ ENUMERATIONS
// ============================================================================

// Robot operating states - the Finite State Machine states
typedef enum {
    ROBOT_STATE_SEARCH,
    ROBOT_STATE_ATTACK,
    ROBOT_STATE_EDGE_ESCAPE
} robot_state_t;

// Sensor reading values
typedef enum {
    SENSOR_OFF = 0,
    SENSOR_ON = 1
} sensor_value_t;

// Motor direction control
typedef enum {
    MOTOR_DIR_FORWARD = 1,
    MOTOR_DIR_BACKWARD = -1,
    MOTOR_DIR_STOP = 0
} motor_dir_t;

// Motor sides for set_speed/set_direction
typedef enum {
    LEFT = 0,
    RIGHT = 1,
    BOTH = 2
} motor_side_t;

// ============================================================================
// SHARED STRUCTURES
// ============================================================================

typedef struct {
    sensor_value_t left_edge;
    sensor_value_t right_edge;
    sensor_value_t front_center;
    sensor_value_t left_side;
    sensor_value_t right_side;
} sensor_snapshot_t;

typedef struct {
    motor_dir_t left_dir;
    motor_dir_t right_dir;
    int left_speed;
    int right_speed;
} motor_command_t;

// ============================================================================
// FUNCTION DECLARATIONS
// ============================================================================

void hardware_init(void);
sensor_snapshot_t read_sensors(void);
void set_motors(motor_command_t command);
void fsm_tick(void);
robot_state_t get_current_state(void);
void set_robot_state(robot_state_t new_state);
void safe_delay(uint32_t ms);

#endif // TYPES_H