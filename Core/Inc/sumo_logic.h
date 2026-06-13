/**
 ******************************************************************************
 * @file    sumo_logic.h
 * @brief   Header file for Sumo Robot Logical Control
 * @details Three forward-facing ToF sensors (Left-oblique, Center, Right-oblique).
 * Control Target: Always maintain the minimum reading on the center ToF,
 * meaning the robot directly faces the opponent, then execute a full-speed strike.
 ******************************************************************************
 */

#ifndef SUMO_LOGIC2_H
#define SUMO_LOGIC2_H

#include <stdint.h>
#include <stdbool.h>


/* ============================================================
 * Hardware Parameters Configuration
 * ============================================================ */

/** ToF sensor valid status threshold; readings with status <= this value are considered valid */
#define TOF_RANGE_THRESH        5
#define ENEMY_DETECT_THRESH_MM  800
#define ENEMY_SIDE_ERROR_MM     300
#define ENEMY_SIDE_FRONT_ERROR_MM 300
#define ALIGN_MARGIN_MM         30

/* ============================================================
 * Control Loop Configuration
 * ============================================================ */

/** Proportional (P) tracking coefficient: Error(mm) * KP_TRACKING = Steering PWM Offset */
#define KP_TRACKING             0.3f
#define MAX_STEER_PWM           400
#define SEARCH_SPIN_PWM         300

/* ============================================================
 * IR Debounce Parameters
 * IR_DEBOUNCE_COUNT: Consecutive matching readings required to toggle state to prevent false positives
 * ============================================================ */
#define IR_DEBOUNCE_COUNT             3

/* ============================================================
 * Evade Direction Enumeration
 * ============================================================ */
typedef enum {
    EVADE_DIR_NONE = 0,
    EVADE_DIR_FRONT,
    EVADE_DIR_REAR,
    EVADE_DIR_LEFT,
    EVADE_DIR_RIGHT,
    EVADE_DIR_FRONT_LEFT,
    EVADE_DIR_FRONT_RIGHT,
    EVADE_DIR_REAR_LEFT,
    EVADE_DIR_REAR_RIGHT,
    EVADE_DIR_DIAG_FL_RR,
    EVADE_DIR_DIAG_FR_RL,
    EVADE_DIR_ALL,
} EvadeDirection_t;

/* ============================================================
 * Robot State Machine Enumeration
 * ============================================================ */
typedef enum {
    STATE_IDLE   = 0,   /**< Waiting for judge start signal; forced system stop */
    STATE_SEARCH,       /**< No target detected; spin in-place to sweep ring */
    STATE_TRACK,        /**< Opponent detected but unaligned; apply differential steering correction */
    STATE_ATTACK,       /**< Locked onto target; execute maximum throttle charge */
    STATE_EVADE,        /**< Ring boundary line triggered; execute emergency escape maneuvers */
} RobotState;

/* ============================================================
 * Data Structure Definitions
 * ============================================================ */

typedef struct {
    /* Raw ToF distance readings in millimeters */
    uint16_t left_mm;
    uint16_t front_mm;
    uint16_t right_mm;

    /* ToF hardware status codes */
    uint8_t  left_status;
    uint8_t  front_status;
    uint8_t  right_status;

    /* Debounced IR boundary sensor flags */
    bool     ir_fl;             /**< Front-Left  IR Sensor */
    bool     ir_fr;             /**< Front-Right IR Sensor */
    bool     ir_rl;             /**< Rear-Left   IR Sensor */
    bool     ir_rr;             /**< Rear-Right  IR Sensor */

    /* Derived parameters */
    bool             line_detected;
    EvadeDirection_t evade_direction;

    /* External control signals */
    bool     judge_start;       /**< Remote start signal from master judge module */
} Sumo_InputData_t;


typedef struct {
    /* Tracking error: positive = enemy is to the left, negative = enemy is to the right */
    float    tracking_error_mm;

    /* P-control steering offset output, bounded within [-MAX_STEER_PWM, +MAX_STEER_PWM] */
    float    steer_output;

    /* Alignment assessment flags */
    bool     is_detected;       /**< True if opponent is caught by any of the ToF sensors */
    bool     is_aligned;        /**< True if front_mm is the lowest value among all three with a specific tolerance */

    /* Individual target acquisition flags */
    bool     enemy_left;
    bool     enemy_front;
    bool     enemy_right;
} Sumo_NavResult_t;


typedef struct {
    int16_t left_pwm;   /**< Left motor PWM channel: positive = forward, negative = reverse */
    int16_t right_pwm;  /**< Right motor PWM channel: positive = forward, negative = reverse */
} Sumo_MotorOutput_t;


/* ============================================================
 * Function Prototypes
 * ============================================================ */

/**
 * @brief  Reads physical IR pins and processes debounce filter updates.
 * @param  inputs: Pointer to input data structure to update.
 */
void             IR_ReadSensors(Sumo_InputData_t *inputs);

/**
 * @brief  Computes spatial vector escape directions based on active IR triggers.
 * @param  fl: Front-Left sensor state.
 * @param  fr: Front-Right sensor state.
 * @param  rl: Rear-Left sensor state.
 * @param  rr: Rear-Right sensor state.
 * @return Best matched recovery direction enum.
 */
EvadeDirection_t IR_ComputeEvadeDirection(bool fl, bool fr, bool rl, bool rr);

/**
 * @brief  Executes Finite State Machine transitions.
 * @param  current: Current active state of the robot.
 * @param  inputs: Pointer to updated sensor structures.
 * @param  nav: Pointer to calculated tracking attributes.
 * @return Evaluated next active state.
 */
RobotState Sumo_UpdateFSM(RobotState current, const Sumo_InputData_t *inputs, const Sumo_NavResult_t *nav);

/**
 * @brief  Calculates tracking offsets and runs P-loop steering computations.
 * @param  inputs: Pointer to updated sensor structures.
 * @param  nav: Pointer to tracking and navigation status destination.
 */
void Sumo_ComputeTracking(const Sumo_InputData_t *inputs, Sumo_NavResult_t *nav);

/**
 * @brief  Maps structural states to final motor PWM duties using differential mixing.
 * @param  state: Active FSM operational state.
 * @param  inputs: Pointer to updated sensor structures.
 * @param  nav: Pointer to tracking attributes.
 * @param  base_pwm: Baseline cruise speed PWM.
 * @param  max_pwm: Maximum allowable system PWM saturation limit.
 * @param  out: Target structure to store combined left and right wheel duties.
 */
void Sumo_GetMotorPWM(RobotState state,
                      const Sumo_InputData_t *inputs,
                      const Sumo_NavResult_t *nav,
                      int16_t base_pwm, int16_t max_pwm,
                      Sumo_MotorOutput_t *out);

#endif /* SUMO_LOGIC2_H */
