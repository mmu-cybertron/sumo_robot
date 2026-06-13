/**
 ******************************************************************************
 * @file    sumo_logic.c
 * @brief   Sumo Robot FSM State Machine, Enemy Tracking Control, and Motor PWM
 * @details
 * Control Strategy:
 * Three ToF sensors are mounted facing forward (Left-oblique 40° / Center / Right-oblique 40°).
 * A Proportional (P) control loop adjusts steering to maintain the minimum distance on the
 * center ToF (ensuring the robot faces the enemy directly). Once aligned, it charges at full speed.
 *
 * Execution Order (in the main infinite loop):
 * 1. Hardware Layer: Populate Sumo_InputData_t
 * 2. Sumo_ComputeTracking()  → Populate Sumo_NavResult_t
 * 3. Sumo_UpdateFSM()        → Update RobotState
 * 4. Sumo_GetMotorPWM()      → Output Left/Right PWM duties
 ******************************************************************************
 */
#include "main.h"
#include "sumo_logic.h"
#include <stdbool.h>
#include <stdint.h>


/* ============================================================
 * Internal Utility Macros
 * ============================================================ */
#define CLAMP(val, lo, hi)  ((val) < (lo) ? (lo) : ((val) > (hi) ? (hi) : (val)))

/* ============================================================
 * Internal Helper: Validate single ToF sensor reading
 * ============================================================ */
static inline bool TOF_IsValid(uint8_t status, uint16_t dist_mm)
{
    return (status <= TOF_RANGE_THRESH) && (dist_mm > 0);
}

static inline bool IR_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET);
}


/* ============================================================
 * IR_ReadSensors
 * ============================================================ */
void IR_ReadSensors(Sumo_InputData_t *inputs)
{
    static uint8_t cnt_fl = 0, cnt_fr = 0, cnt_rl = 0, cnt_rr = 0;
    static bool    deb_fl = false, deb_fr = false;
    static bool    deb_rl = false, deb_rr = false;

    bool raw_fl = IR_ReadPin(GPIOB, GPIO_PIN_0);
    bool raw_fr = IR_ReadPin(GPIOB, GPIO_PIN_1);
    bool raw_rl = IR_ReadPin(GPIOB, GPIO_PIN_2);
    bool raw_rr = IR_ReadPin(GPIOB, GPIO_PIN_10);

    /* Front Left (FL) Debounce */
    if (raw_fl) { if (cnt_fl < IR_DEBOUNCE_COUNT) cnt_fl++;
                  if (cnt_fl >= IR_DEBOUNCE_COUNT) deb_fl = true; }
    else        { cnt_fl = 0; deb_fl = false; }

    /* Front Right (FR) Debounce */
    if (raw_fr) { if (cnt_fr < IR_DEBOUNCE_COUNT) cnt_fr++;
                  if (cnt_fr >= IR_DEBOUNCE_COUNT) deb_fr = true; }
    else        { cnt_fr = 0; deb_fr = false; }

    /* Rear Left (RL) Debounce */
    if (raw_rl) { if (cnt_rl < IR_DEBOUNCE_COUNT) cnt_rl++;
                  if (cnt_rl >= IR_DEBOUNCE_COUNT) deb_rl = true; }
    else        { cnt_rl = 0; deb_rl = false; }

    /* Rear Right (RR) Debounce */
    if (raw_rr) { if (cnt_rr < IR_DEBOUNCE_COUNT) cnt_rr++;
                  if (cnt_rr >= IR_DEBOUNCE_COUNT) deb_rr = true; }
    else        { cnt_rr = 0; deb_rr = false; }

    inputs->ir_fl = deb_fl;
    inputs->ir_fr = deb_fr;
    inputs->ir_rl = deb_rl;
    inputs->ir_rr = deb_rr;

    inputs->line_detected   = (deb_fl || deb_fr || deb_rl || deb_rr);
    inputs->evade_direction = inputs->line_detected
                              ? IR_ComputeEvadeDirection(deb_fl, deb_fr,
                                                         deb_rl, deb_rr)
                              : EVADE_DIR_NONE;
}

/* ============================================================
 * IR_ComputeEvadeDirection
 * ============================================================ */
EvadeDirection_t IR_ComputeEvadeDirection(bool fl, bool fr, bool rl, bool rr)
{
    if ( fl &&  fr &&  rl &&  rr) return EVADE_DIR_ALL;
    if ( fl &&  fr && !rl && !rr) return EVADE_DIR_FRONT;
    if (!fl && !fr &&  rl &&  rr) return EVADE_DIR_REAR;
    if ( fl && !fr &&  rl && !rr) return EVADE_DIR_LEFT;
    if (!fl &&  fr && !rl &&  rr) return EVADE_DIR_RIGHT;
    if ( fl && !fr && !rl &&  rr) return EVADE_DIR_DIAG_FL_RR;
    if (!fl &&  fr &&  rl && !rr) return EVADE_DIR_DIAG_FR_RL;
    if ( fl && !fr && !rl && !rr) return EVADE_DIR_FRONT_LEFT;
    if (!fl &&  fr && !rl && !rr) return EVADE_DIR_FRONT_RIGHT;
    if (!fl && !fr &&  rl && !rr) return EVADE_DIR_REAR_LEFT;
    if (!fl && !fr && !rl &&  rr) return EVADE_DIR_REAR_RIGHT;

    /* 3-Sensor Fallbacks */
    if ( fl &&  fr &&  rl && !rr) return EVADE_DIR_FRONT;
    if ( fl &&  fr && !rl &&  rr) return EVADE_DIR_FRONT;
    if ( fl && !fr &&  rl &&  rr) return EVADE_DIR_REAR;
    if (!fl &&  fr &&  rl &&  rr) return EVADE_DIR_REAR;

    return EVADE_DIR_NONE;
}

/* ============================================================
 * Sumo_ComputeTracking
 *
 * Calculates steering error and P-control output:
 * tracking_error_mm = left_mm - right_mm
 * > 0 : Enemy closer to the left  → steer_output > 0 → Correct left
 * < 0 : Enemy closer to the right → steer_output < 0 → Correct right
 *
 * Note: The left and right ToF sensors are mounted symmetrically, so the
 * cosine projection factors cancel out, allowing direct subtraction.
 * ============================================================ */
void Sumo_ComputeTracking(const Sumo_InputData_t *inputs, Sumo_NavResult_t *nav)
{
    /* Verify if any targets are within the detection threshold */
    nav->enemy_left  = TOF_IsValid(inputs->left_status,  inputs->left_mm)
                       && (inputs->left_mm  < ENEMY_DETECT_THRESH_MM);
    nav->enemy_front = TOF_IsValid(inputs->front_status, inputs->front_mm)
                       && (inputs->front_mm < ENEMY_DETECT_THRESH_MM);
    nav->enemy_right = TOF_IsValid(inputs->right_status, inputs->right_mm)
                       && (inputs->right_mm < ENEMY_DETECT_THRESH_MM);
    nav->is_detected = nav->enemy_left || nav->enemy_front || nav->enemy_right;


    /* ---- Steering Error Calculation ---- */
    /*
     * Both sides valid: Direct differential error computation.
     * Only one side valid: Inject a full-scale error to force rapid turning.
     * Only center valid: Keep moving straight.
     */
    if (nav->enemy_left && nav->enemy_right) {
        /* Symmetrical target lock, standard P control */
        nav->tracking_error_mm = (float)inputs->left_mm - (float)inputs->right_mm;
    }
    else if (nav->enemy_left && nav->enemy_front) {
        nav->tracking_error_mm = (float)ENEMY_SIDE_FRONT_ERROR_MM;
    }
    else if (nav->enemy_right && nav->enemy_front) {
        nav->tracking_error_mm = -(float)ENEMY_SIDE_FRONT_ERROR_MM;
    }
    else if (nav->enemy_left && !nav->enemy_right) {
        /* Detected on left side only → Turn left (positive error) */
        nav->tracking_error_mm = (float)ENEMY_SIDE_ERROR_MM;
    }
    else if (!nav->enemy_left && nav->enemy_right) {
        /* Detected on right side only → Turn right (negative error) */
        nav->tracking_error_mm = -(float)ENEMY_SIDE_ERROR_MM;
    }
    else {
        /* Only front valid or blind; reset tracking error to drive straight */
        nav->tracking_error_mm = 0.0f;
    }

    /* ---- P-Control Steering Output and Clamping ---- */
    nav->steer_output = KP_TRACKING * nav->tracking_error_mm;
    nav->steer_output = CLAMP(nav->steer_output, -(float)MAX_STEER_PWM, (float)MAX_STEER_PWM);

    /* ---- Alignment Evaluation ---- */
    bool front_closer_than_left  = !nav->enemy_left  ||
                                   (inputs->front_mm + ALIGN_MARGIN_MM < inputs->left_mm);
    bool front_closer_than_right = !nav->enemy_right ||
                                   (inputs->front_mm + ALIGN_MARGIN_MM < inputs->right_mm);
    nav->is_aligned = nav->enemy_front && front_closer_than_left && front_closer_than_right;
}

/* ============================================================
 * Sumo_UpdateFSM
 *
 * State Machine Priority (Highest to Lowest):
 * 1. judge_start == false   → STATE_IDLE   (Emergency / Remote Stop)
 * 2. line_detected == true  → STATE_EVADE  (Border recovery routine)
 * 3. Target Detected (Any ToF)
 * 3a. is_aligned == true → STATE_ATTACK (Target locked, full-throttle charge)
 * 3b. is_aligned == false→ STATE_TRACK  (Target acquired, adjusting heading)
 * 4. Target Lost            → STATE_SEARCH (In-place spin sweep)
 * ============================================================ */
RobotState Sumo_UpdateFSM(RobotState current, const Sumo_InputData_t *inputs, const Sumo_NavResult_t *nav)
{
    (void)current; /* Unused in this memoryless FSM implementation; reserved for future expansions */

    /* Priority 1: Judge Stop Signal */
    if (!inputs->judge_start) {
        return STATE_IDLE;
    }

    /* Priority 2: Ring Border Encountered */
    if (inputs->line_detected) {
        return STATE_EVADE;
    }

    /* Priority 3: Target Tracking and Engagement */
    if (nav->is_detected) {
        return nav->is_aligned ? STATE_ATTACK : STATE_TRACK;
    }

    /* Priority 4: Default Search Sweeping */
    return STATE_SEARCH;
}

/* ============================================================
 * Sumo_GetMotorPWM
 *
 * Steering Differential Mixing Matrix:
 * left_pwm  = base_pwm + steer   (steer > 0 turns left; left wheel accelerates)
 * right_pwm = base_pwm - steer
 *
 * Steer Sign Convention:
 * steer > 0 → Target on left  → Turn left  → Left wheel accelerates, right wheel decelerates
 * steer < 0 → Target on right → Turn right → Right wheel accelerates, left wheel decelerates
 * ============================================================ */
void Sumo_GetMotorPWM(RobotState state,
                      const Sumo_InputData_t *inputs,
                      const Sumo_NavResult_t *nav,
                      int16_t base_pwm, int16_t max_pwm,
                      Sumo_MotorOutput_t *out)
{
    int16_t steer = (int16_t)nav->steer_output;

    switch (state) {

        case STATE_IDLE:
            out->left_pwm  = 0;
            out->right_pwm = 0;
            break;

        case STATE_EVADE:
            switch (inputs->evade_direction) {

                case EVADE_DIR_FRONT:
                    /* Line at front → Full speed reverse */
                    out->left_pwm  = -max_pwm;
                    out->right_pwm = -max_pwm;
                    break;

                case EVADE_DIR_REAR:
                    /* Line at rear → Full speed forward */
                    out->left_pwm  =  max_pwm;
                    out->right_pwm =  max_pwm;
                    break;

                case EVADE_DIR_LEFT:
                    /* Line on left → Pivot right (Left CW, Right CCW) */
                    out->left_pwm  =  SEARCH_SPIN_PWM;
                    out->right_pwm = -SEARCH_SPIN_PWM;
                    break;

                case EVADE_DIR_RIGHT:
                    /* Line on right → Pivot left (Left CCW, Right CW) */
                    out->left_pwm  = -SEARCH_SPIN_PWM;
                    out->right_pwm =  SEARCH_SPIN_PWM;
                    break;

                case EVADE_DIR_FRONT_LEFT:
                case EVADE_DIR_DIAG_FL_RR:
                    /* Front-Left edge → Back away curving right: Right wheel backs up faster */
                    out->left_pwm  = -(base_pwm);
                    out->right_pwm = -(max_pwm);
                    break;

                case EVADE_DIR_FRONT_RIGHT:
                case EVADE_DIR_DIAG_FR_RL:
                    /* Front-Right edge → Back away curving left: Left wheel backs up faster */
                    out->left_pwm  = -(max_pwm);
                    out->right_pwm = -(base_pwm);
                    break;

                case EVADE_DIR_REAR_LEFT:
                    /* Rear-Left edge → Advance curving right: Right wheel advances faster */
                    out->left_pwm  =  base_pwm;
                    out->right_pwm =  max_pwm;
                    break;

                case EVADE_DIR_REAR_RIGHT:
                    /* Rear-Right edge → Advance curving left: Left wheel advances faster */
                    out->left_pwm  =  max_pwm;
                    out->right_pwm =  base_pwm;
                    break;

                case EVADE_DIR_ALL:
                case EVADE_DIR_NONE:
                default:
                    /* Out of bounds or sensor error fallback → Hold position */
                    out->left_pwm  = 0;
                    out->right_pwm = 0;
                    break;
            }
            break;

        case STATE_SEARCH:
            /* In-place clockwise search sweep (Left forward, Right reverse) */
            out->left_pwm  =  SEARCH_SPIN_PWM;
            out->right_pwm = -SEARCH_SPIN_PWM;
            break;

        case STATE_TRACK:
            /* Cruise speed adjustment towards target to prevent overshoot */
            out->left_pwm  = base_pwm + steer;
            out->right_pwm = base_pwm - steer;
            break;

        case STATE_ATTACK:
            /* Maximum acceleration strike; maintain slight steering tweaks for alignment lock */
            out->left_pwm  = max_pwm;
            out->right_pwm = max_pwm;
            break;

        default:
            out->left_pwm  = 0;
            out->right_pwm = 0;
            break;
    }

    /* Hardware safety limit clamping to match driver parameters */
    out->left_pwm  = (int16_t)CLAMP(out->left_pwm,  -max_pwm, max_pwm);
    out->right_pwm = (int16_t)CLAMP(out->right_pwm, -max_pwm, max_pwm);
}
