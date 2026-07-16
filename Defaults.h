
#ifndef DEFAULTS_H
#define DEFAULTS_H

// ─── Out-of-line recovery ──────────────────────────────────────────────────
// Must be outside the normal error range (±11 for 12 sensors).
#define OUT_OF_LINE_ERROR_VALUE     25
#define LOOP_ESCAPE_ERROR_VALUE      5

// ─── Braking ──────────────────────────────────────────────────────────────
#define BRAKE_DURATION_MILLIS       80   // ms of short-brake before spin recovery

// ─── PID defaults ─────────────────────────────────────────────────────────
// Tuned for the Techtrix track (spirals, zigzags, hex corners, S-curves).
//   Kp  – moderate; controls how aggressively the robot steers toward the line.
//   Ki  – kept 0 to prevent integral windup on the complex, asymmetric layout.
//   Kd  – high; damps oscillation on tight zigzags and corners.
//   ms  – base PWM speed. Lower than the hardware maximum so the inner wheel
//          has room to slow right down on spirals and sharp 90° bends.
#define DEFAULT_LOOP_DELAY           0
#define DEFAULT_KP                  55
#define DEFAULT_KI                   0
#define DEFAULT_KD                 150
#define DEFAULT_MOTOR_SPEED        200   // was 250 – leaves 55 units of headroom

// ─── Track types ──────────────────────────────────────────────────────────
#define WHITE_LINE_BLACK_TRACK       0
#define BLACK_LINE_WHITE_TRACK       1

// ─── Turning ──────────────────────────────────────────────────────────────
// Speed reduction (%) during CW/CCW spin-recovery.
// Slightly higher reduction than before because we are already running at
// a lower base speed and need more decisive turning on the Techtrix curves.
#define TURN_SPEED_REDUCTION_PERCENT 15  // was 10

// ─── Stop-patch confirmation ───────────────────────────────────────────────
// BUG FIX: was 1 ms – far too short.  At 200 PWM the robot barely flinches
// in 1 ms.  60 ms gives enough travel to confirm the patch is a real stop
// and not a temporary full-sensor reading at a wide curve.
#define STOP_CHECK_DELAY            60   // ms

#endif
