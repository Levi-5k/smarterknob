#pragma once

// Untuned starting point for a small 16mm gimbal motor whose winding resistance is unknown.
// Raise FOC_VOLTAGE_LIMIT only after checking the motor and driver stay cool at this level.

#define FOC_PID_P 7
#define FOC_PID_I 0
#define FOC_PID_D 0.04
#define FOC_PID_OUTPUT_RAMP 15000
#define FOC_PID_LIMIT 10

#define FOC_VOLTAGE_LIMIT 3
