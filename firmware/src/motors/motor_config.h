#pragma once

#if MOTOR_WANZHIDA_ONCE_TOP
#include "motors/wanzhida_once_top.h"
#elif MOTOR_MAD2804
#include "motors/mad2804.h"
#elif MOTOR_GENERIC_16MM
#include "motors/generic_16mm.h"
#else
#error "No motor configuration specified!"
#endif

#ifndef SK_MOTOR_SUPPLY_VOLTS
#define SK_MOTOR_SUPPLY_VOLTS 5
#endif
