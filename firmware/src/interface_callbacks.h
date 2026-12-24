#pragma once

#include <functional>

#include "proto_gen/smartknob.pb.h"

typedef std::function<void(PB_SmartKnobConfig&)> ConfigCallback;
typedef std::function<void(bool)> HapticCallback;
typedef std::function<void(const PB_Follow&)> FollowCallback;
typedef std::function<void(const PB_Bench&)> BenchCallback;
typedef std::function<void(void)> FirmwareStartCallback;
typedef std::function<void(void)> MotorCalibrationCallback;
