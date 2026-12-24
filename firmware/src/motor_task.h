#pragma once

#include <Arduino.h>
#include <SimpleFOC.h>
#include <vector>

#include "configuration.h"
#include "logger.h"
#include "proto_gen/smartknob.pb.h"
#include "task.h"


enum class CommandType {
    CALIBRATE,
    CONFIG,
    HAPTIC,
    FOLLOW,
    BENCH,
    TOGGLE_INVERT,
    TOGGLE_TELEMETRY,
    SUSPEND,
};

struct HapticData {
    bool press;
};

struct Command {
    CommandType command_type;
    union CommandData {
        uint8_t unused;
        PB_SmartKnobConfig config;
        HapticData haptic;
        PB_Follow follow;
        PB_Bench bench;
    };
    CommandData data;
};

class MotorTask : public Task<MotorTask> {
    friend class Task<MotorTask>; // Allow base Task to invoke protected run()

    public:
        MotorTask(const uint8_t task_core, Configuration& configuration);
        ~MotorTask();

        void setConfig(const PB_SmartKnobConfig& config);
        void playHaptic(bool press);
        // Carries the knob along a moving position of the current config until that changes
        void follow(const PB_Follow& follow);
        // Measures or tunes the motor with nobody at the knob; results arrive as log lines
        void bench(const PB_Bench& bench);
        void runCalibration();
        void toggleTelemetry();
        void toggleInvertRotation();
        // Turns the driver off and stops the control loop until the next restart
        void suspend();

        void addListener(QueueHandle_t queue);
        void setLogger(Logger* logger);

    protected:
        void run();

    private:
        Configuration& configuration_;
        QueueHandle_t queue_;
        Logger* logger_;
        std::vector<QueueHandle_t> listeners_;
        char buf_[72];

        // BLDC motor & driver instance
        BLDCMotor motor = BLDCMotor(1);
        char telemetry_buf_[160];
        char report_buf_[256];
    #if SK_DRIVER_3PWM
        #if defined(PIN_DRIVER_EN) && PIN_DRIVER_EN >= 0
        BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_UH, PIN_VH, PIN_WH, PIN_DRIVER_EN);
        #else
        BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_UH, PIN_VH, PIN_WH);
        #endif
    #else
        BLDCDriver6PWM driver = BLDCDriver6PWM(PIN_UH, PIN_UL, PIN_VH, PIN_VL, PIN_WH, PIN_WL);
    #endif

        void publish(const PB_SmartKnobState& state);
        void calibrate();
        void benchFriction(float max_volts);
        void checkSensorError();
        void log(const char* msg);
};
