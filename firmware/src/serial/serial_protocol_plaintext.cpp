#include "../proto_gen/smartknob.pb.h"

#include "serial_protocol_plaintext.h"

void SerialProtocolPlaintext::handleState(const PB_SmartKnobState& state) {
    bool substantial_change = (latest_state_.current_position != state.current_position)
        || (latest_state_.config.detent_strength_unit != state.config.detent_strength_unit)
        || (latest_state_.config.endstop_strength_unit != state.config.endstop_strength_unit)
        || (latest_state_.config.inertia_unit != state.config.inertia_unit)
        || (latest_state_.config.detent_fade_speed_rad_per_sec != state.config.detent_fade_speed_rad_per_sec)
        || (latest_state_.config.detent_speed_curve != state.config.detent_speed_curve)
        || (latest_state_.config.min_position != state.config.min_position)
        || (latest_state_.config.max_position != state.config.max_position);
    latest_state_ = state;

    if (substantial_change) {
        stream_.printf("STATE: %d [%d, %d]  (detent: %0.2f, width: %0.0f deg, endstop: %0.2f, inertia: %0.2f, fade_v: %0.1f, curve: %0.2f)\n", 
            state.current_position,
            state.config.min_position,
            state.config.max_position,
            state.config.detent_strength_unit,
            degrees(state.config.position_width_radians),
            state.config.endstop_strength_unit,
            state.config.inertia_unit,
            state.config.detent_fade_speed_rad_per_sec,
            state.config.detent_speed_curve);
    }
}

void SerialProtocolPlaintext::log(const char* msg) {
    stream_.print("LOG: ");
    stream_.println(msg);
}

void SerialProtocolPlaintext::loop() {
    while (stream_.available() > 0) {
        int b = stream_.read();
        if (b == 0) {
            if (protocol_change_callback_) {
                protocol_change_callback_(SERIAL_PROTOCOL_PROTO);
            }
            break;
        }
        if (b == ' ') {
            if (demo_config_change_callback_) {
                demo_config_change_callback_();
            }
        } else if (b == 'C') {
            motor_calibration_callback_();
        } else if (b == 'S') {
            if (strain_calibration_callback_) {
                strain_calibration_callback_();
            }
        } else if (b == 'I' || b == 'i') {
            if (invert_rotation_callback_) {
                invert_rotation_callback_();
            }
        } else if (b == 'T' || b == 't') {
            if (telemetry_toggle_callback_) {
                telemetry_toggle_callback_();
            }
        } else if (b == '[') {
            if (detent_curve_adjust_callback_) {
                detent_curve_adjust_callback_(-0.25f, 0.0f);
            }
        } else if (b == ']') {
            if (detent_curve_adjust_callback_) {
                detent_curve_adjust_callback_(0.25f, 0.0f);
            }
        } else if (b == '-') {
            if (detent_curve_adjust_callback_) {
                detent_curve_adjust_callback_(0.0f, -0.5f);
            }
        } else if (b == '=' || b == '+') {
            if (detent_curve_adjust_callback_) {
                detent_curve_adjust_callback_(0.0f, 0.5f);
            }
        }
    }
}

void SerialProtocolPlaintext::init(
        DemoConfigChangeCallback demo_config_change_callback,
        StrainCalibrationCallback strain_calibration_callback,
        InvertRotationCallback invert_rotation_callback,
        TelemetryToggleCallback telemetry_toggle_callback,
        DetentCurveAdjustCallback detent_curve_adjust_callback) {
    demo_config_change_callback_ = demo_config_change_callback;
    strain_calibration_callback_ = strain_calibration_callback;
    invert_rotation_callback_ = invert_rotation_callback;
    telemetry_toggle_callback_ = telemetry_toggle_callback;
    detent_curve_adjust_callback_ = detent_curve_adjust_callback;
    stream_.println("SmartKnob starting!\n\nSerial mode: plaintext\nPress 'C' to calibrate motor/sensor.\nPress 'S' to calibrate strain sensors.\nPress 'I' to invert rotation direction.\nPress 'T' to toggle live motor telemetry.\nPress '[' / ']' to adjust detent_speed_curve, '-' / '=' to adjust detent_fade_speed.\nPress <Space> to change haptic modes.");
}
