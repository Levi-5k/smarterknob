#pragma once

#include <PacketSerial.h>

#include "../proto_gen/smartknob.pb.h"

#include "interface_callbacks.h"
#include "motor_task.h"
#include "serial_protocol.h"
#include "uart_stream.h"

class SerialProtocolProtobuf : public SerialProtocol {
    public:
        SerialProtocolProtobuf(Stream& stream, ConfigCallback config_callback, HapticCallback haptic_callback, FollowCallback follow_callback, BenchCallback bench_callback, FirmwareStartCallback firmware_start_callback);
        ~SerialProtocolProtobuf(){};
        void log(const char* msg) override;
        void loop() override;
        void handleState(const PB_SmartKnobState& state) override;
    
    private:
        Stream& stream_;
        ConfigCallback config_callback_;
        HapticCallback haptic_callback_;
        FollowCallback follow_callback_;
        BenchCallback bench_callback_;
        FirmwareStartCallback firmware_start_callback_;
        
        PB_FromSmartKnob pb_tx_buffer_;
        PB_ToSmartknob pb_rx_buffer_;

        uint8_t tx_buffer_[PB_FromSmartKnob_size + 4]; // Max message size + CRC32

        PacketSerial_<COBS, 0, (PB_ToSmartknob_size + 4) * 2 + 10> packet_serial_;

        uint32_t last_nonce_;

        PB_SmartKnobState latest_state_ = {};
        PB_SmartKnobState last_sent_state_ = {};
        uint32_t last_sent_state_millis_ = 0;

        bool state_requested_;

        bool firmware_active_ = false;
        bool firmware_finished_ = false;
        bool firmware_ok_ = false;
        uint32_t firmware_size_ = 0;
        uint32_t firmware_received_ = 0;
        uint32_t firmware_last_millis_ = 0;
        uint32_t firmware_status_millis_ = 0;

        void sendPbTxBuffer();
        void handlePacket(const uint8_t* buffer, size_t size);
        void ack(uint32_t nonce);
        void sendFirmwareStatus();
        void finishFirmware(bool ok);
};
