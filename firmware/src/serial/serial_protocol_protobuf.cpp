#include <PacketSerial.h>
#include <Update.h>

#include "../proto_gen/smartknob.pb.h"

#include "proto_helpers.h"

#include "crc32.h"
#include "pb_encode.h"
#include "pb_decode.h"
#include "serial_protocol_protobuf.h"

static SerialProtocolProtobuf* singleton_for_packet_serial = 0;

static const uint16_t MIN_STATE_INTERVAL_MILLIS = 5;
static const uint16_t PERIODIC_STATE_INTERVAL_MILLIS = 5000;
static const uint32_t FIRMWARE_TIMEOUT_MILLIS = 15000;
// The result is repeated for this long before restarting, so the host cannot miss it
static const uint32_t FIRMWARE_RESTART_DELAY_MILLIS = 2000;
static const uint32_t FIRMWARE_RESULT_INTERVAL_MILLIS = 200;

SerialProtocolProtobuf::SerialProtocolProtobuf(Stream& stream, ConfigCallback config_callback, HapticCallback haptic_callback, FollowCallback follow_callback, BenchCallback bench_callback, FirmwareStartCallback firmware_start_callback) :
        SerialProtocol(),
        stream_(stream),
        config_callback_(config_callback),
        haptic_callback_(haptic_callback),
        follow_callback_(follow_callback),
        bench_callback_(bench_callback),
        firmware_start_callback_(firmware_start_callback),
        packet_serial_() {
    packet_serial_.setStream(&stream);

    // Note: not threadsafe or instance safe!! but PacketSerial requires a legacy function pointer, so we can't
    // use a member, std::function, or lambda with captures
    assert(singleton_for_packet_serial == 0);
    singleton_for_packet_serial = this;

    packet_serial_.setPacketHandler([](const uint8_t* buffer, size_t size) {
        singleton_for_packet_serial->handlePacket(buffer, size);
    });
}

void SerialProtocolProtobuf::handleState(const PB_SmartKnobState& state) {
    latest_state_ = state;
}

void SerialProtocolProtobuf::ack(uint32_t nonce) {
    pb_tx_buffer_ = {};
    pb_tx_buffer_.which_payload = PB_FromSmartKnob_ack_tag;
    pb_tx_buffer_.payload.ack.nonce = nonce;
    sendPbTxBuffer();
}

void SerialProtocolProtobuf::log(const char* msg) {
    pb_tx_buffer_ = {};
    pb_tx_buffer_.which_payload = PB_FromSmartKnob_log_tag;

    strlcpy(pb_tx_buffer_.payload.log.msg, msg, sizeof(pb_tx_buffer_.payload.log.msg));

    sendPbTxBuffer();
}

void SerialProtocolProtobuf::sendFirmwareStatus() {
    pb_tx_buffer_ = {};
    pb_tx_buffer_.which_payload = PB_FromSmartKnob_firmware_status_tag;
    pb_tx_buffer_.payload.firmware_status.offset = firmware_received_;
    pb_tx_buffer_.payload.firmware_status.failed = firmware_finished_ ? !firmware_ok_ : !firmware_active_;
    pb_tx_buffer_.payload.firmware_status.done = firmware_finished_ && firmware_ok_;
    sendPbTxBuffer();
    firmware_status_millis_ = millis();
}

// The motor stays off once an update has started, so every outcome ends in a restart
void SerialProtocolProtobuf::finishFirmware(bool ok) {
    firmware_finished_ = true;
    firmware_ok_ = ok;
    firmware_last_millis_ = millis();
    sendFirmwareStatus();
}

void SerialProtocolProtobuf::loop() {
    do {
        packet_serial_.update();
    } while (stream_.available());

    if (firmware_finished_) {
        if (millis() - firmware_last_millis_ > FIRMWARE_RESTART_DELAY_MILLIS) {
            ESP.restart();
        }
        if (millis() - firmware_status_millis_ > FIRMWARE_RESULT_INTERVAL_MILLIS) {
            sendFirmwareStatus();
        }
    } else if (firmware_active_ && millis() - firmware_last_millis_ > FIRMWARE_TIMEOUT_MILLIS) {
        finishFirmware(false);
    }

    // Rate limit state change transmissions
    bool state_changed = !state_eq(latest_state_, last_sent_state_) && millis() - last_sent_state_millis_ >= MIN_STATE_INTERVAL_MILLIS;

    // Send state periodically or when forced, regardless of rate limit for state changes
    bool force_send_state = state_requested_ || millis() - last_sent_state_millis_ > PERIODIC_STATE_INTERVAL_MILLIS;
    if (state_changed || force_send_state) {
        state_requested_ = false;
        pb_tx_buffer_ = {};
        pb_tx_buffer_.which_payload = PB_FromSmartKnob_smartknob_state_tag;
        pb_tx_buffer_.payload.smartknob_state = latest_state_;

        sendPbTxBuffer();

        last_sent_state_ = latest_state_;
        last_sent_state_millis_ = millis();
    }
}

void SerialProtocolProtobuf::handlePacket(const uint8_t* buffer, size_t size) {
    if (size == 0) {
        // A bare delimiter is how a host leaves plaintext mode; it may be repeated before any packet
        return;
    }
    if (size <= 4) {
        // Too small, ignore bad packet
        log("Small packet");
        return;
    }

    // Compute and append little-endian CRC32
    uint32_t expected_crc = 0;
    crc32(buffer, size - 4, &expected_crc);

    uint32_t provided_crc = buffer[size - 4]
                         | (buffer[size - 3] << 8)
                         | (buffer[size - 2] << 16)
                         | (buffer[size - 1] << 24);

    if (expected_crc != provided_crc) {
        char buf[200];
        snprintf(buf, sizeof(buf), "Bad CRC (%u byte packet). Expected %08x but got %08x.", size - 4, expected_crc, provided_crc);
        log(buf);
        return;
    }

    pb_istream_t stream = pb_istream_from_buffer(buffer, size - 4);
    if (!pb_decode(&stream, PB_ToSmartknob_fields, &pb_rx_buffer_)) {
        char buf[200];
        snprintf(buf, sizeof(buf), "Decoding failed: %s", PB_GET_ERROR(&stream));
        log(buf);
        return;
    }

    if (pb_rx_buffer_.protocol_version != PROTOBUF_PROTOCOL_VERSION) {
        char buf[200];
        snprintf(buf, sizeof(buf), "Invalid protocol version. Expected %u, received %u", PROTOBUF_PROTOCOL_VERSION, pb_rx_buffer_.protocol_version);
        log(buf);
        return;
    }

    // Always ACK immediately
    ack(pb_rx_buffer_.nonce);
    if (pb_rx_buffer_.nonce == last_nonce_) {
        // Ignore any extraneous retries
        char buf[200];
        snprintf(buf, sizeof(buf), "Already handled nonce %u", pb_rx_buffer_.nonce);
        log(buf);
        return;
    }
    last_nonce_ = pb_rx_buffer_.nonce;
    
    switch (pb_rx_buffer_.which_payload) {
        case PB_ToSmartknob_smartknob_config_tag: {
            config_callback_(pb_rx_buffer_.payload.smartknob_config);
            break;
        }
        case PB_ToSmartknob_request_state_tag:
            state_requested_ = true;
            break;
        case PB_ToSmartknob_play_haptic_tag:
            haptic_callback_(pb_rx_buffer_.payload.play_haptic.press);
            break;
        case PB_ToSmartknob_follow_tag:
            follow_callback_(pb_rx_buffer_.payload.follow);
            break;
        case PB_ToSmartknob_bench_tag:
            bench_callback_(pb_rx_buffer_.payload.bench);
            break;
        case PB_ToSmartknob_firmware_begin_tag: {
            if (firmware_finished_) {
                sendFirmwareStatus();
                break;
            }
            if (firmware_active_) {
                Update.abort();
            } else {
                firmware_start_callback_();
            }
            firmware_active_ = true;
            firmware_size_ = pb_rx_buffer_.payload.firmware_begin.size;
            firmware_received_ = 0;
            firmware_last_millis_ = millis();
            if (!Update.begin(firmware_size_)) {
                finishFirmware(false);
                break;
            }
            sendFirmwareStatus();
            break;
        }
        case PB_ToSmartknob_firmware_chunk_tag: {
            // Without an update in progress, or after one has ended, this reports that state
            if (!firmware_active_ || firmware_finished_) {
                sendFirmwareStatus();
                break;
            }
            PB_FirmwareChunk& chunk = pb_rx_buffer_.payload.firmware_chunk;
            firmware_last_millis_ = millis();
            // A repeat of a piece already written is only answered, so the host can resynchronise
            if (chunk.offset == firmware_received_) {
                if (chunk.data.size > firmware_size_ - firmware_received_
                        || Update.write(chunk.data.bytes, chunk.data.size) != chunk.data.size) {
                    finishFirmware(false);
                    break;
                }
                firmware_received_ += chunk.data.size;
            }
            sendFirmwareStatus();
            break;
        }
        case PB_ToSmartknob_firmware_end_tag:
            if (!firmware_active_ || firmware_finished_) {
                sendFirmwareStatus();
                break;
            }
            // Update.end() checks the image before making it the boot image
            finishFirmware(firmware_received_ == firmware_size_ && Update.end());
            break;
        default: {
            char buf[200];
            snprintf(buf, sizeof(buf), "Unknown payload type: %d", pb_rx_buffer_.which_payload);
            log(buf);
            return;
        }
    }
}

void SerialProtocolProtobuf::sendPbTxBuffer() {
    // Encode protobuf message to byte buffer
    pb_ostream_t stream = pb_ostream_from_buffer(tx_buffer_, sizeof(tx_buffer_));
    pb_tx_buffer_.protocol_version = PROTOBUF_PROTOCOL_VERSION;
    if (!pb_encode(&stream, PB_FromSmartKnob_fields, &pb_tx_buffer_)) {
        stream_.println(stream.errmsg);
        stream_.flush();
        assert(false);
    }

    // Compute and append little-endian CRC32
    uint32_t crc = 0;
    crc32(tx_buffer_, stream.bytes_written, &crc);
    tx_buffer_[stream.bytes_written + 0] = (crc >> 0)  & 0xFF;
    tx_buffer_[stream.bytes_written + 1] = (crc >> 8)  & 0xFF;
    tx_buffer_[stream.bytes_written + 2] = (crc >> 16) & 0xFF;
    tx_buffer_[stream.bytes_written + 3] = (crc >> 24) & 0xFF;

    // Encode and send proto+CRC as a COBS packet
    packet_serial_.send(tx_buffer_, stream.bytes_written + 4);
}
