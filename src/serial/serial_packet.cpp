#include "serial_packet.hpp"

#include <cstring>
#include <iterator>
#include <utility>

namespace serial {
namespace {

constexpr std::size_t kHeaderSize = 8; // magic + flags + devId + seq

// Valid payload length range (see receiver README "len" field).
constexpr std::size_t kMinPayload = 8;
constexpr std::size_t kMaxPayload = 76;

// Number of floats each flag contributes, listed in ascending bit order so the
// payload can be walked in field order.
struct FieldSpec {
    FieldFlag flag;
    int count;
};
constexpr FieldSpec kFieldSpecs[] = {
    {kFlagQuat, 4}, {kFlagRpy, 3}, {kFlagAccel, 3},
    {kFlagGyro, 3}, {kFlagTemp, 1}, {kFlagMag, 3},
};

uint16_t ReadU16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

uint32_t ReadU32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

float ReadF32(const uint8_t *p) {
    // The wire is little-endian IEEE-754; the host (x86/x64) is too, so a raw
    // copy is correct.
    float value = 0.0f;
    std::memcpy(&value, p, sizeof(value));
    return value;
}

} // namespace

uint8_t Crc8(const uint8_t *data, std::size_t length) {
    uint8_t crc = 0x00;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                               : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

std::optional<RadioPacket> ParsePayload(const uint8_t *payload, std::size_t length) {
    if (length < kHeaderSize || payload[0] != kPacketMagic) {
        return std::nullopt;
    }

    RadioPacket packet;
    packet.flags = payload[1];
    packet.devId = ReadU32(payload + 2);
    packet.seq = ReadU16(payload + 6);

    // Field destinations, matching kFieldSpecs order.
    float *const targets[] = {packet.quat, packet.rpy, packet.accel,
                              packet.gyro, &packet.temp, packet.mag};

    std::size_t offset = kHeaderSize;
    for (std::size_t i = 0; i < std::size(kFieldSpecs); ++i) {
        const FieldSpec &spec = kFieldSpecs[i];
        if ((packet.flags & spec.flag) == 0) {
            continue;
        }
        if (offset + spec.count * sizeof(float) > length) {
            return std::nullopt; // truncated field; flags disagree with length
        }
        for (int f = 0; f < spec.count; ++f) {
            targets[i][f] = ReadF32(payload + offset);
            offset += sizeof(float);
        }
    }

    return packet;
}

FrameDecoder::FrameDecoder(PacketHandler handler) : m_handler(std::move(handler)) {}

void FrameDecoder::Feed(const uint8_t *data, std::size_t length) {
    for (std::size_t i = 0; i < length; ++i) {
        FeedByte(data[i]);
    }
}

void FrameDecoder::FeedByte(uint8_t byte) {
    switch (m_state) {
    case State::Sync0:
        if (byte == 0xAA) {
            m_state = State::Sync1;
        }
        break;

    case State::Sync1:
        if (byte == 0x55) {
            m_state = State::Length;
        } else if (byte != 0xAA) {
            // Not a frame start; resync. A second 0xAA keeps us armed.
            m_state = State::Sync0;
        }
        break;

    case State::Length:
        if (byte < kMinPayload || byte > kMaxPayload) {
            // Bogus length; treat this byte as a possible new sync.
            m_state = (byte == 0xAA) ? State::Sync1 : State::Sync0;
            break;
        }
        m_expectedLength = byte;
        m_payload.clear();
        m_payload.reserve(m_expectedLength);
        m_state = State::Payload;
        break;

    case State::Payload:
        m_payload.push_back(byte);
        if (m_payload.size() >= m_expectedLength) {
            m_state = State::Crc;
        }
        break;

    case State::Crc:
        if (Crc8(m_payload.data(), m_payload.size()) == byte) {
            if (std::optional<RadioPacket> packet = ParsePayload(m_payload.data(), m_payload.size())) {
                m_handler(*packet);
            }
        }
        m_state = State::Sync0;
        break;
    }
}

} // namespace serial
