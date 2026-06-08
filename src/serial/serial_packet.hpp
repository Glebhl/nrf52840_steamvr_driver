#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

// Parsing for the receiver's binary serial protocol (RX -> host).
//
// The wire format is documented in the receiver repo's README. Each radio
// packet is wrapped in a sync-framed envelope:
//
//   +------+------+-----+-------------------+------+
//   | 0xAA | 0x55 | len |   payload[len]    | crc8 |
//   +------+------+-----+-------------------+------+
//
// and the payload itself is a fixed 8-byte header followed by the enabled
// float fields, in flag-bit order.
namespace serial {

// Field flag bits. Each set bit appends its floats to the payload, in
// ascending bit order.
enum FieldFlag : uint8_t {
    kFlagQuat = 0x01,  // quaternion w, x, y, z
    kFlagRpy = 0x02,   // roll, pitch, yaw [deg]
    kFlagAccel = 0x04, // accel x, y, z [g]
    kFlagGyro = 0x08,  // gyro x, y, z [deg/s]
    kFlagTemp = 0x10,  // temperature [C]
    kFlagMag = 0x20,   // mag x, y, z [Gauss]
};

// Magic byte that begins every radio payload.
inline constexpr uint8_t kPacketMagic = 0xA7;

// A decoded radio packet. Only the fields whose flag bit is set in `flags` are
// populated; the rest are left zeroed.
struct RadioPacket {
    uint32_t devId = 0; // per-board hardware id (the "MAC")
    uint16_t seq = 0;   // per-transmitter counter, wraps at 65535
    uint8_t flags = 0;  // raw field bitmask

    float quat[4] = {};  // w, x, y, z   (kFlagQuat)
    float rpy[3] = {};   // roll, pitch, yaw   (kFlagRpy)
    float accel[3] = {}; // x, y, z   (kFlagAccel)
    float gyro[3] = {};  // x, y, z   (kFlagGyro)
    float temp = 0.0f;   // temperature   (kFlagTemp)
    float mag[3] = {};   // x, y, z   (kFlagMag)

    bool Has(FieldFlag flag) const { return (flags & flag) != 0; }
};

// CRC-8/SMBUS: poly 0x07, init 0x00, no reflection, no final XOR.
uint8_t Crc8(const uint8_t *data, std::size_t length);

// Decodes a raw radio payload (the bytes between `len` and `crc8`) into a
// packet. Returns nullopt if the payload is too short, has a bad magic byte,
// or its length does not match the field flags.
std::optional<RadioPacket> ParsePayload(const uint8_t *payload, std::size_t length);

// Streaming sync-frame decoder. Feed it raw serial bytes; it emits one decoded
// RadioPacket per valid frame via the handler. Bytes that do not form a valid
// frame (bad sync, bad length, bad CRC) are silently resynced past.
class FrameDecoder {
  public:
    using PacketHandler = std::function<void(const RadioPacket &)>;

    explicit FrameDecoder(PacketHandler handler);

    // Pushes received bytes; invokes the handler for every complete, valid
    // frame found in the stream.
    void Feed(const uint8_t *data, std::size_t length);

  private:
    void FeedByte(uint8_t byte);

    enum class State {
        Sync0,   // waiting for 0xAA
        Sync1,   // waiting for 0x55
        Length,  // reading the length byte
        Payload, // accumulating payload bytes
        Crc,     // reading and checking the crc8 byte
    };

    PacketHandler m_handler;
    State m_state = State::Sync0;
    std::vector<uint8_t> m_payload;
    std::size_t m_expectedLength = 0;
};

} // namespace serial
