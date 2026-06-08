#pragma once

#include <atomic>
#include <string>
#include <thread>

#include "serial_packet.hpp"

namespace serial {

// Opens a Windows COM port and runs a background thread that reads the byte
// stream, decodes framed radio packets, and forwards them to a handler.
//
// The handler runs on the reader's own thread, so it must be thread-safe with
// respect to whatever it touches.
class SerialReader {
  public:
    SerialReader(std::string portName, unsigned int baudRate, FrameDecoder::PacketHandler handler);
    ~SerialReader();

    SerialReader(const SerialReader &) = delete;
    SerialReader &operator=(const SerialReader &) = delete;

    // Opens the port (921600 8-N-1 by configured baud) and starts the read
    // thread. Returns false if the port could not be opened or configured.
    bool Start();

    // Stops the read thread and closes the port. Safe to call repeatedly.
    void Stop();

    bool IsRunning() const;

  private:
    void ReadLoop();

    std::string m_portName;
    unsigned int m_baudRate;
    FrameDecoder m_decoder;

    void *m_handle = nullptr; // Win32 HANDLE; void* keeps windows.h out of the header
    std::thread m_thread;
    std::atomic<bool> m_running{false};
};

} // namespace serial
