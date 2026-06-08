#include "serial_reader.hpp"

#include <utility>

#include <windows.h>

namespace serial {
namespace {

constexpr DWORD kReadBufferSize = 4096;

// COM10 and above require the \\.\ prefix; it also works for COM1..COM9, so
// apply it unconditionally.
std::string MakeDevicePath(const std::string &portName) {
    return "\\\\.\\" + portName;
}

} // namespace

SerialReader::SerialReader(std::string portName, unsigned int baudRate, FrameDecoder::PacketHandler handler)
    : m_portName(std::move(portName)),
      m_baudRate(baudRate),
      m_decoder(std::move(handler)) {}

SerialReader::~SerialReader() {
    Stop();
}

bool SerialReader::Start() {
    if (m_running.load()) {
        return true;
    }

    const std::string devicePath = MakeDevicePath(m_portName);
    HANDLE handle = CreateFileA(devicePath.c_str(), GENERIC_READ, 0, nullptr,
                                OPEN_EXISTING, 0, nullptr);
    if (handle == INVALID_HANDLE_VALUE) {
        return false;
    }

    DCB dcb = {};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(handle, &dcb)) {
        CloseHandle(handle);
        return false;
    }
    dcb.BaudRate = m_baudRate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    if (!SetCommState(handle, &dcb)) {
        CloseHandle(handle);
        return false;
    }

    // Return from ReadFile promptly so the loop can observe a stop request even
    // when no bytes are arriving.
    COMMTIMEOUTS timeouts = {};
    timeouts.ReadIntervalTimeout = 1;
    timeouts.ReadTotalTimeoutConstant = 10;
    timeouts.ReadTotalTimeoutMultiplier = 0;
    SetCommTimeouts(handle, &timeouts);

    m_handle = handle;
    m_running.store(true);
    m_thread = std::thread(&SerialReader::ReadLoop, this);
    return true;
}

void SerialReader::Stop() {
    const bool wasRunning = m_running.exchange(false);

    if (wasRunning && m_thread.joinable()) {
        m_thread.join();
    }

    if (m_handle != nullptr) {
        CloseHandle(static_cast<HANDLE>(m_handle));
        m_handle = nullptr;
    }
}

bool SerialReader::IsRunning() const {
    return m_running.load();
}

void SerialReader::ReadLoop() {
    uint8_t buffer[kReadBufferSize];
    HANDLE handle = static_cast<HANDLE>(m_handle);

    while (m_running.load()) {
        DWORD bytesRead = 0;
        if (!ReadFile(handle, buffer, sizeof(buffer), &bytesRead, nullptr)) {
            // Read error (e.g. the dongle was unplugged); back off briefly to
            // avoid a hot spin on a dead handle.
            Sleep(10);
            continue;
        }
        if (bytesRead > 0) {
            m_decoder.Feed(buffer, bytesRead);
        }
    }
}

} // namespace serial
