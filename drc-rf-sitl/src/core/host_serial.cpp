#include "host_serial.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <bit>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <mutex>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

extern "C" void sitl_frsky_input(uint8_t*, int);

extern "C" bool sitl_frsky_receiver();

namespace {
bool com_name(const std::string& name) {
    return name.size() > 3 && name.starts_with("COM") &&
           name.find_first_not_of("0123456789", 3) == std::string::npos;
}

struct SerialDevice {
    std::array<uint8_t, 256> rx{};
#ifdef _WIN32
    HANDLE handle = INVALID_HANDLE_VALUE;
    OVERLAPPED read_io{}, write_io{};
    bool read_pending{}, write_pending{};
    std::array<uint8_t, 1024> write_buffer{};

    bool open(const std::string& port, unsigned baud) {
        if (!com_name(port)) return false;
        handle = CreateFileA(("\\\\.\\" + port).c_str(), GENERIC_READ | GENERIC_WRITE,
                             0, nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
        if (handle == INVALID_HANDLE_VALUE) return false;
        DCB config{};
        config.DCBlength = sizeof(config);
        if (!GetCommState(handle, &config)) return false;
        config.BaudRate = baud;
        config.ByteSize = 8;
        config.Parity = NOPARITY;
        config.StopBits = ONESTOPBIT;
        config.fBinary = true;
        config.fParity = config.fOutxCtsFlow = config.fOutxDsrFlow = false;
        config.fOutX = config.fInX = config.fDsrSensitivity = config.fAbortOnError = false;
        config.fDtrControl = DTR_CONTROL_ENABLE;
        config.fRtsControl = RTS_CONTROL_DISABLE;
        COMMTIMEOUTS timeout{};
        timeout.ReadIntervalTimeout = MAXDWORD; // Return only the bytes already buffered.
        read_io.hEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);
        write_io.hEvent = CreateEvent(nullptr, TRUE, FALSE, nullptr);
        return read_io.hEvent && write_io.hEvent && SetCommState(handle, &config) &&
               SetCommTimeouts(handle, &timeout) && PurgeComm(handle, PURGE_RXCLEAR | PURGE_TXCLEAR);
    }

    void close() {
        if (handle != INVALID_HANDLE_VALUE) {
            CancelIoEx(handle, nullptr);
            DWORD count;
            if (read_pending) GetOverlappedResult(handle, &read_io, &count, TRUE);
            if (write_pending) GetOverlappedResult(handle, &write_io, &count, TRUE);
            CloseHandle(handle);
        }
        if (read_io.hEvent) CloseHandle(read_io.hEvent);
        if (write_io.hEvent) CloseHandle(write_io.hEvent);
        handle = INVALID_HANDLE_VALUE;
        read_io = write_io = {};
        read_pending = write_pending = false;
    }

    int read() {
        DWORD count = 0;
        if (read_pending) {
            if (!GetOverlappedResult(handle, &read_io, &count, FALSE))
                return GetLastError() == ERROR_IO_INCOMPLETE ? 0 : -1;
            read_pending = false;
            return static_cast<int>(count);
        }
        DWORD errors;
        COMSTAT state{};
        if (!ClearCommError(handle, &errors, &state)) return -1;
        if (!state.cbInQue) return 0;
        if (ReadFile(handle, rx.data(), std::min<DWORD>(state.cbInQue, rx.size()), &count, &read_io))
            return static_cast<int>(count);
        read_pending = GetLastError() == ERROR_IO_PENDING;
        return read_pending ? 0 : -1;
    }

    int write(const uint8_t* bytes, size_t length) {
        DWORD count = 0;
        if (write_pending) {
            if (!GetOverlappedResult(handle, &write_io, &count, FALSE))
                return GetLastError() == ERROR_IO_INCOMPLETE ? 0 : -1;
            write_pending = false;
            return static_cast<int>(count);
        }
        length = std::min(length, write_buffer.size());
        if (length == 0) return 0;
        std::copy_n(bytes, length, write_buffer.begin());
        if (WriteFile(handle, write_buffer.data(), static_cast<DWORD>(length), &count, &write_io))
            return static_cast<int>(count);
        write_pending = GetLastError() == ERROR_IO_PENDING;
        return write_pending ? 0 : -1;
    }
#else
    int fd = -1;

    bool open(const std::string& port, unsigned baud) {
        speed_t speed;
        switch (baud) {
            case 57600: speed = B57600; break;
            case 115200: speed = B115200; break;
            case 230400: speed = B230400; break;
#ifdef B460800
            case 460800: speed = B460800; break;
#endif
            default: return false;
        }
        fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) return false;
        termios config{};
        if (tcgetattr(fd, &config) != 0) return false;
        cfmakeraw(&config);
        config.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
#ifdef CRTSCTS
        config.c_cflag &= ~CRTSCTS;
#endif
        config.c_cflag |= CS8 | CLOCAL | CREAD;
        return cfsetispeed(&config, speed) == 0 && cfsetospeed(&config, speed) == 0 &&
               tcsetattr(fd, TCSANOW, &config) == 0 && tcflush(fd, TCIOFLUSH) == 0;
    }

    void close() {
        if (fd >= 0) ::close(fd);
        fd = -1;
    }

    int read() {
        pollfd ready{fd, POLLIN, 0};
        if (poll(&ready, 1, 0) > 0 && (ready.revents & (POLLERR | POLLHUP | POLLNVAL))) return -1;
        const auto count = ::read(fd, rx.data(), rx.size());
        return count < 0 && (errno == EAGAIN || errno == EINTR) ? 0 : static_cast<int>(count);
    }

    int write(const uint8_t* bytes, size_t length) {
        if (length == 0) return 0;
        const auto count = ::write(fd, bytes, length);
        return count < 0 && (errno == EAGAIN || errno == EINTR) ? 0 : static_cast<int>(count);
    }
#endif
    ~SerialDevice() { close(); }
};

std::mutex device_mutex;
SerialDevice device;
std::atomic<bool> connected{};
std::string status = "Disconnected";
unsigned generation{}; // Protected by device_mutex.
// Reset worker-owned buffers together under device_mutex on the first RX
// of each generation. TX never publishes bytes from an older generation.
unsigned rx_generation{};
std::string port_name;
std::array<uint8_t, 4096> tx{};
size_t tx_size{};

using Frame = std::array<uint8_t, 8>;

int64_t now_us() {
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

uint8_t phys_byte(uint8_t id) {
    auto parity = [id](unsigned mask) { return std::popcount(id & mask) & 1; };
    return id | (parity(0x07) << 5) | (parity(0x1c) << 6) | (parity(0x15) << 7);
}

bool valid_checksum(const Frame& frame) {
    unsigned sum = 0;
    for (int i = 0; i < 7; ++i) {
        sum += frame[i];
        sum = (sum & 255) + (sum >> 8);
    }
    return frame[7] == 255 - sum;
}

struct Decoder {
    Frame frame{};
    unsigned used{};
    bool escaped{};

    bool push(uint8_t byte) {
        if (byte == 0x7d) {
            escaped = true;
            return false;
        }
        if (escaped) {
            byte ^= 0x20;
            escaped = false;
        }
        frame[used++] = byte;
        if (used < frame.size()) return false;
        used = 0;
        return true;
    }
};

size_t encode(uint8_t* dest, uint8_t address, const Frame& frame) {
    size_t n = 0;
    dest[n++] = 0x7e;
    dest[n++] = address;
    for (auto byte : frame) {
        if (byte == 0x7e || byte == 0x7d) {
            dest[n++] = 0x7d;
            byte ^= 0x20;
        }
        dest[n++] = byte;
    }
    return n;
}

struct XsrDongleBridge {
    bool xsr_mode{}, tx_allowed{}, timed_out{};
    int64_t last_status_us{}, next_poll_us{}, poll_interval_us{}, last_send_us{};
    enum class State { idle, address, payload } state{};
    uint8_t phys{};
    Decoder rx{}, rf_tx{};

    void update_status(int64_t now) {
        xsr_mode = true;
        timed_out = false;
        last_status_us = now;
        const auto flags = rx.frame[4];
        const auto link = flags & 15;
        const bool linked = link == 2 || link == 4;
        const bool access = (flags & 0x30) == 0;
        poll_interval_us = access ? 18500 : 27500;
        tx_allowed = linked && !(flags & 0xc0);
        status = port_name + " \u00b7 XSR-SIM " + (access ? "ACCESS" : "D16") + " \u00b7 ";
        if (flags & 0x80) status += "Telemetry OFF";
        else if (flags & 0x40) status += "Failsafe";
        else if (!linked) status += "Searching";
        else status += "Linked (" + std::to_string(static_cast<int8_t>(rx.frame[5])) + " dBm)";
    }

    bool receive(uint8_t byte, int64_t now) {
        if (byte == 0x7e) {
            state = State::address;
            rx = {};
        } else if (state == State::address) {
            phys = byte & 31;
            state = phys <= 27 && phys_byte(phys) == byte ? State::payload : State::idle;
        } else if (state == State::payload && rx.push(byte)) {
            state = State::idle;
            const auto& f = rx.frame;
            if (!valid_checksum(f)) return false;
            if (phys == 0x18 && f[0] == 0x10 && f[1] == 0xf0 && f[2] == 0x51) {
                update_status(now);
            } else if (xsr_mode && phys != 0x18 && phys != 0x1a && (f[0] == 0x30 || f[0] == 0x31)) {
                uint8_t request[18];
                const auto size = encode(request, 0x0d, f);
                sitl_frsky_input(request, static_cast<int>(size));
                return true;
            }
        }
        return false;
    }

    void pump(uint8_t* data, int count, int64_t now) {
        bool msp = false;
        for (int i = 0; i < count; ++i) {
            msp |= receive(data[i], now);
        }
        if (!xsr_mode) {
            if (count) sitl_frsky_input(data, count);
            return;
        }
        if (!timed_out && now - last_status_us > 500000) {
            timed_out = true;
            status = port_name + " \u00b7 XSR-SIM timeout";
            tx_allowed = false;
        }
        // 27.5 ms alone permits 37 D16 sends in one second. Enforce the
        // 36 Hz cap even when a worker tick lands exactly on the deadline.
        const bool budget = !last_send_us || now - last_send_us >=
            (poll_interval_us == 27500 ? 27778 : 18500);
        if (tx_allowed && !msp && budget && now >= next_poll_us) {
            uint8_t poll[] = {0x7e, 0x1b};
            sitl_frsky_input(poll, 2);
            next_poll_us = now + 2000;
        }
    }

    void output(uint8_t byte) {
        if (!rf_tx.push(byte)) return;
        const auto& f = rf_tx.frame;
        if (!tx_allowed || !valid_checksum(f) || (f[0] != 0x10 && f[0] != 0x32)) return;
        if ((f[0] == 0x10 && tx_size > 512) || tx.size() - tx_size < 18) return;
        tx_size += encode(tx.data() + tx_size, 0x1b, f);
        last_send_us = now_us();
        next_poll_us = last_send_us + poll_interval_us;
    }
};

XsrDongleBridge bridge;

void connection_lost() {
    connected.store(false, std::memory_order_release);
    status = "Serial connection lost";
    tx_size = 0;
}
}

std::vector<std::string> list_host_serial_ports() {
    std::vector<std::string> result;
#ifdef _WIN32
    std::vector<char> names(65536);
    if (QueryDosDeviceA(nullptr, names.data(), static_cast<DWORD>(names.size()))) {
        for (const char* name = names.data(); *name; name += std::strlen(name) + 1)
            if (com_name(name)) result.emplace_back(name);
    }
#else
    std::error_code error;
    for (std::filesystem::directory_iterator it("/dev", error), end; !error && it != end; it.increment(error)) {
        const auto name = it->path().filename().string();
        if (name.starts_with("ttyUSB") || name.starts_with("ttyACM") || name.starts_with("ttyS") ||
            name.starts_with("cu."))
            result.push_back(it->path().string());
    }
#endif
    std::sort(result.begin(), result.end());
    return result;
}

bool connect_host_serial(const std::string& port, unsigned baud) {
    const std::lock_guard lock(device_mutex);
    connected.store(false, std::memory_order_release);
    device.close();
    ++generation;
    if (baud == 0 || !device.open(port, baud)) {
        device.close();
        status = "Could not open " + port + " at " + std::to_string(baud) + " baud";
        return false;
    }
    port_name = port;
    status = port + " at " + std::to_string(baud) + " baud";
    connected.store(true, std::memory_order_release);
    return true;
}

void disconnect_host_serial() {
    const std::lock_guard lock(device_mutex);
    connected.store(false, std::memory_order_release);
    device.close();
    ++generation;
    status = "Disconnected";
}

std::string host_serial_status() {
    const std::lock_guard lock(device_mutex);
    return status;
}

extern "C" bool sitl_host_serial_active() {
    return connected.load(std::memory_order_acquire);
}

extern "C" void sitl_host_serial_output(uint8_t byte) {
    if (!sitl_host_serial_active()) return;
    if (bridge.xsr_mode && !sitl_frsky_receiver()) bridge.output(byte);
    else if (tx_size < tx.size()) tx[tx_size++] = byte;
}

void pump_host_serial_rx() {
    if (!sitl_host_serial_active()) return;
    const std::unique_lock lock(device_mutex, std::try_to_lock);
    if (!lock || !sitl_host_serial_active()) return;
    if (rx_generation != generation) {
        rx_generation = generation;
        bridge = {};
        tx_size = 0;
    }
    const int count = device.read();
    if (count < 0) connection_lost();
    else if (!sitl_frsky_receiver()) bridge.pump(device.rx.data(), count, now_us());
    else if (count > 0) sitl_frsky_input(device.rx.data(), count);
}

void pump_host_serial_tx() {
    if (!sitl_host_serial_active()) return;
    const std::unique_lock lock(device_mutex, std::try_to_lock);
    if (!lock || !sitl_host_serial_active() || rx_generation != generation) return;
    // Discard queued telemetry on mute. A pending overlapped write owns
    // its own copy, so reap it before releasing its prefix of the queue.
    const bool muted = bridge.xsr_mode && !bridge.tx_allowed && !sitl_frsky_receiver();
    const int count = device.write(tx.data(), muted ? 0 : tx_size);
    if (count < 0) connection_lost();
    if (muted) {
#ifdef _WIN32
        if (device.write_pending) return;
#endif
        tx_size = 0;
    } else if (count > 0) {
        tx_size -= count;
        std::memmove(tx.data(), tx.data() + count, tx_size);
    }
}
