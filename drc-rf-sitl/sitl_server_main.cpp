#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
using Channel = HANDLE;
#else
#include <cerrno>
#include <csignal>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
using Channel = int;
#endif
#include <cstdint>
#include "drc_sitl_protocol.h"
#include "rf_bridge.hpp"
#include "host_serial.hpp"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {
bool read_all(Channel pipe, void *data, uint32_t size) {
    auto p = static_cast<char *>(data);
    while (size) {
#ifdef _WIN32
        DWORD n;
        if (!ReadFile(pipe, p, size, &n, nullptr) || !n) return false;
#else
        const auto n = ::read(pipe, p, size);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
#endif
        p += n;
        size -= n;
    }
    return true;
}

bool write_all(Channel pipe, const void *data, uint32_t size) {
    auto p = static_cast<const char *>(data);
    while (size) {
#ifdef _WIN32
        DWORD n;
        if (!WriteFile(pipe, p, size, &n, nullptr) || !n) return false;
#else
        const auto n = ::write(pipe, p, size);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
#endif
        p += n;
        size -= n;
    }
    return true;
}

struct Request {
    Channel pipe;
    DrcSitlHeader h;

    template<class T> bool receive(T &body) const {
        return h.payload_bytes == sizeof(T) && read_all(pipe, &body, sizeof(T));
    }
    bool reply(const void *data = nullptr, uint32_t size = 0) const {
        auto header = h;
        header.payload_bytes = size;
        return write_all(pipe, &header, sizeof(header)) && write_all(pipe, data, size);
    }
    bool ok(bool value) const {
        DrcOk result{value};
        return reply(&result, sizeof(result));
    }
    bool tick() const {
        DrcTick in;
        if (!receive(in)) return false;
        // One contiguous response, no allocations or additional IPC on the tick path.
        struct { DrcSitlHeader header; DrcTickReply body; } packet{h, {}};
        packet.header.payload_bytes = sizeof(packet.body);
        auto &out = packet.body;
        rf_bridge_set_rc(&in.rc);
        rf_bridge_set_rc_valid(in.rc_valid);
        rf_bridge_single_switch(in.single_switch);
        rf_bridge_set_arming_inhibited(in.arming_inhibited);
        const SimImuState imu = in.imu;
        rf_bridge_step(in.dt_us, &imu, &out.out);
        rf_bridge_rates(out.rates);
        SimTelemetrySnapshot rx{};
        rf_bridge_read_receiver(rx);
        std::memcpy(out.receiver_us, rx.receiver_us, sizeof(rx.receiver_us));
        std::memcpy(out.arm_block, rx.arm_block, sizeof(rx.arm_block));
        out.receiver_valid = rx.receiver_valid;
        out.armed = rx.armed;
        out.waiting_for_msp = rx.waiting_for_msp;
        out.arm_switch_active = rf_bridge_arm_switch_active();
        out.stop_reason = rf_bridge_stop_reason();
        return write_all(pipe, &packet, sizeof(packet));
    }

    bool dispatch() const {
        switch (h.opcode) {
        case OP_TICK: return tick();
        case OP_EXEC_CLI: {
            if (h.payload_bytes > DRC_SITL_MAX_TEXT) return false;
            std::string command(h.payload_bytes, '\0');
            if (!read_all(pipe, command.data(), h.payload_bytes)) return false;
            std::vector<char> output(sizeof(DrcStatus) + DRC_SITL_MAX_TEXT);
            char *text = output.data() + sizeof(DrcStatus);
            DrcStatus status{rf_bridge_exec_cli(command.c_str(), text, DRC_SITL_MAX_TEXT)};
            std::memcpy(output.data(), &status, sizeof(status));
            return reply(output.data(), sizeof(status) + std::strlen(text));
        }
        case OP_SELECT_EEPROM: {
            DrcSelectEeprom in;
            return receive(in) && !in.path[sizeof(in.path)-1] && ok(rf_bridge_select_eeprom(in.path, in.fresh));
        }
        case OP_SERIAL_CONNECT: {
            DrcSerialConnect in;
            return receive(in) && !in.port[sizeof(in.port)-1] && ok(connect_host_serial(in.port, in.baud));
        }
        }
        if (h.payload_bytes) return false;
        switch (h.opcode) {
        case OP_READ_TUNE_ADVISOR: {
            DrcTuneReply tune{};
            rf_bridge_read_tune_advisor(&tune);
            return reply(&tune, sizeof(tune));
        }
        case OP_CLEAR_TUNE_ADVISOR: rf_bridge_clear_tune_advisor(); return reply();
        case OP_COMMIT_EEPROM: return ok(rf_bridge_commit_eeprom());
        case OP_SUSPEND_FLIGHT: rf_bridge_suspend_flight(); return reply();
        case OP_SOFT_REBOOT: return ok(rf_bridge_soft_reboot());
        case OP_SERIAL_DISCONNECT: disconnect_host_serial(); return reply();
        case OP_SERIAL_STATUS: {
            const auto status = host_serial_status();
            return reply(status.data(), status.size());
        }
        default: return false;
        }
    }
};

int run(Channel pipe) {
    Request req{pipe, {}};
    bool initialized = false;
    while (read_all(pipe, &req.h, sizeof(req.h))) {
        const auto &h = req.h;
        if (h.magic != DRC_SITL_MAGIC || h.version != DRC_SITL_PROTOCOL_VERSION) return 2;
        if (h.opcode == OP_SHUTDOWN) return !h.payload_bytes && req.reply() ? 0 : 2;
        if (!initialized) {
            DrcInit in;
            if (h.opcode != OP_INIT || !req.receive(in) || in.eeprom_path[4095] ||
                in.protocol < 0 || in.protocol > 2) return 2;
            if (in.managed_usb) rf_bridge_use_managed_usb();
            if (in.hover_test_profile) rf_bridge_use_hover_test_profile();
            DrcStatus status{in.embedded
                ? rf_bridge_init_embedded(in.eeprom_path, static_cast<FrskyProtocol>(in.protocol))
                : rf_bridge_init(in.eeprom_path)};
            if (!req.reply(&status, sizeof(status)) || status.status) return 1;
            initialized = true;
        } else if (!req.dispatch()) return 2;
    }
    return 0;
}
}

int main(int argc, char **argv) {
    if (argc != 3 || std::strcmp(argv[1], "--pipe")) return 2;
#ifdef _WIN32
    std::wstring name;
    for (const unsigned char c : std::string(argv[2])) name += wchar_t(c);
    Channel pipe = CreateFileW(name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                              OPEN_EXISTING, 0, nullptr);
    if (pipe == INVALID_HANDLE_VALUE) return 1;
    // The board logs every flash word during EEPROM initialization.
    std::freopen("NUL", "w", stdout);
#else
    // The simulator owns the listening socket in a private directory.
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (!*argv[2] || std::strlen(argv[2]) >= sizeof(addr.sun_path)) return 2;
    std::strcpy(addr.sun_path, argv[2]);
    std::signal(SIGPIPE, SIG_IGN);
    std::freopen("/dev/null", "w", stdout);
    Channel pipe = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (pipe < 0) return 1;
    if (::connect(pipe, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
        std::perror("SITL socket");
        ::close(pipe);
        return 1;
    }
#endif
    int result = run(pipe);
    rf_bridge_shutdown();
#ifdef _WIN32
    CloseHandle(pipe);
#else
    ::close(pipe);
#endif
    return result;
}
