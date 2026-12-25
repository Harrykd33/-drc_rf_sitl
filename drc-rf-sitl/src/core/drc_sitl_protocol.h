#pragma once
#include "sim_types.hpp"

#define DRC_SITL_MAGIC 0x54495344u
#define DRC_SITL_PROTOCOL_VERSION 1
#define DRC_SITL_MAX_TEXT (1024u * 1024u)

// v1: Windows little-endian, IEEE binary32, 32-bit int and one-byte bool.
// All replies echo the opcode. Text payloads exclude the terminating NUL.
enum DrcSitlOpcode {
    OP_INIT = 1, OP_TICK, OP_EXEC_CLI, OP_READ_TUNE_ADVISOR, OP_CLEAR_TUNE_ADVISOR,
    OP_SELECT_EEPROM, OP_COMMIT_EEPROM, OP_SUSPEND_FLIGHT, OP_SOFT_REBOOT,
    OP_SERIAL_CONNECT, OP_SERIAL_DISCONNECT, OP_SERIAL_STATUS, OP_SHUTDOWN
};

#pragma pack(push, 1)
typedef struct DrcSitlHeader {
    uint32_t magic;
    uint16_t version;
    uint16_t opcode;
    uint32_t payload_bytes;
} DrcSitlHeader;

typedef struct DrcInit {
    char eeprom_path[4096];
    uint8_t embedded;
    int32_t protocol;
    uint8_t managed_usb, hover_test_profile;
} DrcInit;

typedef struct DrcTick {
    uint32_t dt_us;
    SimRcInput rc;
    uint8_t rc_valid;
    SimImuState imu;
    uint8_t single_switch, arming_inhibited;
} DrcTick;

typedef struct DrcTickReply {
    SimActuatorOut out;
    float rates[3], receiver_us[13];
    uint8_t receiver_valid, armed;
    char arm_block[64];
    uint8_t waiting_for_msp, arm_switch_active;
    int32_t stop_reason;
} DrcTickReply;

typedef struct DrcSelectEeprom { char path[4096]; uint8_t fresh; } DrcSelectEeprom;
typedef struct DrcSerialConnect { char port[128]; uint32_t baud; } DrcSerialConnect;
typedef struct DrcOk { uint8_t ok; } DrcOk;
// INIT returns status alone. EXEC_CLI appends response bytes to status.
typedef struct DrcStatus { int32_t status; } DrcStatus;
typedef SimTuneAdvisorSnapshot DrcTuneReply;
#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(DrcSitlHeader) == 12 && sizeof(DrcInit) == 4103);
static_assert(sizeof(DrcTick) == 143 && sizeof(DrcTickReply) == 200);
#endif
