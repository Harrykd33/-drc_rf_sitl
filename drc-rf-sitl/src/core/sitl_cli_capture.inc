// Compiled into Rotorflight's CLI translation unit. Its parser reads a
// memory-backed serial port on the same worker that runs the firmware.
#include <stdio.h>

static const char *captureInput;
static char *captureOutput;
static size_t captureCapacity, captureLength;
static bool captureTruncated;

static uint32_t captureWaiting(const serialPort_t *port)
{
    UNUSED(port);
    return *captureInput != '\0';
}

static uint8_t captureRead(serialPort_t *port)
{
    UNUSED(port);
    const char byte = *captureInput++;
    return byte == '\n' ? '\r' : byte;
}

static void captureWrite(serialPort_t *port, const void *data, int count)
{
    UNUSED(port);
    size_t available = captureCapacity - 1 - captureLength;
    size_t length = MIN((size_t)count, available);
    memcpy(captureOutput + captureLength, data, length);
    captureLength += length;
    captureOutput[captureLength] = '\0';
    captureTruncated |= length < (size_t)count;
}

static const struct serialPortVTable captureVTable = {
    .serialTotalRxWaiting = captureWaiting,
    .serialRead = captureRead,
    .writeBuf = captureWrite,
};

static bool matchesToken(const char *line, size_t length, const char *token)
{
    return strlen(token) == length && strncasecmp(line, token, length) == 0;
}

int sitl_cli_capture(const char *text, char *response, size_t capacity)
{
    if (cliMode || ARMING_FLAG(ARMED)) {
        snprintf(response, capacity, "Rotorflight is armed or its TCP CLI is busy.");
        return 1;
    }

    const size_t inputLength = strlen(text);
    if (inputLength > 128 * 1024) {
        snprintf(response, capacity, "CLI text exceeds 128 KiB.");
        return 1;
    }
    // Preflight the complete script before executing it. Hardware topology
    // commands in dumps are skipped so the SITL keeps its virtual wiring.
    static const char *const commands[] = {
        "adjfunc", "aux", "batch", "beacon", "beeper", "defaults", "diff",
        "dump", "feature", "get", "map", "mixer", "profile", "rateprofile",
        "rxfail", "save", "servo", "set", "status", "tasks", "version"
    };
    static const char *const hardware[] = {
        "board_name", "board_design", "manufacturer_id", "signature", "resource",
        "dma", "timer", "serial"
    };

    char *input = malloc(inputLength + 2);
    if (!input) return 1;
    size_t used = 0;
    for (const char *start = text; *start;) {
        const char *end = start;
        while (*end && *end != '\n' && *end != '\r') ++end;
        const char *next = *end ? end + 1 : end;
        while (start < end && (*start == ' ' || *start == '\t')) ++start;
        if (start == end || *start == '#') {
            start = next;
            continue;
        }
        const char *tokenEnd = start;
        while (tokenEnd < end && *tokenEnd != ' ' && *tokenEnd != '\t') ++tokenEnd;
        bool skip = false;
        for (unsigned i = 0; i < ARRAYLEN(hardware); ++i)
            skip |= matchesToken(start, tokenEnd - start, hardware[i]);
        if (!skip) {
            bool allowed = false;
            for (unsigned i = 0; i < ARRAYLEN(commands); ++i)
                allowed |= matchesToken(start, tokenEnd - start, commands[i]);
            const size_t count = end - start;
            if (!allowed || count >= sizeof cliBuffer) {
                snprintf(response, capacity, "Unsupported or oversized CLI line: %.80s", start);
                free(input);
                return 1;
            }
            for (const char *p = start; p < end; ++p) {
                const char c = *p == '\t' ? ' ' : *p;
                if (c < ' ' || c > '~' || c == '?') {
                    snprintf(response, capacity, "Unsupported CLI character in %.80s", start);
                    free(input);
                    return 1;
                }
                input[used++] = c;
            }
            input[used++] = '\r';
        }
        start = next;
    }
    input[used] = '\0';

    serialPort_t port = {.vTable = &captureVTable};
    captureInput = input;
    captureOutput = response;
    captureCapacity = capacity;
    captureLength = 0;
    captureTruncated = false;
    embeddedCliError = false;
    embeddedCli = true;
    const bool alreadyBlocked = getArmingDisableFlags() & ARMING_DISABLED_CLI;
    cliEnter(&port);
    cliWriterFlush();
    // Drop the welcome banner so exported output is a replayable CLI file.
    captureLength = 0;
    response[0] = '\0';
    captureTruncated = false;
    cliProcess();
    cliWriterFlush();
    cliMode = false;
    cliPort = NULL;
    cliWriter = NULL;
    cliErrorWriter = NULL;
    bufferIndex = 0;
    memset(cliBuffer, 0, sizeof cliBuffer);
#ifdef USE_CLI_BATCH
    resetCommandBatch();
#endif
    embeddedCli = false;
    if (!alreadyBlocked) unsetArmingDisabled(ARMING_DISABLED_CLI);
    free(input);
    if (captureTruncated) return 2;
    return embeddedCliError ? 1 : 0;
}
