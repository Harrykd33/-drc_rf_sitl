# DRC Rotorflight SITL

Standalone Windows firmware host under GPLv3 (see LICENSE). Build this
directory with MinGW-w64, Ninja and CMake 3.24 or later.

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build --config Release

CMake verifies the Rotorflight archive using RF_SHA256 and extracts it under
the build directory. Set RF_COMMIT and RF_SHA256 together to change revisions.
RF_SOURCE_DIR may point to an existing source checkout for offline builds.
sitl_sources.txt lists the firmware sources. embed.cmake adapts generated
copies for deterministic time, virtual devices and nonblocking TCP. The
flight/tune_advisor sources under src/core supply DRC's expanded metrics.

The simulator creates a local duplex byte pipe, launches drc_rf_sitl.exe
with --pipe followed by its Windows pipe name, and sends OP_INIT. The child
owns the EEPROM, serial device, TCP MSP/CLI endpoint (5761 by default) and
firmware state. Each OP_TICK advances the firmware by the supplied time
step (normally 500 microseconds). OP_SHUTDOWN or pipe disconnect ends the
session. No Godot or JSBSim installation is needed by the child.

The v1 C wire definitions are in src/core/drc_sitl_protocol.h and
src/core/sim_types.hpp. Keep both copies synchronized with the host. Bump
the protocol version for incompatible changes. CLI requests contain raw
command bytes. Responses start with a signed status followed by text.
An empty payload is represented by a zero payload_bytes field.
