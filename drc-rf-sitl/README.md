# DRC Rotorflight SITL

Standalone firmware host under GPLv3 (see LICENSE). Build this directory
with CMake 3.24+, Ninja and a C++20 compiler. The tested targets are
Windows x64 (MinGW-w64), Linux x64 (GCC) and Apple silicon (Apple Clang).

    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build --config Release

CMake verifies the Rotorflight archive using RF_SHA256 and extracts it under
the build directory. Set RF_COMMIT and RF_SHA256 together to change revisions.
RF_SOURCE_DIR may point to an existing source checkout for offline builds.
sitl_sources.txt lists the firmware sources. embed.cmake adapts generated
copies for deterministic time, virtual devices and nonblocking TCP. The
flight/tune_advisor sources under src/core supply DRC's expanded metrics.

On Windows the simulator creates a local duplex byte pipe and launches
drc_rf_sitl.exe --pipe PIPE_NAME. On Linux and macOS the parent binds
and listens on an AF_UNIX SOCK_STREAM socket in a private directory
(mode 0700), then launches ./build/drc_rf_sitl --pipe /path/to/socket.
Use a short absolute path (under 104 bytes including the terminator).
Accept the child connection, send OP_INIT and remove the socket when done.
The simulator needs a matching Unix client to use the native hosts. The child
owns the EEPROM, serial device, TCP MSP/CLI endpoint (5761 by default) and
firmware state. Each OP_TICK advances the firmware by the supplied time
step (normally 500 microseconds). OP_SHUTDOWN or pipe disconnect ends the
session. No Godot or JSBSim installation is needed by the child.

The v5 C wire definitions are in src/core/drc_sitl_protocol.h and
src/core/sim_types.hpp. Keep both copies synchronized with the host. Bump
the protocol version for incompatible changes. CLI requests contain raw
command bytes. Responses start with a signed status followed by text.
An empty payload is represented by a zero payload_bytes field.

## Version releases

Push a new version tag on a commit containing the workflow, for example
`git tag v4.7.1-rc.1` then `git push origin v4.7.1-rc.1`.
After all three builds pass, review the draft under GitHub Releases.
The draft includes generated notes, a Windows ZIP, Linux and macOS
tarballs and SHA256SUMS.txt. Extract Unix packages with tar -xzf to
preserve execute permissions. Tags with a prerelease suffix such as
-rc.1 are marked as prereleases. Publishing remains manual.
Pushes to main and manual runs build and check packages without creating
releases. This workflow does not update the external R2 firmware manifest.
