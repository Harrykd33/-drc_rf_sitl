"""Exercise the standalone v5 server across two sessions sharing an EEPROM."""
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile


def session(binary, directory, listener):
    proc = subprocess.Popen([binary, "--pipe", directory + "/sitl.sock"], cwd=directory)
    try:
        with listener.accept()[0] as conn, conn.makefile("rb") as reply:
            conn.settimeout(20)

            def exchange(op, body, size):
                def header(n):
                    return struct.pack("<IHHI", 0x54495344, 5, op, n)

                conn.sendall(header(len(body)) + body)
                if reply.read(12) != header(size):
                    raise RuntimeError(f"Invalid header for opcode {op}")
                result = reply.read(size)
                if len(result) != size:
                    raise RuntimeError(f"Short reply for opcode {op}")
                return result

            init = struct.pack("<4096sBiBB", b"test.bin", 1, 0, 0, 0)
            if exchange(1, init, 4) != bytes(4):
                raise RuntimeError("Firmware initialization failed")
            for tick in range(100):
                result = exchange(2, struct.pack("<I171x", 500), 224)
                reason, = struct.unpack_from("<i", result, 220)
                if reason:
                    raise RuntimeError(f"Stop reason {reason} at tick {tick}")
            exchange(13, b"", 0)
        if proc.wait(timeout=15):
            raise RuntimeError("Shutdown failed")
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()


with tempfile.TemporaryDirectory(dir="/tmp") as tmp, socket.socket(socket.AF_UNIX) as listener:
    listener.bind(tmp + "/sitl.sock")
    listener.listen(1)
    listener.settimeout(15)
    for i in range(2):
        session(Path(sys.argv[1]).resolve(), tmp, listener)
        print(f"Session {i + 1} passed 100 ticks")
