"""Test the actual CubeMars codec against fixed servo-mode byte fixtures."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="terrascout-cubemars-") as directory:
    tmp = Path(directory)
    shutil.copy(root / "include/protocols/cubemars_protocol.hpp", tmp)
    (tmp / "can.hpp").write_text("""#pragma once
#include <cstdint>
class Can {public:
struct Frame {uint32_t id=0;bool extended=false,rtr=false;
uint8_t dlc=0;uint8_t data[8]{};};
};
""")
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                    "-Werror", "-I", str(tmp),
                    str(root / "src/protocols/cubemars_protocol.cpp"),
                    str(root / "test/cubemars_host.cpp"), "-o", str(tmp / "test")], check=True)
    subprocess.run([str(tmp / "test")], check=True)
print("CubeMars host tests passed")
