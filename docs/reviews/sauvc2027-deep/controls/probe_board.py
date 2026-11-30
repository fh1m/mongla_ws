"""Run unchanged PR #39/#84 allocator C++ with a geometry-only native seam.

The two original source files are read with git show, not edited. Only the
frames.h provider is replaced, allowing the measured CAD columns and removal
of stations to enter begin(). This does not test flight frame selection,
channel wiring, motor polarity, sensor timing, or any MCU binary.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import tempfile


PR39 = "7b445a011722534b7144a7f8731b8f2be2f224ee"
PR84 = "18225f6d9c0164c4137ee4a1a754055162b4985a"

FRAME_SEAM = r'''#pragma once
#define ALLOC_MAX_THRUSTERS 8
namespace frames {
struct Thruster { const char* name; float pos[3]; float axis[3]; };
struct Frame { const char* name; int n; const Thruster* t; };
extern Frame fixture;
inline const Frame* get(int) { return &fixture; }
}
'''

DRIVER = r'''#include "control/allocator.h"
#include <iostream>
#include <iomanip>
namespace frames { Frame fixture = {"native-cad-no-channel-map", 0, nullptr}; }
int main() {
    int n;
    if (!(std::cin >> n) || n < 0 || n > ALLOC_MAX_THRUSTERS) return 2;
    frames::Thruster all[ALLOC_MAX_THRUSTERS]{};
    for (int j=0; j<n; ++j) {
        all[j].name="native-station";
        for (int k=0; k<3; ++k) std::cin >> all[j].pos[k];
        for (int k=0; k<3; ++k) std::cin >> all[j].axis[k];
    }
    int count;
    std::cin >> count;
    std::cout << std::setprecision(9);
    for (int c=0; c<count; ++c) {
        unsigned mask; int priority; float demand[6];
        std::cin >> mask >> priority;
        for (int k=0; k<6; ++k) std::cin >> demand[k];
        if (!std::cin) return 3;
        frames::Thruster live[ALLOC_MAX_THRUSTERS]{};
        int original[ALLOC_MAX_THRUSTERS]{};
        int nc=0;
        for (int j=0; j<n; ++j) if (!(mask & (1u<<j))) {
            live[nc]=all[j]; original[nc]=j; ++nc;
        }
        frames::fixture={"native-cad-no-channel-map",nc,live};
        bool ready=allocator::begin(99);
        float command[ALLOC_MAX_THRUSTERS]{};
        auto result=allocator::allocate(demand,priority,command);
        float expanded[ALLOC_MAX_THRUSTERS]{};
        for (int j=0; j<nc; ++j) expanded[original[j]]=command[j];
        std::cout << "{\"ready\":" << (ready?"true":"false")
                  << ",\"ok\":" << (result.ok?"true":"false")
                  << ",\"unactuated_mask\":" << allocator::unactuatedMask()
                  << ",\"refused_mask\":" << result.refused_mask
                  << ",\"scale_attitude\":" << result.scale_attitude
                  << ",\"scale_translation\":" << result.scale_translation
                  << ",\"authority\":[";
        for (int k=0;k<6;++k) { if(k) std::cout<<','; std::cout<<allocator::authority(k); }
        std::cout << "],\"u\":[";
        for (int j=0;j<n;++j) { if(j) std::cout<<','; std::cout<<expanded[j]; }
        std::cout << "]}\n";
    }
    return 0;
}
'''


def run_board(board_repo, ref, document, requests):
    """requests = [(disabled bitmask, priority 0/1, six normalized demands)]."""
    provenance = {"commit": ref, "files": {}, "seam": "frames.h native provider only"}
    with tempfile.TemporaryDirectory(prefix="mongla-allocator-native-") as directory:
        path = Path(directory)
        (path / "control").mkdir()
        for name in ("allocator.cpp", "allocator.h"):
            original = subprocess.run(
                ["git", "-C", str(board_repo), "show", f"{ref}:src/control/{name}"],
                check=True, capture_output=True).stdout
            (path / "control" / name).write_bytes(original)
            provenance["files"][f"src/control/{name}"] = hashlib.sha256(original).hexdigest()
        (path / "control" / "frames.h").write_text(FRAME_SEAM)
        (path / "driver.cpp").write_text(DRIVER)
        command = ["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                   "-I", str(path), str(path / "driver.cpp"),
                   str(path / "control" / "allocator.cpp"), "-o", str(path / "probe")]
        subprocess.run(command, check=True, capture_output=True, text=True)
        rows = [str(len(document["thrusters"]))]
        for thruster in document["thrusters"]:
            rows.append(" ".join(map(str, thruster["lever_arm_from_datum_m"] +
                                       thruster["unit_direction_cad"])))
        rows.append(str(len(requests)))
        for mask, priority, demand in requests:
            rows.append(" ".join(map(str, [mask, priority, *demand])))
        output = subprocess.run([str(path / "probe")], input="\n".join(rows) + "\n",
                                check=True, capture_output=True, text=True)
    records = [json.loads(line) for line in output.stdout.splitlines()]
    if len(records) != len(requests):
        raise RuntimeError("native probe record count mismatch")
    return provenance, records
