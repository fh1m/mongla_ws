#!/usr/bin/env python3
"""Compile exact audited Pico source fragments; no serial ports or hardware.

This is a regression reproducer, not a claim about the true physical direction
of an unsigned eRPM measurement. It demonstrates stale sign and sample age.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile


def block(text, start):
    i = text.index(start)
    opening = text.index('{', i)
    depth = 0
    for end in range(opening, len(text)):
        depth += text[end] == '{'
        depth -= text[end] == '}'
        if depth == 0:
            return text[i:end + 1]
    raise ValueError('Unbalanced source block')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('board_root', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    source_path = args.board_root / 'src/pico/main.cpp'
    source = source_path.read_text()
    signed_rpm = block(source, 'static inline int16_t signedRpm(')
    switch = block(source, 'switch (s_esc[i]->getTelemetryPacket(&tval))')
    constants = []
    for name in ['THR_POLE_PAIRS', 'RPM_SIGN_FLIP_MAX', 'PRESENT_TIMEOUT_MS']:
        match = re.search(r'^static const[^\n]*\b' + name + r'\s*=.*?;', source, re.M)
        if not match:
            raise ValueError('Audited declaration not found: ' + name)
        constants.append(match.group(0))
    freshness = re.search(r'bool has_tlm = [^;]+;', source).group(0)
    cpp = r'''
#include <cstdint>
#include <cstdio>
constexpr int TL_NUM_THRUSTERS=8;
constexpr uint8_t TL_ST_RPM_VALID=1;
enum class BidirDshotTelemetryType {ERPM,VOLTAGE,CURRENT,TEMPERATURE,STATUS,STRESS,
    DEBUG_FRAME_1,DEBUG_FRAME_2,CHECKSUM_ERROR,NO_PACKET};
struct FakeEsc {
    BidirDshotTelemetryType type=BidirDshotTelemetryType::ERPM;
    uint32_t value=0;
    BidirDshotTelemetryType getTelemetryPacket(uint32_t* p){*p=value;return type;}
};
static int8_t s_rpm_sign[TL_NUM_THRUSTERS]={1,1,1,1,1,1,1,1};
static int s_prev_dir[TL_NUM_THRUSTERS]={1,1,1,1,1,1,1,1};
static float s_filt_rpm[TL_NUM_THRUSTERS]={0};
static float g_rpm_filt=0.30f;
static uint32_t s_last_tlm_ms[TL_NUM_THRUSTERS]={0};
static uint16_t s_tc_erpm[TL_NUM_THRUSTERS]={0},s_tc_edt[TL_NUM_THRUSTERS]={0},
    s_tc_crc[TL_NUM_THRUSTERS]={0},s_tc_none[TL_NUM_THRUSTERS]={0};
static FakeEsc esc;
static FakeEsc* s_esc[TL_NUM_THRUSTERS]={&esc};
''' + '\n'.join(constants) + '\n' + signed_rpm + '\n'
    cpp += 'void decode(uint32_t now){int i=0;uint8_t status[8]={0};uint32_t tval=0;\n'
    cpp += switch + '\n}\n'
    cpp += r'''
int main(){
    int first=signedRpm(0,1,7000);
    int reversed=0;
    for(int j=0;j<10000;++j) reversed=signedRpm(0,-1,5600);
    std::printf("{\"case\":\"reverse_without_low_speed_sample\",\"initial_output_rpm\":%d,"
                "\"requested_direction\":-1,\"unsigned_magnitude_rpm\":800,"
                "\"repeated_samples\":10000,\"reported_signed_rpm\":%d}\n",first,reversed);
    int low=signedRpm(0,-1,0),after=signedRpm(0,-1,5600);
    std::printf("{\"case\":\"zero_sample_resolves_latch\",\"zero_output\":%d,"
                "\"reported_signed_rpm\":%d}\n",low,after);
    esc.type=BidirDshotTelemetryType::ERPM;esc.value=7000;s_prev_dir[0]=1;
    decode(100);
    float held=s_filt_rpm[0];
    for(uint32_t now=200;now<=10100;now+=100){
        esc.type=BidirDshotTelemetryType::TEMPERATURE;esc.value=35;decode(now);
    }
    uint32_t now=10100;int i=0;
''' + freshness + r'''
    std::printf("{\"case\":\"edt_only_keeps_old_rpm_eligible\",\"actual_rpm_age_ms\":10000,"
                "\"freshness_gate\":%s,\"held_rpm\":%.3f,\"current_rpm\":%.3f,"
                "\"erpm_packets\":%u,\"edt_packets\":%u}\n",
                has_tlm?"true":"false",held,s_filt_rpm[0],s_tc_erpm[0],s_tc_edt[0]);
}
'''
    with tempfile.TemporaryDirectory(prefix='mongla-rpm-proof-') as temp:
        folder = Path(temp)
        (folder / 'proof.cpp').write_text(cpp)
        subprocess.run(['g++', '-std=c++17', '-O0', str(folder / 'proof.cpp'),
                        '-o', str(folder / 'proof')], check=True)
        rows = [json.loads(line) for line in subprocess.check_output(
            [str(folder / 'proof')], text=True).splitlines()]
    result = {
        'source_file': str(source_path),
        'source_sha256': hashlib.sha256(source.encode()).hexdigest(),
        'method': 'C++ compilation of exact signedRpm, telemetry switch, freshness expression',
        'physical_direction_measured': False,
        'serial_hardware_used': False,
        'rows': rows,
    }
    print(json.dumps(result, indent=2))
    if args.output:
        args.output.write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    main()
