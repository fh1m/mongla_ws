#!/usr/bin/env python3
"""Write Wi-Fi values from NUL-delimited stdin as JSON (a YAML subset).

Credentials never enter command arguments or a hand-quoted YAML template.
The destination is replaced only after a complete mode-0600 file is written.
"""
import json
import os
from pathlib import Path
import sys
import tempfile


def write_config(destination, country, ssid, password):
    data = {'network': {'version': 2, 'wifis': {'wlan0': {
        'optional': True, 'dhcp4': True, 'regulatory-domain': country,
        'access-points': {ssid: {'password': password}}}}}}
    path = Path(destination)
    fd, temporary = tempfile.mkstemp(prefix='.wifi-', dir=path.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            json.dump(data, stream, ensure_ascii=False, indent=2)
            stream.write('\n')
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def main():
    values = sys.stdin.buffer.read().split(b'\0')
    if len(sys.argv) != 2 or len(values) != 4 or values[-1] != b'':
        raise SystemExit('expected output path and three NUL-delimited values on stdin')
    write_config(sys.argv[1], *(value.decode('utf-8') for value in values[:-1]))


if __name__ == '__main__':
    main()
