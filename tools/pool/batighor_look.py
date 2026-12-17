#!/usr/bin/env python3
"""See what the operator sees: a screenshot of every Batighor window, from the app itself.

`batighor_desktop.py` opens each Lichtblick window with Chromium's DevTools
endpoint on 127.0.0.1 (the console on 9222, Vitals on 9223). This asks each
window for its own picture, the pixels the app drew, so a view is checked
in the desktop app the operator uses and not in a browser standing in for it.
It can also press a tab or a button by its label first, to walk the views.

    python3 tools/pool/batighor_look.py                  # every window, one PNG each
    python3 tools/pool/batighor_look.py --click Pilot    # press the tab labelled Pilot, then look
    python3 tools/pool/batighor_look.py --list           # the windows it can see
    python3 tools/pool/batighor_look.py --out DIR        # where the pictures go
    python3 tools/pool/batighor_look.py --self-test

The pictures go to `$MONGLA_RUN_DIR/looks/` when a run is open, else
`~/mongla/looks/<time>/`, and their paths are printed. A window that does
not answer is named and the rest are still taken: the tool exits 1 only when
it saw none. Standard library only.
"""
from __future__ import annotations

import argparse
import base64
import datetime
import json
import os
import socket
import struct
import sys
import urllib.request
from pathlib import Path

PORTS = {'console': 9222, 'vitals': 9223}


class Socket:
    """The smallest WebSocket client CDP needs: text frames out (masked), frames in."""

    def __init__(self, url: str, timeout: float = 15.0):
        assert url.startswith('ws://'), url
        hostport, _, path = url[5:].partition('/')
        host, _, port = hostport.partition(':')
        self.s = socket.create_connection((host, int(port or 80)), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f'GET /{path} HTTP/1.1\r\nHost: {hostport}\r\nUpgrade: websocket\r\n'
                        f'Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n'
                        'Sec-WebSocket-Version: 13\r\n\r\n').encode())
        head = b''
        while b'\r\n\r\n' not in head:
            chunk = self.s.recv(1)
            if not chunk:
                raise ConnectionError('closed during the handshake')
            head += chunk
        if b' 101 ' not in head.split(b'\r\n', 1)[0]:
            raise ConnectionError(head.split(b'\r\n', 1)[0].decode(errors='replace'))
        self.next_id = 0

    def _exact(self, n: int) -> bytes:
        out = b''
        while len(out) < n:
            chunk = self.s.recv(n - len(out))
            if not chunk:
                raise ConnectionError('closed')
            out += chunk
        return out

    def send(self, text: str) -> None:
        data = text.encode()
        mask = os.urandom(4)
        n = len(data)
        head = bytes([0x81]) + (bytes([0x80 | n]) if n < 126 else
                                bytes([0x80 | 126]) + struct.pack('>H', n) if n < 65536 else
                                bytes([0x80 | 127]) + struct.pack('>Q', n))
        self.s.sendall(head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def recv(self) -> str:
        parts = []
        while True:
            b0, b1 = self._exact(2)
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack('>H', self._exact(2))[0]
            elif n == 127:
                n = struct.unpack('>Q', self._exact(8))[0]
            payload = self._exact(n)
            op = b0 & 0x0F
            if op == 0x8:
                raise ConnectionError('closed by the app')
            if op in (0x9, 0xA):            # ping, pong: nothing to say
                continue
            parts.append(payload)
            if b0 & 0x80:
                return b''.join(parts).decode()

    def call(self, method: str, **params):
        self.next_id += 1
        me = self.next_id
        self.send(json.dumps({'id': me, 'method': method, 'params': params}))
        while True:
            msg = json.loads(self.recv())
            if msg.get('id') == me:
                if 'error' in msg:
                    raise RuntimeError(f"{method}: {msg['error'].get('message')}")
                return msg.get('result', {})


def pages(port: int) -> list:
    with urllib.request.urlopen(f'http://127.0.0.1:{port}/json/list', timeout=3) as r:
        return [t for t in json.load(r) if t.get('type') == 'page']


# Find the element whose own text is the label, the smallest one that says
# exactly that, so a tab is pressed rather than the panel that holds it. The
# press itself is a real mouse press through DevTools: Lichtblick's tabs act
# on pointer events and ignore a scripted `.click()` (seen 2026-12-17).
CLICK_JS = """(label => {
  const want = label.trim().toLowerCase();
  const seen = e => { const r = e.getBoundingClientRect(); return r.width > 0 && r.height > 0; };
  // A Lichtblick tab carries its name only as a title; a button or heading as its text.
  let all = [...document.querySelectorAll('[title]')].filter(e =>
      seen(e) && e.getAttribute('title').trim().toLowerCase() === want);
  if (!all.length) all = [...document.querySelectorAll('body *')].filter(e =>
      seen(e) && (e.innerText || '').trim().toLowerCase() === want);
  if (!all.length) return 'none';
  all.sort((a, b) => a.getBoundingClientRect().width * a.getBoundingClientRect().height
                   - b.getBoundingClientRect().width * b.getBoundingClientRect().height);
  const r = all[0].getBoundingClientRect();
  return [r.left + r.width / 2, r.top + r.height / 2];
})"""


def out_dir(given: str | None) -> Path:
    if given:
        d = Path(given)
    elif os.environ.get('MONGLA_RUN_DIR'):
        d = Path(os.environ['MONGLA_RUN_DIR']) / 'looks'
    else:
        d = Path.home() / 'mongla' / 'looks' / datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    d.mkdir(parents=True, exist_ok=True)
    return d


def look(name: str, page: dict, dest: Path, click: str | None, wait_s: float) -> Path:
    ws = Socket(page['webSocketDebuggerUrl'])
    if click:
        at = ws.call('Runtime.evaluate', expression=f'{CLICK_JS}({json.dumps(click)})',
                     returnByValue=True)['result'].get('value')
        if at == 'none':
            print(f'WARNING: {name} shows nothing labelled {click!r}')
        else:
            x, y = at
            for kind in ('mouseMoved', 'mousePressed', 'mouseReleased'):
                ws.call('Input.dispatchMouseEvent', type=kind, x=x, y=y, button='left',
                        clickCount=1)
            print(f'{name}: pressed {click!r} at {x:.0f},{y:.0f}')
    import time
    time.sleep(wait_s)
    shot = ws.call('Page.captureScreenshot', format='png')
    tag = f'-{click.lower().replace(" ", "_")}' if click else ''
    path = dest / f'{name}{tag}-{datetime.datetime.now().strftime("%H%M%S")}.png'
    path.write_bytes(base64.b64decode(shot['data']))
    return path


def self_test() -> int:
    # The frame encoder against RFC 6455's own example ("Hello", masked).
    s = Socket.__new__(Socket)
    sent = []
    s.s = type('S', (), {'sendall': lambda self, b: sent.append(b)})()
    os_urandom = os.urandom
    os.urandom = lambda n: bytes([0x37, 0xfa, 0x21, 0x3d])
    try:
        s.send('Hello')
    finally:
        os.urandom = os_urandom
    assert sent[0] == bytes.fromhex('818537fa213d7f9f4d5158'), sent[0].hex()
    # And the decoder on an unmasked "Hello" from the other side.
    buf = bytearray(bytes.fromhex('810548656c6c6f'))
    s._exact = lambda n: bytes([buf.pop(0) for _ in range(n)])
    assert s.recv() == 'Hello'
    print('ok: frames encode and decode as RFC 6455 section 5.7 says')
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--click', help='press the tab or button with exactly this label first')
    ap.add_argument('--window', choices=sorted(PORTS), help='only this window')
    ap.add_argument('--wait', type=float, default=1.5, help='seconds to let a view draw')
    ap.add_argument('--out')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    dest = None if a.list else out_dir(a.out)
    seen = 0
    for name, port in PORTS.items():
        if a.window and name != a.window:
            continue
        try:
            found = pages(port)
        except OSError:
            print(f'WARNING: no {name} window answers on 127.0.0.1:{port} '
                  f'(opened by batighor_desktop.py? an app opened another way has no endpoint)')
            continue
        for i, page in enumerate(found):
            label = name if len(found) == 1 else f'{name}{i}'
            if a.list:
                print(f'{label}: {page.get("title")}  {page.get("url", "")[:100]}')
                seen += 1
                continue
            try:
                print(f'ok  {label}: {look(label, page, dest, a.click, a.wait)}')
                seen += 1
            except (OSError, RuntimeError, ConnectionError) as e:
                print(f'WARNING: {label} did not answer: {e}')
    return 0 if seen else 1


if __name__ == '__main__':
    sys.exit(main())
