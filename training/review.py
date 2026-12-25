#!/usr/bin/env python3
"""Look through what `label.py` labelled, least sure first, and put right what is wrong. In a browser.

    training/review.py ~/arati_data/datasets/labelled/today          # then open http://localhost:8790
    training/review.py --self-test

One card is one prop followed through the film, with six moments of it: a person judges the prop once, not
once a picture. Keys: Enter it is right, X it is nothing, 1 to 9 it is that class, U takes the last answer back, left and right
move. Every answer is written at once to `answers.json`; `Write the labels` makes them the labels: a
doubtful picture whose props have all been answered comes back into the set.
"""
import argparse
import collections
import json
import pathlib
import sys
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from label import write_rows

PAGE = """<!doctype html><meta charset=utf-8><title>Arati labels</title><style>
body{margin:0;background:#101214;color:#e8e6e1;font:15px/1.5 system-ui,sans-serif}
header{display:flex;gap:24px;align-items:baseline;padding:14px 24px;border-bottom:1px solid #2a2e33}
header b{font-size:17px}#left{margin-left:auto;color:#9aa0a6}main{padding:20px 24px;max-width:1500px;margin:auto}
#six{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}#six img{width:100%;display:block;background:#1b1e22}
#what{display:flex;gap:18px;align-items:baseline;margin:0 0 14px}#name{font-size:26px;font-weight:600}
#why{color:#9aa0a6}#keys{display:flex;flex-wrap:wrap;gap:8px;margin-top:16px}
button{background:#1b1e22;color:inherit;border:1px solid #363b41;border-radius:4px;padding:8px 14px;font:inherit;cursor:pointer}
button:hover,button:focus-visible{border-color:#ff7a1a}button b{color:#ff7a1a;margin-right:6px}
.said{color:#ff7a1a}@media(max-width:800px){#six{grid-template-columns:repeat(2,1fr)}}
</style><header><b>Arati labels</b><span id=film></span><span id=left></span><button id=write>Write the labels</button></header>
<main><div id=what><span id=name></span><span id=why></span><span id=said class=said></span></div><div id=six></div><div id=keys></div></main>
<script>
let d,at=0;const $=i=>document.getElementById(i);
const send=(a)=>fetch('answer',{method:'POST',body:JSON.stringify(a)});
function show(){const t=d.tracks[at];if(!t){$('name').textContent='No tracks';return}
 $('name').textContent=t.name;$('why').textContent=`${t.hits} sightings, seen in ${Math.round(100*t.seen)} % of its pictures, best ${t.best}${t.split>.2?', its class is disputed':''}. ${t.believed?'Believed':'Not believed'}`;
 const a=d.answers[t.number];$('said').textContent=a===undefined?'':a===''?'you said: nothing':'you said: '+a;
 $('six').innerHTML=[0,1,2,3,4,5].map(k=>`<img src="shot?track=${t.number}&k=${k}" alt="">`).join('');
 const n=Object.keys(d.answers).length;$('left').textContent=`${at+1} of ${d.tracks.length}, ${n} answered`}
const last=[];function say(v){const t=d.tracks[at];last.push([at,d.answers[t.number]]);d.answers[t.number]=v;send({track:t.number,is:v});if(at<d.tracks.length-1)at++;show()}
function undo(){const was=last.pop();if(!was)return;at=was[0];const t=d.tracks[at];if(was[1]===undefined)delete d.answers[t.number];else d.answers[t.number]=was[1];send({track:t.number,is:was[1]??null});show()}
function go(k){at=Math.max(0,Math.min(d.tracks.length-1,at+k));show()}
onkeydown=e=>{if(e.target.tagName=='BUTTON'&&e.key=='Enter')return;const t=d.tracks[at];if(e.key=='Enter')say(t.name);else if(e.key=='x'||e.key=='X')say('');else if(e.key=='u'||e.key=='U')undo();
 else if(e.key=='ArrowRight')go(1);else if(e.key=='ArrowLeft')go(-1);else if(+e.key>0&&d.classes[+e.key-1])say(d.classes[+e.key-1])}
fetch('all').then(r=>r.json()).then(x=>{d=x;$('film').textContent=d.source.split('/').pop();
 at=Math.max(0,d.tracks.findIndex(t=>!(t.number in d.answers)));
 const b=(k,t,f)=>{const e=document.createElement('button');e.innerHTML=`<b>${k}</b>${t}`;e.onclick=()=>{f();e.blur()};$('keys').append(e)};
 b('Enter','right',()=>say(d.tracks[at].name));b('X','nothing',()=>say(''));d.classes.forEach((c,i)=>b(i+1,c,()=>say(c)));b('U','undo',undo);show()});
$('write').onclick=()=>{$('write').textContent='Writing';fetch('write',{method:'POST'}).then(r=>r.json()).then(x=>{$('write').textContent=`Written: ${x.labelled} pictures`})}
</script>"""


class Review:
    def __init__(self, at):
        self.at = pathlib.Path(at)
        self.all = json.loads((self.at / 'tracks.json').read_text())
        self.by = {t['number']: t for t in self.all['tracks']}
        said = self.at / 'answers.json'
        self.answers = {int(k): v for k, v in json.loads(said.read_text()).items()} if said.exists() else {}
        self.lock, self.film = threading.Lock(), None

    def answer(self, track, is_) -> None:
        if track not in self.by or (is_ and is_ not in self.all['classes']):
            raise ValueError('no such track or class')
        with self.lock:
            if is_ is None:
                self.answers.pop(track, None)
            else:
                self.answers[track] = is_
            new = self.at / 'answers.json.new'
            new.write_text(json.dumps(self.answers))
            new.replace(self.at / 'answers.json')

    def named(self, t):
        """What the prop is after the answers: a class, '' for nothing, None while nobody can say."""
        said = self.answers.get(t['number'])
        return said if said is not None else t['name'] if t['believed'] else '' if t['best'] <= 0.2 else None

    def frame(self, k):
        source = pathlib.Path(self.all['source'])
        if source.is_dir():
            from common import pictures
            return cv2.imread(str(sorted(pictures(source), key=lambda p: (len(p.name), p.name))[k]))
        with self.lock:
            self.film = self.film or cv2.VideoCapture(str(source))
            self.film.set(cv2.CAP_PROP_POS_FRAMES, k)
            return self.film.read()[1]

    def shot(self, track, k) -> bytes:
        """One of six moments spread over the track: the whole picture, and the prop beside it, larger."""
        t = self.by[track]
        ks = sorted(t['boxes'], key=int)
        at = ks[min(len(ks) - 1, round(k * (len(ks) - 1) / 5))]
        frame = self.frame(int(at))
        if frame is None:
            frame = np.zeros((self.all['size'][1], self.all['size'][0], 3), np.uint8)
        x0, y0, x1, y1 = t['boxes'][at]
        side = max(x1 - x0, y1 - y0, 40) * 0.8
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        near = frame[max(0, int(cy - side)):int(cy + side), max(0, int(cx - side)):int(cx + side)]
        cv2.rectangle(frame, (int(x0) - 2, int(y0) - 2), (int(x1) + 2, int(y1) + 2), (26, 122, 255), 2)
        whole = cv2.resize(frame, (640, 360))
        near = cv2.resize(near, (360, 360)) if near.size else np.zeros((360, 360, 3), np.uint8)
        return cv2.imencode('.jpg', np.hstack([whole, near]), [cv2.IMWRITE_JPEG_QUALITY, 82])[1].tobytes()

    def write(self) -> dict:
        """The labels again from the tracks and the answers. A picture with a prop nobody can name has none."""
        size, classes = self.all['size'], self.all['classes']
        boxes, open_ = collections.defaultdict(list), set()
        for t in self.all['tracks']:
            name = self.named(t)
            for k, b in t['boxes'].items():
                if name is None:
                    open_.add(int(k))
                elif name:
                    boxes[int(k)].append((name, b))
        n = 0
        for p in sorted((self.at / 'images').iterdir()):
            k, to = int(self.all['pictures'][p.stem]), self.at / 'labels' / f'{p.stem}.txt'
            if k in open_:
                if to.exists():                      # kept aside, so nothing a person wrote is lost
                    (self.at / 'in_doubt').mkdir(exist_ok=True)
                    to.replace(self.at / 'in_doubt' / to.name)
                continue
            to.write_text(write_rows(boxes[k], classes, size))
            n += 1
        return dict(labelled=n, in_doubt=len(list((self.at / 'images').iterdir())) - n)


def serve(review, port) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def give(self, body, kind='application/json', code=200):
            body = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == '/':
                self.give(PAGE, 'text/html; charset=utf-8')
            elif u.path == '/all':
                tracks = [{k: v for k, v in t.items() if k != 'boxes'} for t in review.all['tracks']]
                self.give(json.dumps(dict(source=review.all['source'], classes=review.all['classes'], tracks=tracks, answers=review.answers)))
            elif u.path == '/shot':
                q = parse_qs(u.query)
                try:
                    self.give(review.shot(int(q['track'][0]), int(q['k'][0])), 'image/jpeg')
                except (KeyError, ValueError, IndexError):
                    self.give('no such picture', 'text/plain', 404)
            else:
                self.give('nothing here', 'text/plain', 404)

        def do_POST(self):
            # Only this page may answer: another site open in the same browser cannot.
            origin = self.headers.get('Origin')
            if origin and urlparse(origin).netloc != self.headers.get('Host'):
                return self.give('{}', code=403)
            body = self.rfile.read(min(int(self.headers.get('Content-Length', 0)), 10000))
            if self.path == '/write':
                return self.give(json.dumps(review.write()))
            try:
                a = json.loads(body)
                review.answer(int(a['track']), a['is'])
                self.give('{}')
            except (ValueError, KeyError, TypeError):
                self.give('{}', code=400)

        def log_message(self, *a):
            pass
    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def self_test() -> int:
    """A prop renamed, one thrown out and one left open, over HTTP as the page does it."""
    import urllib.error
    import urllib.request
    with tempfile.TemporaryDirectory() as td:
        td = pathlib.Path(td)
        for d in ('film', 'images', 'labels'):
            (td / d).mkdir()
        for k in range(4):
            for d in ('film', 'images'):
                cv2.imwrite(str(td / d / f'{k}.jpg'), np.full((100, 200, 3), 40 * k, np.uint8))
        (td / 'labels/3.txt').write_text('0 .5 .5 .1 .1\n')

        def track(n, name, believed, ks):
            return dict(number=n, name=name, votes={}, hits=4, seen=1.0, best=0.5, split=0.0, believed=believed,
                        boxes={k: [20, 20, 60, 80] for k in ks})
        (td / 'tracks.json').write_text(json.dumps(dict(
            source=str(td / 'film'), size=[200, 100], classes=['gate', 'flare'], pictures={str(k): k for k in range(4)},
            tracks=[track(1, 'gate', True, [0, 1]), track(2, 'flare', True, [1]), track(3, 'gate', False, [2]), track(4, 'gate', False, [3])])))
        s = serve(Review(td), 0)
        threading.Thread(target=s.serve_forever, daemon=True).start()
        at = f'http://127.0.0.1:{s.server_address[1]}/'

        def post(path, body=None, **headers):
            try:
                return json.loads(urllib.request.urlopen(urllib.request.Request(at + path, json.dumps(body).encode(), headers)).read())
            except urllib.error.HTTPError as e:
                return e.code
        post('answer', dict(track=1, **{'is': 'flare'}))
        post('answer', dict(track=2, **{'is': ''}))
        post('answer', dict(track=3, **{'is': 'gate'}))
        refused = post('answer', dict(track=1, **{'is': 'shark'})), post('write', Origin='http://elsewhere.example')
        done = post('write')
        shot = urllib.request.urlopen(at + 'shot?track=1&k=5').read()
        s.shutdown()
        rows = {k: (td / f'labels/{k}.txt').read_text().split()[:1] if (td / f'labels/{k}.txt').exists() else None for k in range(4)}
        good = (rows == {0: ['1'], 1: ['1'], 2: ['0'], 3: None} and (td / 'in_doubt/3.txt').exists() and refused == (400, 403)
                and done == dict(labelled=3, in_doubt=1) and shot[:2] == b'\xff\xd8' and Review(td).answers == {1: 'flare', 2: '', 3: 'gate'})
    print('self-test', 'ok' if good else f'FAIL {rows} {done} {refused}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', nargs='?')
    ap.add_argument('--port', type=int, default=8790)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.folder:
        ap.error('the folder label.py wrote')
    s = serve(Review(pathlib.Path(a.folder).expanduser()), a.port)
    print(f'http://localhost:{a.port}')
    try:
        s.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
