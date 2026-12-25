#!/usr/bin/env python3
"""Watch every training in a browser: how far each is, whether it still learns, and what the judge said.

    training/monitor.py                                          # then open http://localhost:8791
    training/monitor.py --also homie.local:Arati/run/training    # and the runs of another machine, over ssh
    training/monitor.py --self-test

It only reads: `run.json` and `results.csv` of each run, and `scores.jsonl`. The curve is the watched split,
which looks like the training pictures; the table is the exam, pools no model has seen. Trust the table.
"""
import argparse
import csv
import json
import math
import pathlib
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from common import RUNS

STALE_S = 90
PAGE = """<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content="width=device-width"><title>Arati training</title><style>
:root{--ink:#e8e6e1;--dim:#9aa0a6;--line:#2a2e33;--go:#ff7a1a;--card:#16191c}
*{box-sizing:border-box}body{margin:0;background:#101214;color:var(--ink);font:15px/1.5 system-ui,sans-serif}
main{max-width:1240px;margin:auto;padding:28px 24px 60px}h1{font-size:22px;margin:0}h2{font-size:16px;margin:40px 0 6px}
p{color:var(--dim);margin:2px 0 14px;max-width:75ch}#runs{display:grid;grid-template-columns:repeat(auto-fill,minmax(340px,1fr));gap:14px;margin-top:20px}
.run{background:var(--card);border:1px solid var(--line);border-radius:6px;padding:14px 16px}.run h3{margin:0;font-size:16px;display:flex;justify-content:space-between;gap:10px}
.run h3 span{font-weight:400;color:var(--dim)}.run small{color:var(--dim);display:block;min-height:2.9em}
.bar{height:4px;background:var(--line);margin:12px 0 6px;border-radius:2px;overflow:hidden}.bar i{display:block;height:100%;background:var(--go)}
.bad{color:#ff6b6b!important}svg{width:100%;height:auto;display:block;margin-top:8px}.wide{overflow-x:auto}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;min-width:820px}th,td{text-align:right;padding:7px 10px;border-bottom:1px solid var(--line)}
th{color:var(--dim);font-weight:500}th:first-child,td:first-child{text-align:left}tr.best td{color:var(--go)}
</style><main><h1>Arati training</h1><p id=now>Reading</p><div id=runs></div>
<h2>The exam</h2><p>Real pools no model was trained on. Each cell is the average precision over the props that pool has (1 is perfect), then the false boxes in each picture. The best model is on top.</p>
<div class=wide><table id=exam></table></div></main><script>
const T=(tag,text,cls)=>{const e=document.createElement(tag);if(text!==undefined)e.textContent=text;if(cls)e.className=cls;return e};
const dur=s=>s>5400?(s/3600).toFixed(1)+' h':Math.max(1,Math.round(s/60))+' min';
function curve(c){const W=320,H=96,n='http://www.w3.org/2000/svg',s=document.createElementNS(n,'svg');s.setAttribute('viewBox',`0 0 ${W} ${H}`);
 const put=(t,a,txt)=>{const e=document.createElementNS(n,t);for(const k in a)e.setAttribute(k,a[k]);if(txt!==undefined)e.textContent=txt;s.append(e)};
 const x=k=>24+(W-70)*(c.length<2?0:k/(c.length-1)),y=v=>H-14-(H-24)*v;
 for(const v of[0,.5,1]){put('line',{x1:24,x2:W-46,y1:y(v),y2:y(v),stroke:'#2a2e33'});put('text',{x:18,y:y(v)+3,fill:'#9aa0a6','font-size':9,'text-anchor':'end'},v)}
 put('polyline',{points:c.map((v,k)=>x(k)+','+y(v)).join(' '),fill:'none',stroke:'#ff7a1a','stroke-width':2});const l=c.length-1;
 put('circle',{cx:x(l),cy:y(c[l]),r:3,fill:'#ff7a1a'});put('text',{x:x(l)+8,y:y(c[l])+4,fill:'#e8e6e1','font-size':12},c[l].toFixed(3));
 s.setAttribute('role','img');s.setAttribute('aria-label','AP50 on the watched split by epoch, now '+c[l].toFixed(3));return s}
async function tick(){let d;try{d=await(await fetch('all')).json()}catch(e){document.getElementById('now').textContent='The monitor has stopped answering.';return}
 const on=d.runs.filter(r=>r.is=='training').length;document.getElementById('now').textContent=on?`${on} training now, ${d.runs.length} runs in all.`:`Nothing is training. ${d.runs.length} runs.`;
 document.getElementById('runs').replaceChildren(...d.runs.map(r=>{const c=T('div',undefined,'run'),h=T('h3',r.name);h.append(T('span',r.is,/failed|stopped/.test(r.is)?'bad':''));
  const b=T('div',undefined,'bar'),i=T('i');i.style.width=100*r.done+'%';b.append(i);c.append(h,T('small',r.why_failed||r.why),b,
  T('small',`Round ${r.epoch||0} of ${r.epochs||'?'}`+(r.left_s?`, about ${dur(r.left_s)} left`:'')+(r.spent_s?`, ${dur(r.spent_s)} so far`:'')+` on ${r.host}`));if(r.curve.length)c.append(curve(r.curve));return c}));
 const t=document.getElementById('exam'),sets=d.sets,h=T('tr');for(const n of['Model','All',...sets,'Orange told','Colour'])h.append(T('th',n.replaceAll('_',' ')));
 const pc=v=>v==null?'--':Math.round(100*v)+' %';
 t.replaceChildren(h,...d.scores.map((m,k)=>{const r=T('tr',undefined,k?'':'best');r.append(T('td',m.name),T('td',`${m.ap.toFixed(3)}  ${m.false.toFixed(2)}`));
  for(const s of sets){const v=m.sets[s];r.append(T('td',v?`${v.ap==null?'':v.ap.toFixed(2)}  ${v.false.toFixed(2)}`:'--'))}r.append(T('td',pc(m.told)),T('td',pc(m.colour)));return r}))}
tick();setInterval(tick,3000)</script></html>"""


def one_run(folder, now) -> dict:
    r = json.loads((folder / 'run.json').read_text())
    curve = []
    if (folder / 'results.csv').exists():
        with open(folder / 'results.csv', newline='') as f:
            for row in csv.DictReader(f):
                v = float({k.strip(): x for k, x in row.items()}.get('metrics/mAP50(B)') or 'nan')
                curve.append(v if math.isfinite(v) else 0.0)
    is_ = r.get('state', '?')
    if is_ in ('training', 'starting') and now - r.get('at', 0) > STALE_S:
        is_ = 'stopped'                                # its process is gone, and could not say so
    done, spent = float(r.get('done') or 0.0), r.get('spent_s') or 0.0
    return dict(name=r.get('name', folder.name), why=r.get('why', ''), why_failed=r.get('why_failed', ''), host=r.get('host', '?'), is_=is_, done=done, curve=curve,
                epoch=r.get('epoch'), epochs=r.get('epochs'), spent_s=spent, at=r.get('at', 0),
                left_s=spent * (1 - done) / done if is_ == 'training' and done > 0.02 else None)


def everything(roots, now=None) -> dict:
    """What the page shows, from every folder of runs."""
    now = now or time.time()
    runs, last = [], {}
    for root in roots:
        for f in sorted((root / 'runs').glob('*/run.json')):
            try:
                r = one_run(f.parent, now)
                r['is'] = r.pop('is_')
                runs.append(r)
            except (ValueError, OSError):              # being written this moment
                continue
        if (root / 'scores.jsonl').exists():
            for line in (root / 'scores.jsonl').read_text().splitlines():
                s = json.loads(line)
                last[s['model']] = s                   # the newest score of each model
    # Only scores of the same exam can be ranked together: the newest one's.
    newest = max(last.values(), key=lambda s: s['at'], default=None)
    sets = list(newest['sets']) if newest else []
    scores = []
    for s in last.values():
        if list(s['sets']) != sets:
            continue
        cells, flares, told, named, right = {}, 0, 0.0, 0, 0.0
        for name, v in s['sets'].items():
            ap = [k['ap'] for k in v['kinds'].values() if k['truths']]
            cells[name] = dict(ap=sum(ap) / len(ap) if ap else None, false=sum(k['false'] for k in v['kinds'].values()))
            flares, told = flares + v.get('flares', 0), told + (v.get('told') or 0) * v.get('flares', 0)
            named, right = named + v['coloured'], right + (v['colour'] or 0) * v['coloured']
        path = pathlib.Path(s['model'])
        scores.append(dict(name=path.parents[1].name if path.name in ('best.pt', 'last.pt') else path.stem, ap=s['ap'], sets=cells, told=told / flares if flares else None,
                           colour=right / named if named else None, **{'false': s['false']}))
    runs.sort(key=lambda r: (r['is'] != 'training', -r['at']))
    return dict(runs=runs, sets=sets, scores=sorted(scores, key=lambda s: -s['ap']))


def follow(where, to) -> None:
    """Another machine's runs, copied small and often: no weights, no pictures."""
    host = ['distrobox-host-exec'] if shutil.which('distrobox-host-exec') else []      # the keys are the host's
    while True:
        subprocess.run([*host, 'rsync', '-a', '-m', '--include', '*/', '--include', 'run.json', '--include', 'results.csv', '--include', 'scores.jsonl', '--exclude', '*',
                        '-e', 'ssh -o BatchMode=yes', f'{where}/', f'{to}/'], capture_output=True)
        time.sleep(8)


def serve(roots, port) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            body, kind, code = {'/': (PAGE.encode(), 'text/html; charset=utf-8', 200)}.get(self.path) or (
                (json.dumps(everything(roots)).encode(), 'application/json', 200) if self.path == '/all' else (b'nothing here', 'text/plain', 404))
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass
    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def self_test() -> int:
    """A run halfway, one whose process died, and two scores of which one is of an older exam."""
    kinds = dict(gate=dict(truths=3, ap=0.8, found=1, false=0.1), drum=dict(truths=0, ap=float('nan'), found=None, false=0.2))
    with tempfile.TemporaryDirectory() as td:
        td = pathlib.Path(td)
        for name, at, done in (('a', 1000, 0.5), ('b', 100, 0.1)):
            (td / 'runs' / name).mkdir(parents=True)
            (td / 'runs' / name / 'run.json').write_text(json.dumps(dict(name=name, state='training', at=at, done=done, spent_s=60, host='x')))
        (td / 'runs/a/results.csv').write_text('epoch, metrics/mAP50(B)\n1, 0.4\n2, 0.6\n')
        s = dict(size=640, ap=0.8, sets=dict(new=dict(kinds=kinds, colour=0.5, coloured=4, told=0.9, flares=10)), **{'false': 0.3})
        (td / 'scores.jsonl').write_text('\n'.join(json.dumps(x) for x in (
            dict(s, model='runs/a/weights/best.pt', at='2'), dict(s, model='old.onnx', at='1', sets=dict(old=s['sets']['new'])))))
        got = everything([td], now=1010)
        good = ([(r['name'], r['is'], r['left_s'], r['curve']) for r in got['runs']] == [('a', 'training', 60.0, [0.4, 0.6]), ('b', 'stopped', None, [])]
                and [x['name'] for x in got['scores']] == ['a'] and abs(got['scores'][0]['sets']['new']['false'] - 0.3) < 1e-9
                and got['scores'][0]['sets']['new']['ap'] == 0.8 and got['scores'][0]['told'] == 0.9)
    print('self-test', 'ok' if good else f'FAIL {got}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=8791)
    ap.add_argument('--also', action='append', default=[], metavar='HOST:FOLDER', help="another machine's training folder")
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    roots = [RUNS]
    for where in a.also:
        to = RUNS / 'elsewhere' / where.split(':')[0]
        to.mkdir(parents=True, exist_ok=True)
        roots.append(to)
        threading.Thread(target=follow, args=(where.rstrip('/'), to), daemon=True).start()
    s = serve(roots, a.port)
    print(f'http://localhost:{a.port}', flush=True)
    try:
        s.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
