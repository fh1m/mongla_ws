/* Every figure and instrument on the site. One file for all the rooms: each block looks for
   its own element and does nothing on a page that does not have it. */
(function(){
  /* The site was one long page until 2026-12-23, and links to its sections are out in the
     world (index.html#body). A fragment this page does not hold is looked up in the rooms. */
  function follow(){
    var id = decodeURIComponent(location.hash.slice(1));
    if (!id || document.getElementById(id)) return;
    (window.ARATI_ROOMS || []).forEach(function(r){
      if (r.chapters.some(function(c){ return c.id === id; })) location.replace(r.url + '#' + r.chapters.filter(function(c){ return c.id === id; })[0].id);
    });
  }
  follow(); addEventListener('hashchange', follow);
})();
(function(){
  /* Film grain, re-seeded per visit. The CSS carries a static tile so the
     surface exists with JS off; this swaps in one with a random seed and a
     slightly different frequency, so no two visits carry the same grain. */
  var g = document.getElementById('grain');
  if (g) {
    var seed = Math.floor(Math.random() * 9973);
    var freq = (0.74 + Math.random() * 0.16).toFixed(3);
    g.style.backgroundImage = 'url("data:image/svg+xml,' + encodeURIComponent(
      "<svg xmlns='http://www.w3.org/2000/svg' width='220' height='220'>" +
      "<filter id='n'><feTurbulence type='fractalNoise' baseFrequency='" + freq +
      "' numOctaves='3' stitchTiles='stitch' seed='" + seed + "'/></filter>" +
      "<rect width='220' height='220' filter='url(#n)'/></svg>") + '")';
  }
  /* Ratio bars draw to their true length once they are on screen. */
  var pairs = document.querySelectorAll('.pair');
  if ('IntersectionObserver' in window) {
    var io = new IntersectionObserver(function(es){
      es.forEach(function(e){ if (e.isIntersecting){ e.target.classList.add('in'); io.unobserve(e.target); } });
    }, {threshold: 0.4});
    pairs.forEach(function(p){ io.observe(p); });
  } else { pairs.forEach(function(p){ p.classList.add('in'); }); }
})();
(function(){
  /* Number ticker (magicui / transitions.dev), ported: each reading counts up
     to its measured value once, when it first comes into view. Only the first
     text node animates, so a unit in a child element is left alone, and the
     final text is restored exactly, so the page never shows a rounded number
     that is not the real one. Reduced motion: no animation at all. */
  if (matchMedia('(prefers-reduced-motion: reduce)').matches) return;
  if (!('IntersectionObserver' in window)) return;
  var cells = [].slice.call(document.querySelectorAll('.bento b'));
  function run(b){
    var node = b.firstChild; if (!node || node.nodeType !== 3) return;
    var text = node.nodeValue, m = text.match(/^(\s*)([0-9][0-9\s\u202f]*[0-9]|[0-9])(\.[0-9]+)?(.*)$/);
    if (!m) return;
    var digits = (m[2] + (m[3] || '')).replace(/[\s\u202f]/g, '');
    var target = parseFloat(digits), dec = m[3] ? m[3].length - 1 : 0;
    var grouped = /[\s\u202f]/.test(m[2]), t0 = null, DUR = 900;
    function fmt(v){
      var str = v.toFixed(dec);
      if (grouped){ var p = str.split('.'); p[0] = p[0].replace(/\B(?=(\d{3})+(?!\d))/g, '\u202f'); str = p.join('.'); }
      return m[1] + str + m[4];
    }
    function step(ts){
      if (t0 === null) t0 = ts;
      var k = Math.min((ts - t0) / DUR, 1), e = 1 - Math.pow(2, -10 * k);
      node.nodeValue = k < 1 ? fmt(target * e) : text;
      if (k < 1) requestAnimationFrame(step);
    }
    requestAnimationFrame(step);
  }
  var io = new IntersectionObserver(function(es){
    es.forEach(function(e){ if (e.isIntersecting){ run(e.target); io.unobserve(e.target); } });
  }, {threshold: 0.6});
  cells.forEach(function(b){ io.observe(b); });
})();
(function(){
  /* daisyUI's Diff, ported: a range input drives one CSS variable that clips
     the top image. A native input rather than the CSS resize handle, because a
     resize grip is invisible on a phone and a range thumb is not. */
  document.querySelectorAll('.diff').forEach(function(d){
    var r = d.querySelector('.diff__range');
    r.addEventListener('input', function(){ d.style.setProperty('--pos', r.value + '%'); });
  });
})();
(function(){
  /* ── the flow lab: a camera pointed at the floor ──────────────────
     Ground-truth geometry, no fudge: pixels/second = v * f / h, with the
     downward camera's MEASURED focal length (513.94 px at 640 wide, taken at
     0.72 m on the bench rig). The floor is drawn as scattered features that
     move at exactly that rate, so the animation IS the equation. */
  var cv = document.getElementById('flow-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), F = 513.94, CAMW = 640;
  var el = {v: document.getElementById('flow-speed'), h: document.getElementById('flow-h'),
            herr: document.getElementById('flow-herr')};
  var out = {v: document.getElementById('flow-speed-o'), h: document.getElementById('flow-h-o'),
             herr: document.getElementById('flow-herr-o'), px: document.getElementById('flow-px'),
             fov: document.getElementById('flow-fov'), speed: document.getElementById('flow-v'),
             err: document.getElementById('flow-err')};
  var reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  var feats = [], N = 90, seed = 7;
  function rnd(){ seed = (seed * 1103515245 + 12345) & 0x7fffffff; return seed / 0x7fffffff; }
  for (var i = 0; i < N; i++) feats.push({x: rnd(), y: rnd(), r: 1 + rnd() * 2.4});

  var state = {pxs: 0, scale: 1}, off = 0, last = null;

  function compute(){
    var v = +el.v.value, h = +el.h.value, herr = +el.herr.value / 100;
    var pxs = v * F / h;                       /* what the camera actually sees */
    var hAssumed = h * (1 + herr);             /* what we think the height is  */
    var vReported = pxs * hAssumed / F;        /* so this is what we report    */
    var ground = CAMW * h / F;                 /* metres of floor across frame */
    out.v.textContent = v.toFixed(2) + ' m/s';
    out.h.textContent = h.toFixed(2) + ' m';
    out.herr.textContent = (herr > 0 ? '+' : '') + (herr * 100).toFixed(0) + ' %';
    out.px.textContent = pxs.toFixed(0) + ' px/s';
    out.fov.textContent = (ground * 100).toFixed(0) + ' cm across';
    out.speed.textContent = vReported.toFixed(2) + ' m/s';
    var e = v > 0 ? (vReported - v) / v * 100 : 0;
    out.err.textContent = Math.abs(e) < 0.5 ? 'none' :
      (e > 0 ? '+' : '') + e.toFixed(0) + ' %  (' + (vReported - v).toFixed(2) + ' m/s)';
    state.pxs = pxs;
    state.scale = cv.width / CAMW;             /* canvas is a scaled camera frame */
  }

  function frame(ts){
    if (last === null) last = ts;
    var dt = Math.min((ts - last) / 1000, 0.05); last = ts;
    if (!reduce) off += state.pxs * state.scale * dt;
    var W = cv.width, H = cv.height;
    var css = getComputedStyle(document.documentElement);
    var sunk = css.getPropertyValue('--s-sunk').trim() || '#04060b';
    var ink3 = css.getPropertyValue('--ink-3').trim() || '#7b8598';
    var sea  = css.getPropertyValue('--sea-lit').trim() || '#5a8dff';
    var sig  = css.getPropertyValue('--cad-red').trim() || '#ff0000';
    ctx.fillStyle = sunk; ctx.fillRect(0, 0, W, H);
    ctx.fillStyle = sea; ctx.globalAlpha = .55;
    for (var i = 0; i < feats.length; i++){                  /* the floor, sliding */
      var f = feats[i];
      var y = (f.y * H + off) % (H + 40) - 20;
      ctx.beginPath(); ctx.arc(f.x * W, y, f.r * state.scale * 1.6, 0, 6.2832); ctx.fill();
    }
    ctx.globalAlpha = 1;
    ctx.strokeStyle = ink3; ctx.globalAlpha = .5; ctx.lineWidth = 1;   /* frame centre */
    ctx.beginPath(); ctx.moveTo(W / 2, 0); ctx.lineTo(W / 2, H);
    ctx.moveTo(0, H / 2); ctx.lineTo(W, H / 2); ctx.stroke(); ctx.globalAlpha = 1;
    /* one tracked feature, with the vector the tracker would report */
    var tx = W * 0.5, ty = H * 0.34;
    var vecLen = Math.min(state.pxs * state.scale * 0.35, H * 0.5);
    ctx.strokeStyle = sig; ctx.lineWidth = 2; ctx.beginPath();
    ctx.moveTo(tx, ty); ctx.lineTo(tx, ty + vecLen); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(tx - 5, ty + vecLen - 8); ctx.lineTo(tx, ty + vecLen);
    ctx.lineTo(tx + 5, ty + vecLen - 8); ctx.stroke();
    ctx.fillStyle = sig; ctx.font = '12px ui-monospace, monospace';
    ctx.fillText(state.pxs.toFixed(0) + ' px/s', tx + 10, ty + vecLen / 2);
    ctx.strokeStyle = sig; ctx.lineWidth = 1.5;
    ctx.strokeRect(tx - 16, ty - 14, 32, 28);
    requestAnimationFrame(frame);
  }
  ['v','h','herr'].forEach(function(k){ el[k].addEventListener('input', compute); });
  [].forEach.call(document.querySelectorAll('[data-flow]'), function(b){
    b.addEventListener('click', function(){
      var p = b.dataset.flow.split(',');
      el.v.value = p[0]; el.h.value = p[1]; el.herr.value = p[2];
      compute();
    });
  });
  compute();
  requestAnimationFrame(frame);
})();
(function(){
  /* ── the PID lab ──────────────────────────────────────────────────
     A toy single-axis hull: J*theta'' = Ku*u - b*theta' + current. The
     controller runs at the chosen rate on the PREVIOUS sample (one tick of
     delay, which is what makes loop rate matter at all), holds its output
     between ticks, and saturates at +-1 like a real thruster command. The
     physics integrate at 1 kHz whatever the loop rate, so that knob changes
     the CONTROLLER and not the world -- which is the point being made. */
  var cv = document.getElementById('pid-plot');
  if (cv) (function(){
  var ctx = cv.getContext('2d');
  var RATES = [10, 20, 50, 100, 500];
  var el = {kp: document.getElementById('pid-kp'), ki: document.getElementById('pid-ki'),
            kd: document.getElementById('pid-kd'), dist: document.getElementById('pid-dist'),
            rate: document.getElementById('pid-rate')};
  var out = {kp: document.getElementById('pid-kp-o'), ki: document.getElementById('pid-ki-o'),
             kd: document.getElementById('pid-kd-o'), dist: document.getElementById('pid-dist-o'),
             rate: document.getElementById('pid-rate-o'), os: document.getElementById('pid-os'),
             ts: document.getElementById('pid-ts'), ss: document.getElementById('pid-ss'),
             sat: document.getElementById('pid-sat')};
  var SP = 30, T = 9, DT = 0.0005, J = 1, Ku = 900, B = 4, GUST_T = 4;

  function simulate(kp, ki, kd, gust, rate){
    var th = 0, w = 0, u = 0, integ = 0, prev = null, meas = 0, next = 0;
    var per = 1 / rate, pts = [], peak = -1e9, satTicks = 0, ticks = 0;
    var firstTickEnd = null, drift = 0;
    for (var t = 0; t <= T; t += DT){
      if (t >= next - 1e-9){
        var e = (SP - meas) / SP;
        integ = Math.max(-3, Math.min(3, integ + e * per));
        var de = prev === null ? 0 : (e - prev) / per;
        prev = e;
        var raw = kp * e + ki * integ + kd * de;
        u = Math.max(-1, Math.min(1, raw));
        if (Math.abs(raw) > 1) satTicks++;
        ticks++;
        meas = th;                 /* it decides on the sample it already had */
        next += per;
        /* the first tick that begins after the gust is the first chance the
           controller has to know about it at all */
        if (firstTickEnd === null && t >= GUST_T) firstTickEnd = t + per;
      }
      var d = (t >= GUST_T ? gust : 0);
      w += ((Ku * u - B * w - d) / J) * DT;
      th += w * DT;
      if (t > 0.02 && t < GUST_T) peak = Math.max(peak, th);
      if (firstTickEnd !== null && t <= firstTickEnd) drift = Math.max(drift, Math.abs(th - SP));
      pts.push(th);
    }
    /* settled: the last time it was still outside the 2 % band BEFORE the gust.
       left over: where it actually sits at the end, i.e. AFTER the current has
       been pushing for three seconds -- which is the whole point of the I term
       and was measured in the wrong window on the first attempt. */
    var settle = null, band = SP * 0.02, gustIdx = Math.floor(GUST_T / DT);
    for (var i = gustIdx - 1; i >= 0; i--){
      if (Math.abs(pts[i] - SP) > band){ settle = (i + 1) * DT; break; }
    }
    var tail = 0, n = 0;
    for (var j = pts.length - 1; j >= pts.length - Math.floor(0.5 / DT); j--){ tail += pts[j]; n++; }
    return {pts: pts, overshoot: Math.max(0, (peak - SP) / SP * 100), settle: settle,
            left: SP - tail / n, drift: drift, per: per,
            sat: ticks ? satTicks / ticks * 100 : 0};
  }

  function draw(r){
    var W = cv.width, H = cv.height, x0 = 54, x1 = W - 16, y0 = 18, y1 = H - 30;
    var maxY = Math.max(46, SP * 1.55);
    var X = function(t){ return x0 + (t / T) * (x1 - x0); };
    var Y = function(v){ return y1 - (v / maxY) * (y1 - y0); };
    var css = getComputedStyle(document.documentElement);
    var ink3 = css.getPropertyValue('--ink-3').trim() || '#7b8598';
    var rule = css.getPropertyValue('--rule-lit').trim() || '#2b3448';
    var sig = css.getPropertyValue('--cad-red').trim() || '#ff0000';
    var sea = css.getPropertyValue('--sea-lit').trim() || '#5a8dff';
    ctx.clearRect(0, 0, W, H);
    ctx.font = '11px ui-monospace, monospace';
    ctx.lineWidth = 1;
    for (var v = 0; v <= maxY; v += 10){
      ctx.strokeStyle = rule; ctx.globalAlpha = .45; ctx.beginPath();
      ctx.moveTo(x0, Math.round(Y(v)) + .5); ctx.lineTo(x1, Math.round(Y(v)) + .5); ctx.stroke();
      ctx.globalAlpha = 1; ctx.fillStyle = ink3; ctx.fillText(v + '\u00b0', 8, Y(v) + 4);
    }
    for (var k = 0; k <= T; k++){
      ctx.strokeStyle = rule; ctx.globalAlpha = .3; ctx.beginPath();
      ctx.moveTo(Math.round(X(k)) + .5, y0); ctx.lineTo(Math.round(X(k)) + .5, y1); ctx.stroke();
      ctx.globalAlpha = 1; ctx.fillStyle = ink3; ctx.fillText(k + 's', X(k) - 6, H - 10);
    }
    ctx.setLineDash([5, 5]); ctx.strokeStyle = sea; ctx.beginPath();
    ctx.moveTo(x0, Y(SP)); ctx.lineTo(x1, Y(SP)); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = sea; ctx.fillText('asked for 30\u00b0', x1 - 100, Y(SP) - 8);
    var gx = Math.round(X(GUST_T)) + .5;                       /* when the gust hits */
    ctx.strokeStyle = ink3; ctx.globalAlpha = .8; ctx.setLineDash([2, 4]);
    ctx.beginPath(); ctx.moveTo(gx, y0); ctx.lineTo(gx, y1); ctx.stroke();
    ctx.setLineDash([]); ctx.globalAlpha = 1;
    ctx.fillStyle = ink3; ctx.fillText('a current starts pushing', gx + 6, y0 + 12);
    ctx.strokeStyle = sig; ctx.lineWidth = 2; ctx.beginPath();
    for (var i = 0; i < r.pts.length; i += 2){
      var px = X(i * DT), py = Y(r.pts[i]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
  }

  function run(){
    var kp = +el.kp.value, ki = +el.ki.value, kd = +el.kd.value;
    var gust = +el.dist.value * 12, rate = RATES[+el.rate.value];
    out.kp.textContent = kp.toFixed(2); out.ki.textContent = ki.toFixed(2);
    out.kd.textContent = kd.toFixed(2); out.dist.textContent = el.dist.value;
    out.rate.textContent = rate + ' Hz';
    var r = simulate(kp, ki, kd, gust, rate);
    out.os.textContent = r.overshoot.toFixed(0) + ' %';
    out.ts.textContent = r.settle === null ? 'at once'
                       : (r.settle >= GUST_T - DT ? 'never' : r.settle.toFixed(2) + ' s');
    out.ss.textContent = Math.abs(r.left) < 0.06 ? 'nothing' : r.left.toFixed(1) + '\u00b0';
    out.sat.textContent = gust === 0 ? '\u2014'
      : (r.per * 1000).toFixed(r.per < 0.01 ? 1 : 0) + ' ms \u00b7 ' + r.drift.toFixed(2) + '\u00b0';
    draw(r);
  }
  ['kp','ki','kd','dist','rate'].forEach(function(k){ el[k].addEventListener('input', run); });
  [].forEach.call(document.querySelectorAll('[data-pid]'), function(b){
    b.addEventListener('click', function(){
      var v = b.dataset.pid.split(',');
      el.kp.value = v[0]; el.ki.value = v[1]; el.kd.value = v[2];
      el.dist.value = v.length > 3 ? v[3] : 0;
      el.rate.value = v.length > 4 ? v[4] : 4;
      run();
    });
  });
  run();
  })();
})();
(function(){
  /* Photon to thrust. The spine is lit to the fraction of the list the reader
     has scrolled through; the rail's readout shows the stop nearest the middle
     of the screen. One rAF-throttled scroll handler, nothing else. */
  var j = document.querySelector('.journey'); if (!j) return;
  var stops = [].slice.call(j.querySelectorAll('.stop'));
  var lit = j.querySelector('.spine__lit');
  var n = document.getElementById('j-n'), num = document.getElementById('j-num'),
      unit = document.getElementById('j-unit'), lab = document.getElementById('j-lab');
  var current = -1, queued = false;
  function show(i){
    if (i === current) return; current = i;
    stops.forEach(function(s, k){ s.classList.toggle('on', k === i); });
    var d = stops[i].dataset;
    n.textContent = stops[i].querySelector('.silk').textContent;
    num.textContent = d.num; unit.textContent = d.unit; lab.textContent = d.label;
  }
  function update(){
    queued = false;
    var r = j.getBoundingClientRect(), mid = innerHeight / 2;
    var f = Math.min(Math.max((mid - r.top) / r.height, 0), 1);
    lit.style.strokeDashoffset = String(1 - f);
    var best = 0, bestD = Infinity;
    stops.forEach(function(s, k){
      var b = s.getBoundingClientRect(), d = Math.abs(b.top + b.height / 2 - mid);
      if (d < bestD) { bestD = d; best = k; }
    });
    show(best);
  }
  addEventListener('scroll', function(){ if (!queued){ queued = true; requestAnimationFrame(update); } }, {passive:true});
  addEventListener('resize', update);
  update();
})();
(function(){
  /* The lamp. Arati swims over the chart toward the pointer, and the chart is lit only
     where its lamp falls: the job of the vehicle, drawn. Left alone it patrols. It turns
     like a hull does, with a limited yaw rate, and its track is the dashed red of a chart. */
  var cv = document.getElementById('lamp'); if (!cv) return;
  var hero = document.getElementById('surface'), ctx = cv.getContext('2d');
  var still = matchMedia('(prefers-reduced-motion: reduce)').matches;
  var W = 0, H = 0, lit = null, want = null, seen = -1e9, track = [], bubbles = [], raf = 0, last = 0;
  var p = { x: 0, y: 0, a: -0.5, v: 0 }, chart = new Image();
  function size(){
    var d = Math.min(2, devicePixelRatio || 1); W = hero.clientWidth; H = hero.clientHeight;
    cv.width = W * d; cv.height = H * d; ctx.setTransform(d, 0, 0, d, 0, 0);
    if (!p.x){ p.x = W * (W > 900 ? .72 : .7); p.y = H * (W > 900 ? .42 : .16); }
    if (!chart.naturalWidth) return;
    lit = document.createElement('canvas'); lit.width = W; lit.height = H;
    var k = Math.max(W / 2560, H / 1100), c = lit.getContext('2d');
    c.drawImage(chart, W - 2560 * k, (H - 1100 * k) / 2, 2560 * k, 1100 * k);
    c.globalCompositeOperation = 'source-in'; c.fillStyle = '#ffe3b8'; c.fillRect(0, 0, W, H);
  }
  function goal(t){
    if (want && t - seen < 2600) return want;
    var s = t / 1000;                                   // the patrol keeps to open water
    return W > 900 ? { x: W * (.73 + .19 * Math.sin(s * .23)), y: H * (.40 + .22 * Math.sin(s * .37 + 1)) }
                   : { x: W * (.62 + .28 * Math.sin(s * .3)), y: H * (.13 + .05 * Math.sin(s * .47)) };
  }
  function step(t, dt){
    var g = goal(t), dx = g.x - p.x, dy = g.y - p.y, far = Math.hypot(dx, dy);
    var turn = Math.atan2(Math.sin(Math.atan2(dy, dx) - p.a), Math.cos(Math.atan2(dy, dx) - p.a));
    p.a += Math.max(-1.7 * dt, Math.min(1.7 * dt, turn * 2.4 * dt));
    var speed = far < 70 ? 6 : Math.min(150, far * .55) * Math.max(.25, Math.cos(turn));
    p.v += (speed - p.v) * Math.min(1, 1.6 * dt);
    p.x += Math.cos(p.a) * p.v * dt; p.y += Math.sin(p.a) * p.v * dt;
    var l = track[track.length - 1];
    if (!l || Math.hypot(l.x - p.x, l.y - p.y) > 13) track.push({ x: p.x, y: p.y });
    if (track.length > 46) track.shift();
    if (Math.random() < p.v * dt * .05) bubbles.push({ x: p.x - Math.cos(p.a) * 30, y: p.y - Math.sin(p.a) * 30, r: 1 + Math.random() * 2, life: 1 });
    bubbles.forEach(function(b){ b.y -= 22 * dt; b.life -= .6 * dt; }); bubbles = bubbles.filter(function(b){ return b.life > 0; });
  }
  function draw(){
    ctx.clearRect(0, 0, W, H);
    var R = W > 900 ? Math.min(460, W * .3) : 190, half = .42, nx = p.x + Math.cos(p.a) * 26, ny = p.y + Math.sin(p.a) * 26;
    ctx.save(); ctx.beginPath(); ctx.moveTo(nx, ny); ctx.arc(nx, ny, R, p.a - half, p.a + half); ctx.closePath(); ctx.clip();
    var g = ctx.createRadialGradient(nx, ny, 4, nx, ny, R);
    g.addColorStop(0, 'rgba(255,214,150,.34)'); g.addColorStop(.45, 'rgba(255,196,120,.12)'); g.addColorStop(1, 'rgba(255,190,110,0)');
    ctx.fillStyle = g; ctx.fillRect(nx - R, ny - R, 2 * R, 2 * R);
    if (lit){ ctx.globalAlpha = .85; ctx.drawImage(lit, 0, 0); }
    ctx.restore();
    ctx.lineWidth = 2; ctx.lineCap = 'round';
    for (var i = 2; i < track.length; i += 2){
      ctx.strokeStyle = 'rgba(255,42,20,' + (i / track.length * .8).toFixed(3) + ')';
      ctx.beginPath(); ctx.moveTo(track[i - 1].x, track[i - 1].y); ctx.lineTo(track[i].x, track[i].y); ctx.stroke();
    }
    bubbles.forEach(function(b){ ctx.strokeStyle = 'rgba(160,190,240,' + (b.life * .5).toFixed(3) + ')'; ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(b.x, b.y, b.r, 0, 6.3); ctx.stroke(); });
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(p.a); if (W < 900) ctx.scale(.72, .72);
    ctx.fillStyle = '#b9c2d2'; [[-17, -13], [9, -13], [-17, 8], [9, 8]].forEach(function(q){ ctx.fillRect(q[0], q[1], 9, 5); });
    ctx.fillStyle = '#f3f6fb'; ctx.beginPath(); ctx.moveTo(-20, -9); ctx.arc(20, 0, 9, -Math.PI / 2, Math.PI / 2); ctx.arc(-20, 0, 9, Math.PI / 2, Math.PI * 1.5); ctx.fill();
    ctx.fillStyle = '#ff0000'; ctx.beginPath(); ctx.arc(19, 0, 3, 0, 6.3); ctx.fill(); ctx.restore();
  }
  function loop(t){
    var dt = Math.min(.05, Math.max(0, (t - last) / 1000)); last = t; step(t, dt); draw(); raf = requestAnimationFrame(loop);
  }
  chart.onload = function(){ size(); draw(); }; chart.src = 'assets/chart-page.svg';
  size(); draw(); addEventListener('resize', function(){ size(); draw(); });
  if (still) return;
  hero.addEventListener('pointermove', function(e){
    if (e.pointerType === 'touch') return;
    var r = hero.getBoundingClientRect(); want = { x: e.clientX - r.left, y: e.clientY - r.top }; seen = performance.now();
  });
  new IntersectionObserver(function(es){                // nobody watching: nothing drawn
    cancelAnimationFrame(raf); if (es[0].isIntersecting){ last = performance.now(); raf = requestAnimationFrame(loop); }
  }).observe(hero);
})();
(function(){
  /* The tether. The vehicle hangs in the margin on its cable and pays it out as you go down
     the page: red is cable let out, the knots are chapters. It takes only the margin, never
     the page: a knot can be pressed, the hull can be pulled. On a phone it is the thread
     under the top bar. */
  var secs = [].slice.call(document.querySelectorAll('section[data-chapter]'));
  var bar = document.getElementById('topbar'), box = document.getElementById('tether');
  var still = matchMedia('(prefers-reduced-motion: reduce)').matches;
  var y0 = scrollY, down = 0;
  function frac(){ return Math.min(1, Math.max(0, scrollY / Math.max(1, document.body.scrollHeight - innerHeight))); }
  function top(){
    if (!bar) return;
    bar.style.setProperty('--dive', frac().toFixed(4)); bar.style.setProperty('--tape', (-scrollY * .12).toFixed(1) + 'px');
    down = scrollY > y0 ? down + scrollY - y0 : Math.min(0, down) + scrollY - y0; y0 = scrollY;
    if (down > 60 && scrollY > 300 && !bar.contains(document.activeElement)) bar.classList.add('topbar--under');
    if (down < -30 || scrollY < 120) bar.classList.remove('topbar--under');
  }
  addEventListener('scroll', top, { passive: true }); top();
  if (bar) bar.addEventListener('focusin', function(){ bar.classList.remove('topbar--under'); });
  if (!box || secs.length < 2) return;
  box.hidden = false;
  var cv = document.getElementById('tether-line'), ctx = cv.getContext('2d'), marks = document.getElementById('tether-marks');
  var out = document.getElementById('tether-m'), W, H, at = [], sway = 0, vel = 0, was = scrollY, shown = frac(), drag = false;
  secs.forEach(function(s){
    var li = document.createElement('li'), a = document.createElement('a'), t = document.createElement('span');
    a.href = '#' + s.id; t.textContent = s.dataset.chapter; a.appendChild(t); li.appendChild(a); marks.appendChild(li);
  });
  function lay(){
    var d = Math.min(2, devicePixelRatio || 1); W = box.clientWidth; H = box.clientHeight;
    cv.width = W * d; cv.height = H * d; ctx.setTransform(d, 0, 0, d, 0, 0);
    var end = Math.max(1, document.body.scrollHeight - innerHeight);
    at = secs.map(function(s){ return Math.min(1, (s.getBoundingClientRect().top + scrollY - 54) / end); });
    at.forEach(function(f, i){ marks.children[i].style.top = (24 + f * (H - 70)) + 'px'; });
  }
  function draw(){
    if (!W) return;
    var f = frac(); shown += (f - shown) * (still ? 1 : .16);
    vel += ((scrollY - was) * .05 - sway * .05) ; vel *= .9; sway = still ? 0 : Math.max(-11, Math.min(11, sway + vel)); was = scrollY;
    var x = W / 2, y = 24 + shown * (H - 70);
    ctx.clearRect(0, 0, W, H);
    ctx.strokeStyle = 'rgba(120,140,180,.32)'; ctx.lineWidth = 1; ctx.setLineDash([1, 6]); ctx.beginPath(); ctx.moveTo(x, y + 22); ctx.lineTo(x, H - 46); ctx.stroke(); ctx.setLineDash([]);
    ctx.strokeStyle = '#ff2a14'; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(x, 0); ctx.quadraticCurveTo(x - sway * 1.6, y * .55, x, y - 14); ctx.stroke();
    var now = 0;
    at.forEach(function(a, i){ if (f + .012 >= a) now = i; var q = 24 + a * (H - 70); if (Math.abs(q - y) < 20) return;
      ctx.fillStyle = f >= a ? '#ff2a14' : 'rgba(150,170,210,.75)'; ctx.beginPath(); ctx.arc(x, q, 2.4, 0, 6.3); ctx.fill(); });
    ctx.save(); ctx.translate(x, y); ctx.rotate(sway * .035);
    ctx.fillStyle = '#b9c2d2'; ctx.fillRect(-9, -8, 18, 4); ctx.fillRect(-9, 4, 18, 4);
    ctx.fillStyle = '#f3f6fb'; ctx.beginPath(); ctx.arc(0, -9, 6, Math.PI, 0); ctx.arc(0, 9, 6, 0, Math.PI); ctx.fill();
    ctx.fillStyle = '#ff0000'; ctx.beginPath(); ctx.arc(0, 9, 2, 0, 6.3); ctx.fill();
    ctx.restore();
    out.value = Math.round(f * 100); out.style.top = (y + 22) + 'px';
    [].forEach.call(marks.children, function(m, i){ m.classList.toggle('on', i === now); });
  }
  function loop(){ draw(); requestAnimationFrame(loop); }
  function pull(e){ var r = box.getBoundingClientRect();
    scrollTo({ top: Math.min(1, Math.max(0, (e.clientY - r.top - 24) / (H - 70))) * (document.body.scrollHeight - innerHeight), behavior: 'instant' }); }
  cv.addEventListener('pointerdown', function(e){ drag = true; cv.setPointerCapture(e.pointerId); pull(e); e.preventDefault(); });
  cv.addEventListener('pointermove', function(e){ if (drag) pull(e); });
  ['pointerup', 'pointercancel'].forEach(function(n){ cv.addEventListener(n, function(){ drag = false; }); });
  addEventListener('resize', lay); addEventListener('load', lay); new ResizeObserver(lay).observe(document.body); lay();
  if (still){ draw(); addEventListener('scroll', draw, { passive: true }); } else requestAnimationFrame(loop);
})();
(function(){
  /* The pointer is a sonar contact: a ring that trails it, opens over anything that can be
     pressed, and pings when it is. The system's own arrow stays, so nothing is harder to
     hit. Panels catch the light where the pointer passes. */
  if (matchMedia('(pointer: coarse)').matches || matchMedia('(prefers-reduced-motion: reduce)').matches) return;
  var ring = document.createElement('div'); ring.className = 'contact'; ring.setAttribute('aria-hidden', 'true'); document.body.appendChild(ring);
  var x = 0, y = 0, rx = 0, ry = 0, on = false, raf = 0;
  function go(){
    rx += (x - rx) * .2; ry += (y - ry) * .2; ring.style.transform = 'translate(' + rx.toFixed(1) + 'px,' + ry.toFixed(1) + 'px)';
    raf = Math.abs(x - rx) + Math.abs(y - ry) > .2 ? requestAnimationFrame(go) : 0;
  }
  addEventListener('pointermove', function(e){
    if (e.pointerType !== 'mouse') return;
    x = e.clientX; y = e.clientY; if (!on){ on = true; rx = x; ry = y; ring.classList.add('is-on'); }
    ring.classList.toggle('is-over', !!e.target.closest('a,button,input,select,summary,[role=tab],canvas[tabindex],label'));
    var card = e.target.closest('.trio a,.rooms a,.bento > *,.gauges > div,.beat,.go');
    if (card){ var r = card.getBoundingClientRect(); card.style.setProperty('--lx', x - r.left + 'px'); card.style.setProperty('--ly', y - r.top + 'px'); }
    if (!raf) raf = requestAnimationFrame(go);
  }, { passive: true });
  document.documentElement.addEventListener('pointerleave', function(){ on = false; ring.classList.remove('is-on'); });
  addEventListener('pointerdown', function(){
    var ping = document.createElement('i'); ping.className = 'contact__ping'; ping.style.left = x + 'px'; ping.style.top = y + 'px';
    ping.addEventListener('animationend', function(){ ping.remove(); }); document.body.appendChild(ping);
  }, { passive: true });
})();
(function(){
  /* Reveal on scroll, and the lazy boot of the hull viewer. */
  if ('IntersectionObserver' in window) {

    var rise = new IntersectionObserver(function(es){
      es.forEach(function(e){
        if (e.isIntersecting) { e.target.classList.add('in'); rise.unobserve(e.target); }
      });
    }, { rootMargin: '0px 0px -12% 0px' });
    [].forEach.call(document.querySelectorAll('section > .wrap > *'), function(el, i){
      el.classList.add('rise');
      el.style.transitionDelay = (Math.min(i, 6) * 45) + 'ms';
      rise.observe(el);
    });
  }

  /* The hull is the CAD at full tessellation, 4.7 MB over the wire: never a landing-page cost.
     It loads when its section is near, and says how much has arrived. */
  var bay = document.getElementById('hull'), started = false;
  if (!bay) return;
  function boot(){
    if (started || !window.AratiHull) return;
    started = true;
    var tri = document.getElementById('hud-tri');
    AratiHull(bay, 'assets/cad/hull.arti', { progress: function(got, total){
      tri.innerHTML = 'loading <i>' + (got / 1048576).toFixed(1) +
        (total ? ' / ' + (total / 1048576).toFixed(1) : '') + ' MB</i>';
    } }).then(function(h){
      document.getElementById('hud-tri').innerHTML =
        'tris <i>' + h.triangles.toLocaleString() + '</i> · parts <i>' + h.parts + '</i>';


      /* The explode is driven by a fader and five stops -- never by scroll.
         A section that holds the page until an animation finishes is a toll,
         and this one charged it twice: once going down, once coming back.
         `explode(t)` already lerps toward its target, so setting a value IS
         the animation, and the reader decides when it happens. */
      var scrub = document.getElementById('explode-scrub');
      var read  = document.getElementById('explode-read');
      var beats = [].slice.call(document.querySelectorAll('.beats li'));
      var hint  = bay.parentElement.querySelector('.tagtop');
      function apply(t, fromScrub){
        t = Math.min(Math.max(t, 0), 1);
        h.explode(t);
        if (!fromScrub) scrub.value = String(Math.round(t * 100));
        read.textContent = Math.round(t * 100) + '\u200a% apart';
        var active = 0;
        for (var i = 0; i < beats.length; i++) {
          if (t >= parseFloat(beats[i].firstElementChild.dataset.at) - 0.001) active = i;
        }
        beats.forEach(function(b, i){ b.classList.toggle('on', i === active); });
        hint.textContent = t > 0.06
          ? 'Arati hull // ' + Math.round(t * 100) + '% apart // drag to orbit'
          : 'Arati hull // drag to orbit // + \u2212 to zoom';
      }
      scrub.addEventListener('input', function(){ apply(scrub.value / 100, true); });
      beats.forEach(function(b){
        b.firstElementChild.addEventListener('click', function(){
          apply(parseFloat(b.firstElementChild.dataset.at));
        });
      });
      apply(0);
      window.__aratiHullOpen = apply;      /* a test opens the hull with this */

      /* The deck: physical keys for the same actions the keyboard has. Zoom and
         reset send the viewer the very keydown it already handles, so there is
         one implementation of each. Open and close move the fader instead --
         one source of truth for how far apart the hull is. */
      var canvas = bay;                              /* `bay` is the canvas itself */
      var deck = canvas.parentElement.querySelector('.deck');
      function press(k){
        canvas.dispatchEvent(new KeyboardEvent('keydown', {key: k, bubbles: true}));
      }
      [].forEach.call(deck.querySelectorAll('.key'), function(b){
        b.addEventListener('click', function(){
          if (b.dataset.step) apply((+scrub.value + +b.dataset.step) / 100);
          else press(b.dataset.k);
        });
      });
    }).catch(function(err){
      document.getElementById('hud-tri').innerHTML = 'tris <i>model unavailable</i>';
      bay.style.height = '0';
      console.error(err);
    });
  }
  if ('IntersectionObserver' in window) {
    new IntersectionObserver(function(es, o){
      if (es[0].isIntersecting) { o.disconnect(); boot(); }
    }, { rootMargin: '700px' }).observe(bay);
  } else {
    addEventListener('load', boot);
  }
})();

(function(){
  /* Snell's window: the same camera, in two media, drawn to scale.
     Nothing here is fitted -- the air half-angle is our air calibration's
     63.8/2, and the water cone, the caption's 46.7 deg included, is Snell's law
     applied to it (.claude/context/measured-bars.md section 3). Drag n to
     1.000 and the two cones must coincide; that is the built-in check. */
  var cv = document.getElementById('snell-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), AIR_FULL = 63.8, DPR = 2;
  cv.width = 900 * DPR; cv.height = 380 * DPR; ctx.scale(DPR, DPR);
  var el = {d: document.getElementById('snell-d'), w: document.getElementById('snell-w-in'),
            n: document.getElementById('snell-n')};
  var out = {d: document.getElementById('snell-d-o'), w: document.getElementById('snell-w-o'),
             n: document.getElementById('snell-n-o'), air: document.getElementById('snell-air'),
             wat: document.getElementById('snell-wat'), ww: document.getElementById('snell-w'),
             fit: document.getElementById('snell-fit')};
  var css = getComputedStyle(document.documentElement);
  function tok(name, fallback){ var v = css.getPropertyValue(name).trim(); return v || fallback; }
  var INK = tok('--ink', '#e4e8ef'), INK3 = tok('--ink-3', '#7b8598'),
      RED = tok('--signal', '#ff2a14'), SUNK = tok('--s-sunk', '#04060b');

  function draw(){
    var d = +el.d.value, pw = +el.w.value, n = +el.n.value;
    var half = AIR_FULL / 2 * Math.PI / 180;
    var halfW = Math.asin(Math.min(1, Math.sin(half) / n));
    var W = 900, H = 380, ox = 74, oy = H / 2;
    var scale = (W - ox - 150) / 6;                 // px per metre, fixed so range reads true
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);

    // range rings, one per metre
    ctx.strokeStyle = 'rgba(255,255,255,.05)'; ctx.fillStyle = INK3;
    ctx.font = '10px ui-monospace, monospace'; ctx.lineWidth = 1;
    for (var m = 1; m <= 6; m++){
      ctx.beginPath(); ctx.arc(ox, oy, m * scale, -1.2, 1.2); ctx.stroke();
      ctx.fillText(m + ' m', ox + m * scale - 9, H - 12);
    }
    function cone(ang, fill, stroke, dash){
      var far = 6.3 * scale;
      ctx.beginPath(); ctx.moveTo(ox, oy);
      ctx.lineTo(ox + far * Math.cos(-ang), oy + far * Math.sin(-ang));
      ctx.lineTo(ox + far * Math.cos(ang), oy + far * Math.sin(ang));
      ctx.closePath();
      if (fill){ ctx.fillStyle = fill; ctx.fill(); }
      ctx.setLineDash(dash || []); ctx.strokeStyle = stroke; ctx.lineWidth = 1.5; ctx.stroke();
      ctx.setLineDash([]);
    }
    cone(half, 'rgba(255,255,255,.045)', 'rgba(255,255,255,.28)', [5, 5]);   // the air calibration
    cone(halfW, 'rgba(90,160,255,.13)', '#5aa0ff');                          // the real one

    // the prop, drawn at its true width at this range
    var px = ox + d * scale, ph = pw / 2 * scale;
    var inW = pw / 2 <= d * Math.tan(halfW);
    ctx.strokeStyle = inW ? INK : RED; ctx.lineWidth = 5; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(px, oy - ph); ctx.lineTo(px, oy + ph); ctx.stroke();
    ctx.lineCap = 'butt';
    // the part of it that falls outside the water cone
    if (!inW){
      var edge = d * Math.tan(halfW) * scale;
      ctx.strokeStyle = RED; ctx.lineWidth = 5; ctx.setLineDash([3, 4]);
      ctx.beginPath(); ctx.moveTo(px, oy - ph); ctx.lineTo(px, oy - edge);
      ctx.moveTo(px, oy + ph); ctx.lineTo(px, oy + edge); ctx.stroke(); ctx.setLineDash([]);
    }
    // the camera
    ctx.fillStyle = INK; ctx.fillRect(ox - 13, oy - 9, 13, 18);
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText('camera', ox - 30, oy + 30);
    ctx.fillStyle = 'rgba(255,255,255,.34)';
    ctx.fillText('measured, in air', ox + 300, oy - 96);
    ctx.fillStyle = '#5aa0ff';
    ctx.fillText('what the water leaves', ox + 300, oy + 96);

    var wAir = 2 * d * Math.tan(half), wWat = 2 * d * Math.tan(halfW);
    out.d.textContent = d.toFixed(2) + ' m';
    out.w.textContent = pw.toFixed(2) + ' m';
    out.n.textContent = n.toFixed(3) + (n > 1.3 ? ' — sea water' : n === 1 ? ' — air' : ' — in between');
    out.air.textContent = AIR_FULL.toFixed(1) + '\u00b0';
    out.wat.textContent = (halfW * 360 / Math.PI).toFixed(1) + '\u00b0';
    out.ww.textContent = wWat.toFixed(2) + ' m of ' + wAir.toFixed(2);
    out.fit.textContent = inW ? 'fits, ' + (pw / wWat * 100).toFixed(0) + '% of frame'
                              : (wWat / pw * 100).toFixed(0) + '% of it is in frame';
    out.fit.style.color = inW ? '' : RED;
  }
  ['d', 'w', 'n'].forEach(function(k){ el[k].addEventListener('input', draw); });
  document.querySelectorAll('[data-snell]').forEach(function(b){
    b.addEventListener('click', function(){
      var v = b.dataset.snell.split(',');
      el.d.value = v[0]; el.w.value = v[1]; el.n.value = v[2]; draw();
    });
  });
  draw();
})();

(function(){
  /* The late fix. Truth is a constant-speed, constant-yaw-rate arc; the
     estimator dead-reckons with a small bias, so it drifts and needs help.
     One fix is taken at t-latency and is EXACT about that instant. The naive
     track snaps the present state to it; the replayed track rewinds to the
     instant the fix describes, applies it there, and re-integrates. With speed
     at zero the two must coincide -- drag it there and see. */
  var cv = document.getElementById('late-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = 2, T = 6.0, DT = 0.02, BIAS = 0.035;
  cv.width = 900 * DPR; cv.height = 380 * DPR; ctx.scale(DPR, DPR);
  var el = {lat: document.getElementById('late-lat'), v: document.getElementById('late-v'),
            yaw: document.getElementById('late-yaw')};
  var out = {lat: document.getElementById('late-lat-o'), v: document.getElementById('late-v-o'),
             yaw: document.getElementById('late-yaw-o'), age: document.getElementById('late-age'),
             moved: document.getElementById('late-moved'), naive: document.getElementById('late-naive'),
             fixed: document.getElementById('late-fixed')};
  var css = getComputedStyle(document.documentElement);
  var INK3 = (css.getPropertyValue('--ink-3').trim() || '#7b8598'),
      RED = (css.getPropertyValue('--signal').trim() || '#ff2a14'),
      SUNK = (css.getPropertyValue('--s-sunk').trim() || '#04060b');

  function integrate(v, w, bias){
    /* bias is a slow heading error, the ordinary failure of dead reckoning */
    var x = 0, y = 0, th = 0, path = [];
    for (var t = 0; t <= T + 1e-9; t += DT){
      path.push([x, y, th, t]);
      th += (w + bias) * DT; x += v * Math.cos(th) * DT; y += v * Math.sin(th) * DT;
    }
    return path;
  }
  function draw(){
    var lat = +el.lat.value / 1000, v = +el.v.value, w = +el.yaw.value * Math.PI / 180;
    var truth = integrate(v, w, 0), est = integrate(v, w, BIAS);
    var iNow = truth.length - 1, iFix = Math.max(0, iNow - Math.round(lat / DT));
    // the fix is exact about truth at iFix
    var fx = truth[iFix][0], fy = truth[iFix][1];
    // naive: the present estimate is snapped to it
    var naive = [est[iNow][0] + (fx - est[iNow][0]), est[iNow][1] + (fy - est[iNow][1])];
    // replayed: correct at iFix, then re-integrate the motion actually recorded since
    var rx = fx, ry = fy;
    for (var k = iFix; k < iNow; k++){
      rx += (est[k + 1][0] - est[k][0]); ry += (est[k + 1][1] - est[k][1]);
    }
    var W = 900, H = 380;
    /* The whole arc is metres long and the disagreement is centimetres, so the
       main view zooms on the stale window -- the only place anything happens --
       and the full path goes in a thumbnail, the way a map carries an inset. */
    var focus = truth.slice(Math.max(0, iFix - 8)).concat([naive, [rx, ry]]);
    var xs = focus.map(function(p){ return p[0]; }), ys = focus.map(function(p){ return p[1]; });
    var pad = 0.06;
    var x0 = Math.min.apply(null, xs) - pad, x1 = Math.max.apply(null, xs) + pad;
    var y0 = Math.min.apply(null, ys) - pad, y1 = Math.max.apply(null, ys) + pad;
    var span = Math.max(0.22, x1 - x0, (y1 - y0) * 1.9);
    var cxm = (x0 + x1) / 2, cym = (y0 + y1) / 2;
    var sc = (W - 260) / span;
    var ox = W / 2 - cxm * sc, oy = H / 2 + 14 - cym * sc;
    function X(p){ return ox + p[0] * sc; } function Y(p){ return oy + p[1] * sc; }

    ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);
    function line(pts, col, width, dash){
      ctx.beginPath(); ctx.setLineDash(dash || []);
      pts.forEach(function(p, i){ i ? ctx.lineTo(X(p), Y(p)) : ctx.moveTo(X(p), Y(p)); });
      ctx.strokeStyle = col; ctx.lineWidth = width; ctx.stroke(); ctx.setLineDash([]);
    }
    line(truth, 'rgba(255,255,255,.75)', 2);
    line(est, 'rgba(255,255,255,.14)', 1.5, [4, 4]);
    // the interval the fix is stale by, drawn on the truth it belongs to
    line(truth.slice(iFix), '#5aa0ff', 5);
    function dot(p, col, r){
      ctx.beginPath(); ctx.arc(X(p), Y(p), r, 0, 6.3); ctx.fillStyle = col; ctx.fill();
      ctx.strokeStyle = SUNK; ctx.lineWidth = 1.5; ctx.stroke();
    }
    dot(truth[iFix], '#5aa0ff', 5);
    dot(truth[iNow], '#ffffff', 5);
    dot(naive, RED, 6);
    dot([rx, ry], '#3fd98a', 6);
    // a legend, because four points a few centimetres apart cannot carry four labels
    var key = [['rgba(255,255,255,.75)', 'where the vehicle really is'],
               ['#5aa0ff', 'the instant the fix describes, ' + (lat * 1000).toFixed(0) + ' ms ago'],
               [RED, 'the fix, applied on arrival'],
               ['#3fd98a', 'the fix, replayed at its own instant'],
               ['rgba(255,255,255,.2)', 'dead reckoning, never corrected']];
    ctx.font = '11px ui-monospace, monospace';
    key.forEach(function(k, i){
      var ky = 26 + i * 18;
      ctx.fillStyle = k[0]; ctx.beginPath(); ctx.arc(24, ky - 4, 4, 0, 6.3); ctx.fill();
      ctx.fillStyle = i ? INK3 : 'rgba(255,255,255,.8)'; ctx.fillText(k[1], 36, ky);
    });
    // a hairline between each answer and the truth, so the gap is a thing you can see
    [[naive, RED], [[rx, ry], '#3fd98a']].forEach(function(q){
      ctx.strokeStyle = q[1]; ctx.setLineDash([2, 3]); ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(X(q[0]), Y(q[0]));
      ctx.lineTo(X(truth[iNow]), Y(truth[iNow])); ctx.stroke(); ctx.setLineDash([]);
    });
    // a scale bar, because this view is zoomed and the eye needs telling
    var barM = span > 1.2 ? 0.5 : span > 0.5 ? 0.2 : 0.05;
    ctx.strokeStyle = INK3; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(W - 40 - barM * sc, H - 26); ctx.lineTo(W - 40, H - 26);
    ctx.moveTo(W - 40 - barM * sc, H - 31); ctx.lineTo(W - 40 - barM * sc, H - 21);
    ctx.moveTo(W - 40, H - 31); ctx.lineTo(W - 40, H - 21); ctx.stroke();
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText((barM * 100).toFixed(0) + ' cm', W - 40 - barM * sc, H - 36);

    // the inset: the whole run, with the zoomed window marked on it
    var iw = 150, ih = 96, ix = W - iw - 22, iy = 22;
    ctx.fillStyle = 'rgba(0,0,0,.55)'; ctx.fillRect(ix, iy, iw, ih);
    ctx.strokeStyle = 'rgba(255,255,255,.12)'; ctx.lineWidth = 1; ctx.strokeRect(ix, iy, iw, ih);
    var txs = truth.map(function(p){ return p[0]; }), tys = truth.map(function(p){ return p[1]; });
    var tx0 = Math.min.apply(null, txs), tx1 = Math.max.apply(null, txs);
    var ty0 = Math.min.apply(null, tys), ty1 = Math.max.apply(null, tys);
    var tsc = Math.min((iw - 26) / Math.max(0.3, tx1 - tx0), (ih - 26) / Math.max(0.3, ty1 - ty0));
    var tox = ix + iw / 2 - (tx0 + tx1) / 2 * tsc, toy = iy + ih / 2 - (ty0 + ty1) / 2 * tsc;
    ctx.beginPath();
    truth.forEach(function(q, i){
      var qx = tox + q[0] * tsc, qy = toy + q[1] * tsc;
      i ? ctx.lineTo(qx, qy) : ctx.moveTo(qx, qy);
    });
    ctx.strokeStyle = 'rgba(255,255,255,.5)'; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.beginPath();
    ctx.arc(tox + truth[iNow][0] * tsc, toy + truth[iNow][1] * tsc, 7, 0, 6.3);
    ctx.strokeStyle = '#5aa0ff'; ctx.stroke();
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText('the whole run', ix + 8, iy + ih - 8);

    var eN = Math.hypot(naive[0] - truth[iNow][0], naive[1] - truth[iNow][1]);
    var eR = Math.hypot(rx - truth[iNow][0], ry - truth[iNow][1]);
    out.lat.textContent = (lat * 1000).toFixed(0) + ' ms';
    out.v.textContent = v.toFixed(2) + ' m/s';
    out.yaw.textContent = (+el.yaw.value) + ' \u00b0/s';
    out.age.textContent = (lat * 1000).toFixed(0) + ' ms, ' + (Math.abs(+el.yaw.value) * lat).toFixed(1) + '\u00b0 of turn';
    out.moved.textContent = (v * lat * 100).toFixed(1) + ' cm';
    out.naive.textContent = (eN * 100).toFixed(1) + ' cm out';
    out.fixed.textContent = (eR * 100).toFixed(1) + ' cm out';
    out.naive.style.color = eN > eR + 1e-4 ? RED : '';
  }
  ['lat', 'v', 'yaw'].forEach(function(k){ el[k].addEventListener('input', draw); });
  document.querySelectorAll('[data-late]').forEach(function(b){
    b.addEventListener('click', function(){
      var p = b.dataset.late.split(',');
      el.lat.value = p[0]; el.v.value = p[1]; el.yaw.value = p[2]; draw();
    });
  });
  draw();
})();

(function(){
  /* The sure, wrong filter. One straight leg from a fix at the origin. Truth
     ends at d; the estimate, flown on flow reading s long, ends at (1+s)d.
     The filter's doubt is sqrt(n(d) + (k d)^2): n(d) is what per-frame flow
     noise alone gives, fitted to the truth study (0.150 m -> 0.153 m over
     15 m, measured-bars 99), and k the scale error it allows for. A correct
     fix lands on the truth with its own sigma 0.15 m, and the gate is the
     filter's own: accept while miss^2 <= 9.21 (sigma^2 + sigma_fix^2), the
     two-axis chi-square 99th percentile in inekf.py. The gate circle drawn
     round the estimate is exactly that radius. */
  var cv = document.getElementById('where-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = 2, W = 900, H = 380;
  cv.width = W * DPR; cv.height = H * DPR; ctx.scale(DPR, DPR);
  var SF = 0.15, N0 = 0.15 * 0.15, NQ = (0.153 * 0.153 - 0.15 * 0.15) / 15, GATE = 9.21, TOL = 0.5;
  var el = {s: document.getElementById('where-s'), d: document.getElementById('where-d'),
            k: document.getElementById('where-k')};
  var out = {s: document.getElementById('where-s-o'), d: document.getElementById('where-d-o'),
             k: document.getElementById('where-k-o'), off: document.getElementById('where-off'),
             sig: document.getElementById('where-sig'), gate: document.getElementById('where-gate'),
             go: document.getElementById('where-goto')};
  var css = getComputedStyle(document.documentElement);
  var INK3 = css.getPropertyValue('--ink-3').trim() || '#7b8598',
      RED = css.getPropertyValue('--signal-text').trim() || '#ff2a14',
      SEA = css.getPropertyValue('--medium-text').trim() || '#5a8dff',
      OK = css.getPropertyValue('--state-water').trim() || '#22d3c5',
      SUNK = css.getPropertyValue('--d0').trim() || '#000';

  function draw(){
    var s = +el.s.value / 100, d = +el.d.value, k = +el.k.value / 100;
    var off = s * d;
    var sig = Math.sqrt(N0 + NQ * d + (k * d) * (k * d));
    var gateR = Math.sqrt(GATE * (sig * sig + SF * SF));
    var nis = off * off / (sig * sig + SF * SF);
    var taken = nis <= GATE;

    /* the view: the end of the leg, where everything happens, zoomed so the
       doubt and the gate are visible; the whole leg goes in an inset */
    var span = Math.max(2.2 * gateR + 0.6, off + 2 * gateR + 0.4, 1.6);
    var sc = (W - 300) / span;
    var cx = d + off / 2, ox = W / 2 + 40 - cx * sc, oy = H / 2 + 10;
    function X(x){ return ox + x * sc; }
    ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);

    // the pool floor: 0.5 m tiles, so the scale is the floor itself
    ctx.strokeStyle = 'rgba(255,255,255,.05)'; ctx.lineWidth = 1;
    var g0 = Math.floor((cx - span) / 0.5) * 0.5;
    for (var gx = g0; gx < cx + span; gx += 0.5){
      ctx.beginPath(); ctx.moveTo(X(gx), 0); ctx.lineTo(X(gx), H); ctx.stroke();
    }
    for (var gy = -span; gy < span; gy += 0.5){
      ctx.beginPath(); ctx.moveTo(0, oy + gy * sc); ctx.lineTo(W, oy + gy * sc); ctx.stroke();
    }
    // the leg: truth, and the estimate laid a hair beside it so both read
    ctx.lineWidth = 2; ctx.strokeStyle = 'rgba(255,255,255,.75)';
    ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(X(d), oy); ctx.stroke();
    ctx.setLineDash([5, 4]); ctx.strokeStyle = 'rgba(255,42,20,.55)'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(0, oy - 3); ctx.lineTo(X(d + off), oy - 3); ctx.stroke();
    ctx.setLineDash([]);

    function ring(x, r, col, dash, width){
      ctx.beginPath(); ctx.setLineDash(dash || []); ctx.arc(X(x), oy, r * sc, 0, 6.3);
      ctx.strokeStyle = col; ctx.lineWidth = width || 1.5; ctx.stroke(); ctx.setLineDash([]);
    }
    function dot(x, col, r){
      ctx.beginPath(); ctx.arc(X(x), oy, r, 0, 6.3); ctx.fillStyle = col; ctx.fill();
      ctx.strokeStyle = SUNK; ctx.lineWidth = 1.5; ctx.stroke();
    }
    ring(d + off, gateR, 'rgba(255,255,255,.35)', [3, 4], 1);
    ctx.fillStyle = 'rgba(255,42,20,.10)';
    ctx.beginPath(); ctx.arc(X(d + off), oy, sig * sc, 0, 6.3); ctx.fill();
    ring(d + off, sig, RED, [], 1.5);
    ring(d, SF, taken ? OK : SEA, [2, 3], 1);
    dot(d, '#ffffff', 5);
    dot(d + off, RED, 6);
    dot(d, taken ? OK : SEA, 3);

    var key = [['rgba(255,255,255,.75)', 'where the vehicle really is'],
               [RED, 'where the filter says it is, and how sure it is'],
               ['rgba(255,255,255,.35)', 'the gate: a fix outside this ring is thrown away'],
               [taken ? OK : SEA, 'a correct fix off a taped prop, ±0.15 m: ' + (taken ? 'taken' : 'REFUSED')]];
    ctx.font = '11px ui-monospace, monospace';
    key.forEach(function(q, i){
      var ky = 26 + i * 18;
      ctx.fillStyle = q[0]; ctx.beginPath(); ctx.arc(24, ky - 4, 4, 0, 6.3); ctx.fill();
      ctx.fillStyle = i ? INK3 : 'rgba(255,255,255,.8)'; ctx.fillText(q[1], 36, ky);
    });
    var barM = span > 4 ? 1 : 0.5;
    ctx.strokeStyle = INK3; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(W - 40 - barM * sc, H - 26); ctx.lineTo(W - 40, H - 26); ctx.stroke();
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText(barM + ' m', W - 40 - barM * sc, H - 36);

    // inset: the whole leg from the fix, so the zoom has a context
    var iw = 170, ih = 64, ix = W - iw - 22, iy = 22;
    ctx.fillStyle = 'rgba(0,0,0,.6)'; ctx.fillRect(ix, iy, iw, ih);
    ctx.strokeStyle = 'rgba(255,255,255,.12)'; ctx.lineWidth = 1; ctx.strokeRect(ix, iy, iw, ih);
    var isc = (iw - 30) / (d * (1 + s) + 0.01), iox = ix + 12, ioy = iy + ih / 2 - 4;
    ctx.strokeStyle = 'rgba(255,255,255,.55)'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(iox, ioy); ctx.lineTo(iox + d * isc, ioy); ctx.stroke();
    ctx.fillStyle = SEA; ctx.beginPath(); ctx.arc(iox, ioy, 3, 0, 6.3); ctx.fill();
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText('first fix, then ' + d.toFixed(1) + ' m', ix + 8, iy + ih - 8);

    out.s.textContent = (s * 100).toFixed(1) + ' %';
    out.d.textContent = d.toFixed(1) + ' m';
    out.k.textContent = (k * 100).toFixed(1) + ' %';
    out.off.textContent = (off * 100).toFixed(0) + ' cm';
    out.sig.textContent = (sig * 100).toFixed(0) + ' cm';
    out.gate.textContent = (taken ? 'taken' : 'refused') + ', ' + nis.toFixed(1) + ' / 9.21';
    out.gate.style.color = taken ? '' : RED;
    var go = sig > TOL ? 'refuses: fix first'
           : off > TOL ? 'ARRIVED, ' + (off * 100).toFixed(0) + ' cm out'
           : 'arrives, honestly';
    out.go.textContent = go;
    out.go.style.color = (sig <= TOL && off > TOL) ? RED : '';
  }
  ['s', 'd', 'k'].forEach(function(n){ el[n].addEventListener('input', draw); });
  document.querySelectorAll('[data-where]').forEach(function(b){
    b.addEventListener('click', function(){
      var p = b.dataset.where.split(',');
      el.s.value = p[0]; el.d.value = p[1]; el.k.value = p[2]; draw();
    });
  });
  draw();
})();

(function(){
  /* The mixer, run forwards and then backwards. m = M.d with the X-frame's own
     signs; then the achieved demand is recovered from the (possibly clipped)
     motor values. Nothing is fudged: with every motor inside its limit the two
     vectors must coincide exactly, which is the figure's built-in check --
     drag everything small and watch "asked for" and "you get" agree. */
  var cv = document.getElementById('mix-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = 2;
  cv.width = 900 * DPR; cv.height = 380 * DPR; ctx.scale(DPR, DPR);
  var el = {s: document.getElementById('mix-s'), l: document.getElementById('mix-l'),
            y: document.getElementById('mix-y'), mode: document.getElementById('mix-mode')};
  var out = {s: document.getElementById('mix-s-o'), l: document.getElementById('mix-l-o'),
             y: document.getElementById('mix-y-o'), ask: document.getElementById('mix-ask'),
             sat: document.getElementById('mix-sat'), got: document.getElementById('mix-got'),
             err: document.getElementById('mix-err')};
  var css = getComputedStyle(document.documentElement);
  var INK = (css.getPropertyValue('--ink').trim() || '#e4e8ef'),
      INK3 = (css.getPropertyValue('--ink-3').trim() || '#7b8598'),
      RED = (css.getPropertyValue('--signal').trim() || '#ff2a14'),
      SUNK = (css.getPropertyValue('--s-sunk').trim() || '#04060b');
  // front-left, front-right, rear-left, rear-right, drawn where they sit
  var MOT = [{n: 'M1', x: -1, y: -1, s: 1, l: 1, w: 1},
             {n: 'M2', x: 1, y: -1, s: 1, l: -1, w: -1},
             {n: 'M3', x: -1, y: 1, s: 1, l: -1, w: 1},
             {n: 'M4', x: 1, y: 1, s: 1, l: 1, w: -1}];

  function draw(){
    var s = +el.s.value, l = +el.l.value, y = +el.y.value, mode = el.mode.value;
    var raw = MOT.map(function(m){ return m.s * s + m.l * l + m.w * y; });
    var peak = Math.max.apply(null, raw.map(Math.abs));
    var cmd = raw.map(function(v){
      return mode === 'clip' ? Math.max(-1, Math.min(1, v))
                             : (peak > 1 ? v / peak : v);
    });
    var sat = raw.filter(function(v){ return Math.abs(v) > 1.0001; }).length;
    var gs = (cmd[0] + cmd[1] + cmd[2] + cmd[3]) / 4;
    var gl = (cmd[0] - cmd[1] - cmd[2] + cmd[3]) / 4;
    var gy = (cmd[0] - cmd[1] + cmd[2] - cmd[3]) / 4;

    var W = 900, H = 380;
    ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);

    // left: the hull from above, with each thruster's command as a bar on its own strut
    var hx = 230, hy = H / 2, hw = 96, hh = 128;
    ctx.strokeStyle = 'rgba(255,255,255,.16)'; ctx.lineWidth = 1.5;
    ctx.strokeRect(hx - hw / 2, hy - hh / 2, hw, hh);
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText('bow', hx - 11, hy - hh / 2 + 16);
    MOT.forEach(function(m, i){
      var mx = hx + m.x * (hw / 2 + 34), my = hy + m.y * (hh / 2 + 24);
      var v = cmd[i], over = Math.abs(raw[i]) > 1.0001;
      ctx.strokeStyle = 'rgba(255,255,255,.1)';
      ctx.beginPath(); ctx.moveTo(hx + m.x * hw / 2, hy + m.y * hh / 2); ctx.lineTo(mx, my); ctx.stroke();
      // the motor, and a bar whose length is what it was told to do
      ctx.fillStyle = 'rgba(255,255,255,.1)'; ctx.fillRect(mx - 30, my - 7, 60, 14);
      ctx.fillStyle = over ? RED : '#5aa0ff';
      ctx.fillRect(mx, my - 7, v * 30, 14);
      ctx.strokeStyle = 'rgba(255,255,255,.22)'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(mx, my - 9); ctx.lineTo(mx, my + 9); ctx.stroke();
      ctx.fillStyle = over ? RED : INK3; ctx.font = '10px ui-monospace, monospace';
      ctx.fillText(m.n + '  ' + (raw[i] >= 0 ? '+' : '') + raw[i].toFixed(2) +
                   (over ? ' \u2192 ' + v.toFixed(2) : ''), mx - 30, my + (m.y < 0 ? -18 : 27));
    });

    // right: asked-for against achieved, in the plane the pilot thinks in
    var px = 640, py = H / 2, R = 120;
    ctx.strokeStyle = 'rgba(255,255,255,.08)'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.arc(px, py, R, 0, 6.3); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(px - R, py); ctx.lineTo(px + R, py);
    ctx.moveTo(px, py - R); ctx.lineTo(px, py + R); ctx.stroke();
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText('forward', px - 20, py - R - 10); ctx.fillText('sway', px + R + 6, py + 4);
    function vec(sv, lv, col, width, dash){
      ctx.beginPath(); ctx.setLineDash(dash || []);
      ctx.moveTo(px, py); ctx.lineTo(px + lv * R, py - sv * R);
      ctx.strokeStyle = col; ctx.lineWidth = width; ctx.stroke(); ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(px + lv * R, py - sv * R, width + 1.5, 0, 6.3);
      ctx.fillStyle = col; ctx.fill();
    }
    vec(s, l, 'rgba(255,255,255,.5)', 2, [5, 4]);
    vec(gs, gl, sat ? (mode === 'clip' ? RED : '#3fd98a') : '#5aa0ff', 3);
    // the yaw nobody asked for, drawn as an arc around the achieved tip
    function turnMark(val, col, r){
      if (Math.abs(val) < 0.005) return;
      ctx.beginPath(); ctx.arc(px, py, r, -Math.PI / 2, -Math.PI / 2 + val * 2.2, val < 0);
      ctx.strokeStyle = col; ctx.lineWidth = 3; ctx.stroke();
    }
    turnMark(y, 'rgba(255,255,255,.35)', R + 16);
    turnMark(gy, gy * y < 0 || Math.abs(gy - y) > 0.02 ? RED : '#5aa0ff', R + 24);
    ctx.fillStyle = INK3;
    ctx.fillText('dashed: what was asked for', px - R, py + R + 26);
    ctx.fillText('solid: what the four motors add up to', px - R, py + R + 42);
    ctx.fillText('outer arcs: yaw, asked and achieved', px - R, py + R + 58);

    out.s.textContent = (s >= 0 ? '+' : '') + s.toFixed(2);
    out.l.textContent = (l >= 0 ? '+' : '') + l.toFixed(2);
    out.y.textContent = (y >= 0 ? '+' : '') + y.toFixed(2);
    out.ask.textContent = 's ' + s.toFixed(2) + ' · l ' + l.toFixed(2) + ' · y ' + y.toFixed(2);
    out.sat.textContent = sat ? sat + ' of 4, peak ' + peak.toFixed(2) : 'none';
    out.sat.style.color = sat ? RED : '';
    out.got.textContent = 's ' + gs.toFixed(2) + ' · l ' + gl.toFixed(2) + ' · y ' + gy.toFixed(2);
    var a0 = Math.atan2(l, s), a1 = Math.atan2(gl, gs);
    var dir = (Math.abs(s) + Math.abs(l)) < 0.01 ? 0 : (a1 - a0) * 180 / Math.PI;
    /* Two different failures, and calling them the same thing would be the
       whole point missed: scaling DELIVERS LESS of what you asked for, clipping
       ADDS a rotation you did not ask for. */
    /* Two different failures, and one word for both would be the whole point
       missed: scaling DELIVERS LESS of what was asked for; clipping turns the
       vehicle off the line it was given. Say which one happened. */
    var extra = Math.abs(gy) > Math.abs(y) + 0.005 || gy * y < 0;
    var short_ = Math.abs(gy) < Math.abs(y) - 0.005 && gy * y >= 0;
    var yawWord = extra ? 'yaw ' + (gy - y >= 0 ? '+' : '') + (gy - y).toFixed(2) + ' nobody asked for'
                : short_ ? 'yaw delivered ' + (Math.abs(gy / (y || 1)) * 100).toFixed(0) + '% of asked'
                         : 'all three delivered';
    out.err.textContent = (Math.abs(dir) > 0.05 ? dir.toFixed(1) + '\u00b0 off course, ' : 'on course, ')
                          + yawWord;
    out.err.style.color = (Math.abs(dir) > 0.05 || extra) ? RED : '';
  }
  ['s', 'l', 'y'].forEach(function(k){ el[k].addEventListener('input', draw); });
  el.mode.addEventListener('change', draw);
  document.querySelectorAll('[data-mix]').forEach(function(b){
    b.addEventListener('click', function(){
      var v = b.dataset.mix.split(',');
      el.s.value = v[0]; el.l.value = v[1]; el.y.value = v[2]; draw();
    });
  });
  draw();
})();

(function(){
  /* Four sign switches in series. The point of the figure is that the product
     is the only thing the water shows you, so a configuration with an even
     number of wrong switches is indistinguishable from a correct one -- the
     figure therefore reports BOTH the product and the count of wrong switches,
     which is exactly the distinction a bench test cannot make. */
  var cv = document.getElementById('sign-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = 2;
  cv.width = 900 * DPR; cv.height = 380 * DPR; ctx.scale(DPR, DPR);
  var ids = ['host', 'fr', 'fw', 'mot'];
  var el = {}; ids.forEach(function(k){ el[k] = document.getElementById('sign-' + k); });
  var out = {prod: document.getElementById('sign-prod'), o: document.getElementById('sign-out'),
             ok: document.getElementById('sign-ok'), bad: document.getElementById('sign-bad')};
  var css = getComputedStyle(document.documentElement);
  var INK = (css.getPropertyValue('--ink').trim() || '#e4e8ef'),
      INK3 = (css.getPropertyValue('--ink-3').trim() || '#7b8598'),
      RED = (css.getPropertyValue('--signal').trim() || '#ff2a14'),
      SUNK = (css.getPropertyValue('--s-sunk').trim() || '#04060b');
  // label, and the value this switch has when the vehicle is configured as intended
  var STAGE = [{k: 'host', n: 'host axis', good: 1, sub: 'arati_control'},
               {k: 'fr', n: 'FRAME_REVERSE', good: 1, sub: 'board parameter'},
               {k: 'fw', n: 'behaviour rev', good: 1, sub: 'firmware'},
               {k: 'mot', n: 'MOT_DIRECTION', good: 1, sub: 'eight motors'}];
  function val(st){
    var v = +el[st.k].value;
    return st.k === 'fr' ? (v === 1 ? 1 : -1) : v;   // the parameter reads 0/1, the effect is a sign
  }
  function draw(){
    var W = 900, H = 380, prod = 1, wrong = 0;
    ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);
    var x0 = 44, gap = 176, y = 132;
    ctx.fillStyle = INK3; ctx.font = '11px ui-monospace, monospace';
    ctx.fillText('turn left', 8, y - 44);
    STAGE.forEach(function(st, i){
      var v = val(st), bad = v !== st.good;
      if (bad) wrong++;
      prod *= v;
      var x = x0 + i * gap;
      // the wire into this stage, carrying the running product's sign
      ctx.strokeStyle = prod === 1 ? 'rgba(255,255,255,.35)' : RED; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(x - 34, y); ctx.lineTo(x, y); ctx.stroke();
      // the switch itself
      ctx.fillStyle = bad ? 'rgba(255,42,20,.12)' : 'rgba(255,255,255,.05)';
      ctx.strokeStyle = bad ? RED : 'rgba(255,255,255,.18)'; ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.roundRect(x, y - 34, 140, 68, 10); ctx.fill(); ctx.stroke();
      ctx.fillStyle = v === 1 ? INK : RED;
      ctx.font = '700 22px ui-monospace, monospace';
      ctx.fillText(v === 1 ? '+1' : '\u22121', x + 14, y + 8);
      ctx.fillStyle = bad ? RED : INK3; ctx.font = '10px ui-monospace, monospace';
      ctx.fillText(st.n, x + 52, y - 4);
      ctx.fillStyle = INK3; ctx.fillText(st.sub, x + 52, y + 12);
      if (bad){ ctx.fillStyle = RED; ctx.fillText('not as intended', x + 2, y + 50); }
    });
    // out of the last stage, into the water
    var xe = x0 + 4 * gap - 40;
    ctx.strokeStyle = prod === 1 ? 'rgba(255,255,255,.35)' : RED; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(xe - 4, y); ctx.lineTo(xe + 34, y); ctx.stroke();

    // the hull, seen from above, turning whichever way the product says
    var hx = 450, hy = 286, ang = prod === 1 ? -0.55 : 0.55;
    ctx.save(); ctx.translate(hx, hy); ctx.rotate(ang);
    ctx.fillStyle = 'rgba(255,255,255,.1)'; ctx.strokeStyle = prod === 1 ? INK : RED;
    ctx.lineWidth = 2; ctx.beginPath(); ctx.roundRect(-16, -30, 32, 60, 9); ctx.fill(); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, -46); ctx.lineTo(-7, -31); ctx.lineTo(7, -31); ctx.closePath();
    ctx.fillStyle = prod === 1 ? INK : RED; ctx.fill();
    ctx.restore();
    ctx.strokeStyle = prod === 1 ? 'rgba(255,255,255,.4)' : RED; ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(hx, hy, 62, prod === 1 ? -2.5 : -0.65, prod === 1 ? -1.6 : 0.25, false);
    ctx.stroke();
    ctx.fillStyle = prod === 1 ? INK : RED; ctx.font = '11px ui-monospace, monospace';
    ctx.fillText(prod === 1 ? 'the hull turns LEFT — as asked'
                            : 'the hull turns RIGHT — the opposite of the command',
                 hx + 84, hy + 4);
    if (wrong && prod === 1){
      ctx.fillStyle = RED; ctx.font = '11px ui-monospace, monospace';
      ctx.fillText('…and ' + wrong + ' switches are wrong. The water cannot tell you that.',
                   hx + 84, hy + 24);
    }
    out.prod.textContent = (prod === 1 ? '+1' : '\u22121') + ' — ' +
      STAGE.map(function(st){ return val(st) === 1 ? '+' : '\u2212'; }).join(' ');
    out.o.textContent = prod === 1 ? 'turns left, as asked' : 'turns right, backwards';
    out.o.style.color = prod === 1 ? '' : RED;
    out.ok.textContent = wrong === 0 ? 'correct, and correct for the right reason'
      : prod === 1 ? 'looks right — and is not' : 'visibly wrong';
    out.ok.style.color = wrong === 0 ? '' : RED;
    out.bad.textContent = wrong ? wrong + ' of 4' : 'none';
    out.bad.style.color = wrong ? RED : '';
  }
  ids.forEach(function(k){ el[k].addEventListener('change', draw); });
  document.querySelectorAll('[data-sign]').forEach(function(b){
    b.addEventListener('click', function(){
      var v = b.dataset.sign.split(',');
      el.fr.value = v[0]; el.mot.value = v[1]; el.fw.value = v[2]; el.host.value = v[3]; draw();
    });
  });
  draw();
})();

(function(){
  /* The link budget. MEASURED: 115200 baud -> 11520 B/s with 8N1 framing, the
     18.8 % the vehicle uses today, the 5 s board failsafe. MODELLED: the
     queueing curve rho/(1-rho), drawn to show the shape of the cliff. The
     figure labels which is which, because a chart that mixes them is a chart
     that launders a guess into a measurement. */
  var cv = document.getElementById('bud-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = 2;
  cv.width = 900 * DPR; cv.height = 380 * DPR; ctx.scale(DPR, DPR);
  var CAP = 11520, BASE = 0.188, FAILSAFE = 5.0;
  /* The heartbeat is not guessed: the ledger measures it at 2 Hz against the
     board's 5 s GCS_FAILSAFE_MS, which is the 10x margin quoted below. The
     figure starts from that 0.5 s gap and only adds the modelled wait. */
  var HB_GAP0 = 0.5;
  var el = {sz: document.getElementById('bud-sz'), hz: document.getElementById('bud-hz')};
  var out = {sz: document.getElementById('bud-sz-o'), hz: document.getElementById('bud-hz-o'),
             use: document.getElementById('bud-use'), q: document.getElementById('bud-q'),
             hb: document.getElementById('bud-hb'), v: document.getElementById('bud-v')};
  var css = getComputedStyle(document.documentElement);
  var INK = (css.getPropertyValue('--ink').trim() || '#e4e8ef'),
      INK3 = (css.getPropertyValue('--ink-3').trim() || '#7b8598'),
      RED = (css.getPropertyValue('--signal').trim() || '#ff2a14'),
      SUNK = (css.getPropertyValue('--s-sunk').trim() || '#04060b');

  function draw(){
    var sz = +el.sz.value, hz = +el.hz.value;
    var added = sz * hz;                       // bytes per second, both directions the same wire
    var used = BASE * CAP + added, rho = used / CAP;
    // M/D/1-ish: the wait relative to one message time. Shape, not a prediction.
    var msgT = 44 / CAP;                        // one SROT_MOVE frame, the unit of waiting
    var q = rho < 0.999 ? msgT * rho / (1 - rho) : 9;
    var hbGap = HB_GAP0 + q;

    var W = 900, H = 380;
    ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);

    // the pipe: capacity as a well, what is in it as a fill
    var px = 60, py = 62, pw = W - 160, ph = 58;
    ctx.fillStyle = 'rgba(255,255,255,.05)'; ctx.fillRect(px, py, pw, ph);
    var baseW = Math.min(1, BASE) * pw, addW = Math.min(pw - baseW, added / CAP * pw);
    ctx.fillStyle = '#5aa0ff'; ctx.fillRect(px, py, baseW, ph);
    ctx.fillStyle = rho > 1 ? RED : '#3fd98a'; ctx.fillRect(px + baseW, py, addW, ph);
    ctx.strokeStyle = 'rgba(255,255,255,.18)'; ctx.lineWidth = 1; ctx.strokeRect(px, py, pw, ph);
    ctx.font = '10px ui-monospace, monospace';
    ctx.fillStyle = INK3;
    ctx.fillText('0', px, py + ph + 16);
    ctx.fillText(CAP.toLocaleString() + ' B/s \u2014 one USB-C cable at 115 200 baud', px + pw - 250, py - 14);
    ctx.fillStyle = '#04121f'; ctx.font = '700 10px ui-monospace, monospace';
    ctx.fillText('measured: 18.8 %', px + 10, py + ph / 2 + 4);
    ctx.font = '10px ui-monospace, monospace';
    // the bar this project actually ships against, on both figures
    ctx.strokeStyle = RED; ctx.setLineDash([4, 3]); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(px + 0.6 * pw, py - 6); ctx.lineTo(px + 0.6 * pw, py + ph + 6);
    ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = RED; ctx.fillText('60 %', px + 0.6 * pw + 6, py + ph + 16);
    if (addW > 60){ ctx.fillStyle = '#04120a';
      ctx.fillText('what you just added', px + baseW + 8, py + ph / 2 + 4); }
    if (rho > 1){
      ctx.fillStyle = RED;
      ctx.fillText('over capacity by ' + ((rho - 1) * 100).toFixed(0) + ' % — this does not fit',
                   px + pw - 300, py + ph + 16);
    }

    // the queueing curve, with the operating point on it
    var gx = 60, gy = 320, gw = W - 160, gh = 150;
    ctx.strokeStyle = 'rgba(255,255,255,.12)';
    ctx.beginPath(); ctx.moveTo(gx, gy); ctx.lineTo(gx + gw, gy); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(gx, gy); ctx.lineTo(gx, gy - gh); ctx.stroke();
    ctx.beginPath();
    for (var i = 0; i <= 240; i++){
      var r = i / 250, w = msgT * r / (1 - r);
      var yy = gy - Math.min(gh, w / (msgT * 12) * gh);
      i ? ctx.lineTo(gx + r * gw, yy) : ctx.moveTo(gx + r * gw, yy);
    }
    ctx.strokeStyle = 'rgba(255,255,255,.45)'; ctx.lineWidth = 2; ctx.stroke();
    var opx = gx + Math.min(1, rho) * gw;
    var opy = gy - Math.min(gh, q / (msgT * 12) * gh);
    ctx.strokeStyle = rho > 0.6 ? RED : '#3fd98a'; ctx.setLineDash([3, 3]); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(opx, gy); ctx.lineTo(opx, opy); ctx.stroke(); ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(opx, opy, 6, 0, 6.3);
    ctx.fillStyle = rho > 0.6 ? RED : '#3fd98a'; ctx.fill();
    ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
    ctx.fillText('utilisation', gx + gw / 2 - 26, gy + 18);
    ctx.fillText('0 %', gx - 4, gy + 18); ctx.fillText('100 %', gx + gw - 18, gy + 18);
    ctx.save(); ctx.translate(gx - 16, gy - gh / 2 + 4); ctx.rotate(-Math.PI / 2);
    ctx.fillText('waiting \u2014 modelled', -56, 0); ctx.restore();
    ctx.strokeStyle = 'rgba(255,42,20,.5)'; ctx.setLineDash([4, 3]); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(gx + 0.6 * gw, gy); ctx.lineTo(gx + 0.6 * gw, gy - gh);
    ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = 'rgba(255,255,255,.35)';
    ctx.fillText('flat, then vertical \u2014 which is why the shipped bar is 60 %, not 100 %',
                 gx + 16, gy - gh + 14);

    out.sz.textContent = sz + ' bytes';
    out.hz.textContent = hz + ' Hz';
    out.use.textContent = (rho * 100).toFixed(1) + ' % of ' + CAP.toLocaleString() + ' B/s';
    out.use.style.color = rho > 0.6 ? RED : '';
    out.q.textContent = rho >= 1 ? 'unbounded — it never drains' : (q * 1000).toFixed(1) + ' ms';
    out.q.style.color = rho > 0.6 ? RED : '';
    out.hb.textContent = rho >= 1 ? 'gone' : (FAILSAFE / hbGap).toFixed(1) + '\u00d7 the 5 s failsafe';
    out.hb.style.color = rho >= 1 || FAILSAFE / hbGap < 3 ? RED : '';
    out.v.textContent = rho >= 1 ? 'the vehicle surfaces, and nobody on deck knows why'
      : rho > 0.6 ? 'past the ledger\'s 60 % bar — no headroom left to be surprised by'
      : 'inside the bar, with a measurable distance to the cliff';
    out.v.style.color = rho > 0.6 ? RED : '';
  }
  ['sz', 'hz'].forEach(function(k){ el[k].addEventListener('input', draw); });
  document.querySelectorAll('[data-bud]').forEach(function(b){
    b.addEventListener('click', function(){
      var v = b.dataset.bud.split(',');
      el.sz.value = v[0]; el.hz.value = v[1]; draw();
    });
  });
  draw();
})();


(function(){
  /* Water, synthesised. No audio file ships: the sea here is filtered noise
     with a slow swell on the filter, plus the occasional distant ping -- about
     40 lines of WebAudio against a 2 MB loop that would have to be downloaded
     before it could be ignored.

     It is OFF until asked. Audio that starts by itself is a thing done TO a
     reader, browsers block it anyway, and the choice is remembered. */
  var btn = document.getElementById('dock-snd');
  if (!btn || !window.AudioContext && !window.webkitAudioContext) return;
  var KEY = 'arati.water', ctx = null, master = null, timer = 0, on = false;

  function noiseBuffer(c){
    var n = c.sampleRate * 3, buf = c.createBuffer(1, n, c.sampleRate), d = buf.getChannelData(0);
    var last = 0;
    for (var i = 0; i < n; i++){
      var white = Math.random() * 2 - 1;
      last = (last + 0.021 * white) / 1.021;          // brown-ish: the sea is low
      d[i] = last * 3.2;
    }
    return buf;
  }
  function ping(){
    if (!ctx || !on) return;
    var t = ctx.currentTime, o = ctx.createOscillator(), g = ctx.createGain();
    o.type = 'sine';
    o.frequency.setValueAtTime(900 + Math.random() * 320, t);
    o.frequency.exponentialRampToValueAtTime(420, t + 0.5);
    g.gain.setValueAtTime(0.0001, t);
    g.gain.exponentialRampToValueAtTime(0.055, t + 0.02);
    g.gain.exponentialRampToValueAtTime(0.0001, t + 1.1);
    o.connect(g); g.connect(master); o.start(t); o.stop(t + 1.2);
    timer = setTimeout(ping, 9000 + Math.random() * 11000);
  }
  function start(){
    var C = window.AudioContext || window.webkitAudioContext;
    ctx = ctx || new C();
    /* the context can come up suspended whatever the gesture; report the real
       state on the control itself, so "it did not play" is diagnosable rather
       than a guess -- and try again when it resolves */
    var mark = function(){
      btn.dataset.audio = ctx.state;
      btn.title = ctx.state === 'running'
        ? 'Water: playing — synthesised in the browser'
        : 'Water: the browser has the audio suspended (' + ctx.state + ')';
    };
    ctx.onstatechange = mark;
    if (ctx.state === 'suspended') ctx.resume().then(mark, mark);
    mark();
    master = ctx.createGain(); master.gain.value = 0;
    master.connect(ctx.destination);
    var src = ctx.createBufferSource();
    src.buffer = noiseBuffer(ctx); src.loop = true;
    var lp = ctx.createBiquadFilter(); lp.type = 'lowpass'; lp.frequency.value = 340; lp.Q.value = 0.7;
    // the swell: the filter breathes, which is what makes noise read as water
    var lfo = ctx.createOscillator(), lfoGain = ctx.createGain();
    lfo.frequency.value = 0.06; lfoGain.gain.value = 150;
    lfo.connect(lfoGain); lfoGain.connect(lp.frequency);
    src.connect(lp); lp.connect(master);
    src.start(); lfo.start();
    master.gain.linearRampToValueAtTime(0.16, ctx.currentTime + 2.5);   // fade in, never a jolt
    timer = setTimeout(ping, 4000);
    start.stop = function(){
      try { src.stop(); lfo.stop(); } catch (e) {}
      clearTimeout(timer);
    };
  }
  function set(v){
    on = v;
    btn.setAttribute('aria-pressed', v ? 'true' : 'false');
    btn.classList.toggle('on', v);
    try { localStorage.setItem(KEY, v ? '1' : '0'); } catch (e) {}
    if (v) start();
    else if (start.stop){
      btn.dataset.audio = 'off';
      if (master) master.gain.linearRampToValueAtTime(0, ctx.currentTime + 0.4);
      setTimeout(start.stop, 500);
    }
  }
  btn.addEventListener('click', function(){ set(!on); });
  /* A remembered YES still needs a gesture on this page load -- that is the
     browser's rule, and it is the right rule. So it arms, and the first click
     or key anywhere starts it. */
  var remembered = false;
  try { remembered = localStorage.getItem(KEY) === '1'; } catch (e) {}
  if (remembered){
    btn.classList.add('armed');
    var arm = function(){
      removeEventListener('pointerdown', arm); removeEventListener('keydown', arm);
      btn.classList.remove('armed'); set(true);
    };
    addEventListener('pointerdown', arm, { once: true });
    addEventListener('keydown', arm, { once: true });
  }
})();

(function(){
  /* THE WIDTH OF NOW. Every lane is a signal, and the marker is how old that
     signal is at this instant; it snaps to zero when a fresh one lands. The
     rates are the measured ones (measured-bars.md): 500 Hz control, 100 Hz
     MAVLink, a 30.18 Hz camera, 53.9 Hz detection through the ROS graph with
     18.0 ms of photon-to-detection ahead of it. Detection gaps are drawn from
     the real dropout distribution -- p50 0.155 s, p90 0.651 s, p99 2.418 s,
     max 4.00 s, over 71 gaps.

     Nothing is sped up: the clock on this figure is the reader's own. A second
     here is a second there, which is the only way the width means anything. */
  var cv = document.getElementById('now-view');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = Math.min(2, devicePixelRatio || 1);
  var W = 960, H = 300;
  cv.width = W * DPR; cv.height = H * DPR; ctx.scale(DPR, DPR);
  var reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;

  var css = getComputedStyle(document.documentElement);
  var INK  = (css.getPropertyValue('--ink').trim()   || '#e4e8ef'),
      INK3 = (css.getPropertyValue('--ink-3').trim() || '#7b8598'),
      RED  = (css.getPropertyValue('--signal').trim()|| '#ff2a14'),
      SUNK = (css.getPropertyValue('--s-sunk').trim()|| '#04060b');

  /* period: how often a fresh value lands. floor: the age it can never be
     below, because the measurement was already that old when it arrived. */
  var LANES = [
    { n: 'attitude · IMU',      p: 2,     floor: 0,    c: '#3fd98a', note: '500 Hz, on the board' },
    { n: 'depth · barometer',   p: 10,    floor: 0,    c: '#3fd98a', note: '100 Hz, over the cable' },
    { n: 'thruster RPM',        p: 10,    floor: 0,    c: '#5aa0ff', note: 'bidirectional DShot' },
    { n: 'camera frame',        p: 33.1,  floor: 16.9, c: '#5aa0ff', note: '30.18 Hz, mailbox 16.9 ms stale' },
    { n: 'flow velocity',       p: 33.1,  floor: 20,   c: '#8b7cff', note: 'a frame pair, so one frame behind' },
    { n: 'detection',           p: 18.6,  floor: 18.0, c: RED,       note: '53.9 Hz, 18.0 ms photon to detection, an older run', drops: true }
  ];
  var SPAN = 260;                       // ms across the lane at rest; grows for a gap
  var mode = 'calm', paused = false;
  var age = LANES.map(function(l){ return l.floor; });
  var acc = LANES.map(function(){ return 0; });
  var gapLeft = 0, last = 0, span = SPAN;

  function nextGap(){
    /* the real distribution, sampled by its own quantiles */
    if (mode === 'calm')  return Math.random() < 0.55 ? 155 : 320;
    if (mode === 'gap')   return 651;
    return 4000;
  }
  var el = { min: document.getElementById('now-min'), max: document.getElementById('now-max'),
             w: document.getElementById('now-w'), ticks: document.getElementById('now-ticks') };

  function step(t){
    if (!last) last = t;
    var dt = Math.min(90, t - last);      // a tab that was away does not fabricate history
    last = t;
    if (!paused){
      LANES.forEach(function(l, i){
        age[i] += dt;
        acc[i] += dt;
        if (l.drops && gapLeft > 0){ gapLeft -= dt; return; }
        if (acc[i] >= l.p){
          acc[i] = 0;
          age[i] = l.floor;
          if (l.drops && Math.random() < 0.08) gapLeft = nextGap();
        }
      });
    }
    draw();
    raf = requestAnimationFrame(step);
  }

  function draw(){
    var oldest = Math.max.apply(null, age), newest = Math.min.apply(null, age);
    /* the axis grows AT ONCE (a marker must never sit past the end of its own
       scale) and relaxes slowly, so a gap's aftermath stays readable */
    var target = Math.max(SPAN, oldest * 1.18);
    span = target > span ? target : span + (target - span) * 0.03;
    var x0 = 236, x1 = W - 70, lw = x1 - x0;
    var top = 52, gap = 34;

    ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);
    ctx.font = '10px ui-monospace, monospace';

    /* the band between freshest and stalest: this IS the vehicle's present */
    var bx0 = x0 + newest / span * lw, bx1 = x0 + oldest / span * lw;
    ctx.fillStyle = 'rgba(255,255,255,.05)';
    ctx.fillRect(bx0, top - 16, Math.max(1, bx1 - bx0), LANES.length * gap + 6);
    ctx.strokeStyle = 'rgba(255,255,255,.22)'; ctx.setLineDash([2, 3]); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(bx1, top - 16); ctx.lineTo(bx1, top + LANES.length * gap - 10);
    ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = INK3;
    ctx.fillText('the width of "now"  ' + (oldest - newest).toFixed(0) + ' ms',
                 Math.max(x0 + 60, bx1 - 150), top - 24);

    /* the axis: 0 ms is the present, and nothing is ever on it */
    ctx.strokeStyle = 'rgba(255,255,255,.16)';
    ctx.beginPath(); ctx.moveTo(x0, top - 16); ctx.lineTo(x0, top + LANES.length * gap - 10); ctx.stroke();
    ctx.fillStyle = INK; ctx.fillText('0 ms — the present', x0 - 4, top + LANES.length * gap + 6);
    var stepMs = span > 2000 ? 1000 : span > 700 ? 250 : 50;
    for (var m = stepMs; m < span; m += stepMs){
      var gx = x0 + m / span * lw;
      if (gx < x0 + 120) continue;           // leave room for the present's own label
      ctx.strokeStyle = 'rgba(255,255,255,.05)';
      ctx.beginPath(); ctx.moveTo(gx, top - 16); ctx.lineTo(gx, top + LANES.length * gap - 10); ctx.stroke();
      ctx.fillStyle = 'rgba(255,255,255,.22)';
      ctx.fillText(m >= 1000 ? (m / 1000) + ' s' : m + '', gx - 8, top + LANES.length * gap + 6);
    }

    LANES.forEach(function(l, i){
      var y = top + i * gap;
      ctx.fillStyle = INK; ctx.font = '11px ui-monospace, monospace';
      ctx.fillText(l.n, 14, y + 4);
      ctx.fillStyle = 'rgba(255,255,255,.28)'; ctx.font = '9px ui-monospace, monospace';
      ctx.fillText(l.note, 14, y + 16);
      /* the track, and the trail from the present to where this value is */
      ctx.strokeStyle = 'rgba(255,255,255,.07)'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(x0, y); ctx.lineTo(x1, y); ctx.stroke();
      var ax = Math.min(x1, x0 + age[i] / span * lw);
      var stale = l.drops && gapLeft > 0;
      ctx.strokeStyle = stale ? RED : l.c; ctx.lineWidth = stale ? 3 : 2;
      ctx.beginPath(); ctx.moveTo(x0, y); ctx.lineTo(ax, y); ctx.stroke();
      ctx.beginPath(); ctx.arc(ax, y, stale ? 5 : 3.5, 0, 6.3);
      ctx.fillStyle = stale ? RED : l.c; ctx.fill();
      ctx.fillStyle = stale ? RED : 'rgba(255,255,255,.55)';
      ctx.font = '10px ui-monospace, monospace';
      ctx.fillText(age[i] >= 1000 ? (age[i] / 1000).toFixed(2) + ' s' : age[i].toFixed(0) + ' ms',
                   Math.min(x1 + 6, ax + 9), y + 3.5);
      if (stale){
        ctx.fillStyle = RED; ctx.font = '9px ui-monospace, monospace';
        ctx.fillText('in a gap — steering on this', Math.max(x0 + 8, ax - 170), y - 8);
      }
    });

    el.min.textContent = newest.toFixed(1) + ' ms';
    el.max.textContent = oldest >= 1000 ? (oldest / 1000).toFixed(2) + ' s' : oldest.toFixed(0) + ' ms';
    el.w.textContent = (oldest - newest) >= 1000 ? ((oldest - newest) / 1000).toFixed(2) + ' s'
                                                 : (oldest - newest).toFixed(0) + ' ms';
    el.ticks.textContent = Math.round((oldest - newest) / 2).toLocaleString() + ' at 500 Hz';
    el.max.style.color = oldest > 200 ? RED : '';
    el.w.style.color = (oldest - newest) > 200 ? RED : '';
  }

  document.querySelectorAll('[data-now]').forEach(function(b){
    b.addEventListener('click', function(){
      mode = b.dataset.now;
      if (mode !== 'calm') gapLeft = nextGap();
      document.querySelectorAll('[data-now]').forEach(function(o){ o.classList.toggle('on', o === b); });
    });
  });
  var pause = document.getElementById('now-pause');
  pause.addEventListener('click', function(){
    paused = !paused;
    pause.setAttribute('aria-pressed', paused ? 'true' : 'false');
    pause.textContent = paused ? 'run' : 'pause';
  });

  var raf = 0, live = true;
  if ('IntersectionObserver' in window){
    new IntersectionObserver(function(es){
      live = es[0].isIntersecting;
      if (live && !raf && !reduce) raf = requestAnimationFrame(step);
      if (!live && raf){ cancelAnimationFrame(raf); raf = 0; last = 0; }
    }, { threshold: 0.05 }).observe(cv);
  }
  if (reduce){
    /* the still frame is an honest one: mid-gap, which is the case worth seeing */
    age = LANES.map(function(l){ return l.drops ? 651 : l.floor + l.p * 0.5; });
    gapLeft = 651; draw();
  } else if (!raf) {
    raf = requestAnimationFrame(step);
  }
})();

(function(){
  /* The safety chain. Each fault names the link that catches it; a fault the
     chain does NOT catch says so, and names the link that should have. */
  var root = document.getElementById('chain');
  if (!root) return;
  var links = {}; [].forEach.call(root.querySelectorAll('[data-link]'), function(li){ links[li.dataset.link] = li; });
  var by = document.getElementById('ch-by'), when = document.getElementById('ch-when'),
      does = document.getElementById('ch-does');
  var F = {
    pi:    ['hb',     'heartbeat failsafe', 'after 5 s of silence', 'The board hears nothing from the Pi and surfaces the vehicle by itself. Nothing on the Pi has to be working for this to happen.'],
    hang:  ['bypass', 'safety verbs jump the queue', 'within one loop tick', 'A stop, surface or disarm is accepted even while a verb is running; it raises the abort flag, and the running loop exits at its next check.'],
    panic: ['ctrlc',  'Ctrl-C on the manager', 'immediately', 'The manager stops every axis and then disarms. This is the path that must exist before anything spins.'],
    oldfw: ['rev',    'firmware interlock', 'at connect, and again inside arm()', 'Refused. A board below the behaviour-revision floor would take every turn backwards, so it is never armed.'],
    baro:  ['baro',   'barometer health', 'on every automatic move', 'It arms — and then simply will not move: every move verb enters AUTO, and the board refuses AUTO on bad depth.'],
    dead:  ['nan',    'absence is not zero', 'on every reading', 'The value renders as -- on the board and NaN here, so nothing downstream mistakes silence for a measurement of zero.'],
    leak:  ['leak',   'the leak failsafe', 'at the wet contact', 'The sensor reads present, enabled and healthy on the board right now, and reports dry. It was OFF on 2026-09-07 (LEAK_EN = 0) and was switched on before the 2026-09-15 bench session; this figure is the live reading, not the old one.'],
    kill:  ['kill',   'only partly — the kill link is ambiguous', 'at arm; an unknown state refuses too', 'KILL reads 0 for "live" and for "not talking". The host shows UNKNOWN and refuses to arm on it too, unless the bench override is set.']
  };
  function pick(k){
    var f = F[k];
    Object.keys(links).forEach(function(n){ links[n].classList.remove('catch', 'miss', 'path'); });
    var order = Object.keys(links), idx = order.indexOf(f[0]);
    // the signal travels the chain up to the link that owns this failure
    order.forEach(function(n, i){ if (i < idx) links[n].classList.add('path'); });
    var bad = (k === 'kill');
    links[f[0]].classList.add(bad ? 'miss' : 'catch');
    root.style.setProperty('--at', idx);
    by.textContent = f[1]; when.textContent = f[2]; does.textContent = f[3];
    by.classList.toggle('bad', bad);
    root.querySelectorAll('[data-fault]').forEach(function(b){ b.classList.toggle('on', b.dataset.fault === k); });
  }
  root.querySelectorAll('[data-fault]').forEach(function(b){
    b.addEventListener('click', function(){ pick(b.dataset.fault); });
  });
  pick('pi');
})();

(function(){
  /* PHOTON TO THRUST, as a theatre.

     The old version was ten stacked cards: a lot of prose, one small CSS
     animation each, and most of the page's width doing nothing. This is one
     stage at a time, big, with the measured cost of each stage drawn to scale
     above it and the physics under it cited rather than asserted.

     Every number is measured and lives in .claude/context/measured-bars.md.
     Every `theory` line is standard published work, linked -- the register the
     reader is owed is "here is the law, here is our number, here is the gap".
     Inspirations, recorded in memory: Kurzgesagt for how a hard idea is paced,
     MLU-Explain for the interactive figure, Azeria Labs for showing the real
     structure instead of a cartoon of it. */
  var cv = document.getElementById('tcanvas');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = Math.min(2, devicePixelRatio || 1);
  var W = 960, H = 420;
  cv.width = W * DPR; cv.height = H * DPR; ctx.scale(DPR, DPR);
  var reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;

  var css = getComputedStyle(document.documentElement);
  var RED  = css.getPropertyValue('--signal').trim() || '#ff2a14',
      SEA  = css.getPropertyValue('--medium-text').trim() || '#5aa0ff',
      INK  = css.getPropertyValue('--ink').trim() || '#e4e8ef',
      INK3 = css.getPropertyValue('--ink-3').trim() || '#7b8598',
      SUNK = css.getPropertyValue('--s-sunk').trim() || '#04060b';
  var GREEN = '#3fd98a', VIOLET = '#8b7cff', AMBER = '#e0b341';

  /* `ms` is a stage's share of the 18.0 ms photon-to-detection path, and only
     the stages that ARE that path have one. 10.20 ms of it is measured on the
     chip (0.65 + 9.54 + 0.02); the 7.8 ms before it is the remainder, by
     subtraction, and the strip labels it that way. The mailbox's 16.9 ms is an
     AGE, not a duration -- adding it to a duration would be arithmetic on two
     different quantities, so it is marked downstream with the rest. */
  var S = [
    { n: 'light', num: '30.18', unit: 'Hz', lab: 'true capture, asked for 60', ms: 7.8,
      msNote: 'exposure and transfer \u2014 by subtraction',
      title: 'Light arrives, and is counted',
      body: 'A camera does not see a gate. It counts photons for a few milliseconds and hands over a grid of numbers. We asked the forward camera for 60 frames a second; counting distinct timestamps it delivers <b>30.18</b>, and asking for 90 changes nothing — the sensor, not the request, sets the rate.',
      theory: 'Water removes light before the lens gets any say: intensity falls off exponentially with distance, and it does so <em>per wavelength</em>, which is why red goes first. That is the Beer–Lambert law, and it is the reason every threshold on this page is measured in the water it will swim in rather than borrowed.',
      cite: ['Beer–Lambert law', 'https://en.wikipedia.org/wiki/Beer%E2%80%93Lambert_law'],
      src: "arati_vision/camera_node.py · CAMERA_PROFILES['pi_forward']", state: 'bench' },
    { n: 'the mailbox', num: '16.9', unit: 'ms', lab: 'staleness, newest frame wins', ms: 0,
      title: 'A queue would hand over the past',
      body: 'The obvious design is a queue: every frame waits its turn. It is also wrong — a full queue holds the <em>oldest</em> frames, so the detector was looking at <b>396 ms</b> ago. Keep exactly one slot and overwrite it, and staleness falls to <b>16.9 ms</b>: slower publishing, fresher detections.',
      theory: 'Little’s law fixes this with no measurement at all: the average wait through a queue is its length divided by the rate, <span class="num">W = L / λ</span>. A four-deep queue at 30 frames a second <em>is</em> 133 ms of age, by arithmetic. The only way to make a queue fresh is to stop having one.',
      cite: ['Little, 1961 — a proof for L = λW', 'https://doi.org/10.1287/opre.9.3.383'],
      src: 'arati_vision/cameras/v4l2_mailbox.py', state: 'bench' },
    { n: 'the chip', num: '10.20', unit: 'ms', lab: 'letterbox + infer + decode', ms: 10.2,
      msNote: 'measured on the chip',
      title: 'A chip that only multiplies',
      body: 'The Hailo-8 does one thing: multiply the numbers a neural network is made of, fast, at a few watts. Letterbox <b>0.65 ms</b>, inference <b>9.54 ms</b>, decode <b>0.02 ms</b> — <b>98.0</b> frames a second, against the vendor’s own 97.9 for the bare chip. The decode stayed in the quantised domain rather than converting to floats: 31.5 ms became 0.93 ms, bit for bit identical.',
      theory: 'It is integer arithmetic all the way down. Weights and activations are affine-mapped to 8-bit integers, so a multiply-accumulate is an integer operation and the hardware can be a fixed array of them. The cost is precision you must train for; the gain is an order of magnitude in energy per multiply.',
      cite: ['Jacob et al., 2017 — integer-arithmetic-only inference', 'https://arxiv.org/abs/1712.05877'],
      src: 'arati_vision/detector_node.py · perception/hailo-vision.md', state: 'bench' },
    { n: 'the graph', num: '53.9', unit: 'Hz', lab: 'detections, through ROS', ms: 0,
      title: 'Two rates, not yet one cost',
      body: 'Standalone the detector runs at <b>99.0 Hz</b>. Through the ROS graph — serialise, publish, deliver — the rest of the vehicle saw <b>53.9</b>, but in an older run on another model. The gap is probably the cost of handing a result to another process; until one run measures both on one model, it is not a measured cost.',
      theory: 'ROS 2 publishes over DDS, and the measured cost of that hop is not noise — it is the dominant term for small, frequent messages, and it grows with the number of subscribers. Knowing the shape of that curve is why the vehicle publishes detections once and lets consumers filter, rather than publishing per-consumer.',
      cite: ['Maruyama et al., 2016 — exploring the performance of ROS 2', 'https://doi.org/10.1145/2968478.2968502'],
      src: 'arati_vision/detector_node.py → /arati/detections', state: 'bench' },
    { n: 'the lock', num: '175', unit: 'frames', lab: 'held with the detector blind', ms: 0,
      title: 'The target does not blink. The detector does.',
      body: 'Across <b>71</b> real gaps in real footage the median blink was <b>0.155 s</b> and the worst was <b>4.00 s</b>. So the thing control follows is not the detection — it is a lock that climbs down a ladder: live box, then tracker coast, then a geometric anchor matched against image structure, and finally a refusal said out loud.',
      theory: 'This is tracking-by-detection: predict where the target should be with a motion model, associate the new detections to the predictions, and coast on the prediction when nothing associates. SORT is the minimal published form of it — a Kalman filter and an assignment step — and the reason it is only a ladder rung here is that its prediction is trusted for a <em>measured</em> number of frames, not indefinitely.',
      cite: ['Bewley et al., 2016 — Simple Online and Realtime Tracking', 'https://arxiv.org/abs/1602.00763'],
      src: 'arati_vision/lock_node.py · test/test_anchor.py:13', state: 'bench' },
    { n: 'the decision', num: '49.86', unit: 'Hz', lab: 'vision loop, 0.00 % late ticks', ms: 0,
      title: 'Pixels become a demand',
      body: 'Now the Pi thinks. The vision verb reads the target’s signed pixel offset from frame centre and turns it into a lateral and a yaw demand, fifty times a second — soaked for 90 s at <b>49.86 Hz</b> with not one late tick.',
      theory: 'The loop is proportional with a deadband: push in proportion to the error, do nothing inside the noise floor. The deadband is not laziness — a proportional term acting on noise is a vehicle that never settles. The classical treatment of why the gain, the delay and the deadband must be chosen together is Åström and Murray, which is free.',
      cite: ['Åström & Murray — Feedback Systems (free)', 'https://www.cds.caltech.edu/~murray/amwiki/index.php/Main_Page'],
      src: 'arati_control/vision_verbs.py · motion_rates.py:32', state: 'bench' },
    { n: 'the cable', num: '21.0', unit: '%', lab: 'of the link, measured today', ms: 0,
      title: 'One cable, and how full it is',
      body: 'The demand crosses a single USB-C cable as a MAVLink <code>MANUAL_CONTROL</code> frame, in DEPTH_HOLD — STABILIZE plus the board&#39;s pressure loop, so the hull keeps its depth while vision steers it. Read off the board on 2026-09-22 the link runs at <b>21.0 %</b> of its 11,520 bytes a second. The bar this project ships against is 60 %.',
      theory: 'A serial link is a queue with a service rate, so the same law as the mailbox applies — and the wait does not grow gently. Above about 70 % utilisation the expected delay climbs as <span class="num">ρ/(1−ρ)</span>, which is why headroom, not bandwidth, is the number worth quoting.',
      cite: ['Kleinrock — queueing theory (M/M/1 delay)', 'https://en.wikipedia.org/wiki/M/M/1_queue'],
      src: 'arati_control/fc/srot_fc.py:711 · manual()', state: 'bench' },
    { n: 'the board', num: '500', unit: 'Hz', lab: 'one pass every 2 ms', ms: 0,
      title: 'Two milliseconds, for ever',
      body: 'On the other end, core 1 of an ESP32 does three things and nothing else: read the sensors, run the control loop, drive the motors. It holds attitude and heading itself and adds our demand on top — about <b>10</b> corrections for every command we stream at 50 Hz.',
      theory: 'Two separate results say this rate is the right shape. Sampling says a loop can only answer disturbances up to half its rate, so 500 Hz buys authority to 250; scheduling says a fixed set of periodic tasks on one core is schedulable under rate-monotonic priorities up to a utilisation bound. Together they are the argument for a core that runs three jobs and refuses everything else.',
      cite: ['Liu & Layland, 1973 — hard-real-time scheduling', 'https://doi.org/10.1145/321738.321743'],
      src: 'Hengla (firmware) · src/control/attitude.*', state: 'bench' },
    { n: 'the mixer', num: '7', unit: 'thrusters', lab: 'on the final hull', ms: 0,
      title: 'Six wishes, seven thrusters',
      body: 'Surge, sway, heave, roll, pitch, yaw become one command per thruster through a fixed matrix. The honest part: the firmware still mixes for <b>eight</b> vectored T200s, a matrix from the old Dubomini vehicle. The Arati hull has <b>seven</b>, all in the CAD: four tunnels, one axial unit and a roll thruster on each side, so every axis is actuated. A geometry-driven mixer, where the seven are seven rows of a table, is open as a firmware pull request.',
      theory: 'Allocation is the pseudo-inverse of the thruster configuration matrix — the least-norm set of thrusts that produces the demanded wrench. It is exact only while every thruster is inside its limit; past that the answer must be scaled, not clipped, or the direction of the result changes. That distinction has its own figure further up this page.',
      cite: ['Fossen — Handbook of Marine Craft Hydrodynamics', 'https://doi.org/10.1002/9781119994138'],
      src: 'Hengla · src/control/mixer.h · docs/THRUSTER_MAP.md', state: 'blocked' },
    { n: 'thrust', num: '0', unit: 'N', lab: 'measured, ever', ms: 0,
      title: 'And here the measuring stops',
      body: 'Bidirectional DShot sends each ESC its command and brings back the RPM it actually reached, so a motor can answer. And here the journey stops being measured: no thrusters are attached. <b>958 of 958</b> recorded ESC frames read exactly zero with nothing plugged in — which is also the proof that counting messages is not a health check.',
      theory: 'What a propeller does to water is momentum theory: thrust is the rate at which momentum is added to the flow, so it goes with the square of the rotational speed and the fourth power of the diameter. Every one of those terms is a measurement this vehicle has never taken, and the figure says <span class="num">0 N</span> rather than a number from a datasheet.',
      cite: ['Momentum (actuator-disk) theory', 'https://en.wikipedia.org/wiki/Momentum_theory'],
      src: 'RP2350 · bidirectional DShot · measured-bars.md §25', state: 'blocked' }
  ];

  var cur = 0, playing = !reduce, t0 = performance.now(), raf = 0;
  var el = {
    name: document.getElementById('t-name'), num: document.getElementById('t-num'),
    unit: document.getElementById('t-unit'), lab: document.getElementById('t-lab'),
    title: document.getElementById('t-title'), body: document.getElementById('t-body'),
    theory: document.getElementById('t-theory'), cite: document.getElementById('t-cite'),
    src: document.getElementById('t-src'), state: document.getElementById('t-state'),
    list: document.getElementById('tlist'), bar: document.getElementById('tbar'),
    play: document.getElementById('t-play')
  };

  /* the budget strip: only the stages with a measured millisecond cost can be
     drawn to scale, and the rest are marked as what they are */
  var msTotal = S.reduce(function(a, s){ return a + s.ms; }, 0);
  el.bar.innerHTML = S.map(function(s, i){
    var w = s.ms ? (s.ms / msTotal * 100) : null;
    return '<button role="tab" data-i="' + i + '" style="' +
      (w ? 'flex:' + w.toFixed(2) : 'flex:0 0 26px') + '" title="' +
      s.n + (s.ms ? ' — ' + s.ms + ' ms, ' + s.msNote : ' — downstream of the 18.0 ms path') + '"' +
      (s.ms ? '' : ' class="nom"') + '><span>' + ('0' + (i + 1)).slice(-2) + '</span></button>';
  }).join('');
  el.list.innerHTML = S.map(function(s, i){
    return '<li><button role="tab" data-i="' + i + '"><span class="n">' +
      ('0' + (i + 1)).slice(-2) + '</span><span class="t">' + s.n + '</span>' +
      '<span class="v">' + s.num + '<u>' + s.unit + '</u></span></button></li>';
  }).join('');
  var tabs = [].slice.call(document.querySelectorAll('#tbar [data-i], #tlist [data-i]'));

  function show(i){
    cur = (i + S.length) % S.length;
    var s = S[cur];
    el.name.textContent = ('0' + (cur + 1)).slice(-2) + ' · ' + s.n;
    el.num.textContent = s.num; el.unit.textContent = s.unit; el.lab.textContent = s.lab;
    el.title.textContent = s.title;
    el.body.innerHTML = s.body;
    el.theory.innerHTML = s.theory;
    el.cite.textContent = s.cite[0]; el.cite.href = s.cite[1];
    el.src.textContent = s.src;
    el.state.textContent = s.state; el.state.className = 'st ' + s.state;
    tabs.forEach(function(b){
      var on = +b.dataset.i === cur;
      b.classList.toggle('on', on);
      b.setAttribute('aria-selected', on ? 'true' : 'false');
    });
    t0 = performance.now();
  }

  // ── the ten animations. One switch, one clock, no libraries.
  function bg(){ ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H); }
  function txt(s, x, y, col, size, weight){
    ctx.fillStyle = col || INK3;
    ctx.font = (weight || 400) + ' ' + (size || 11) + 'px ui-monospace, monospace';
    ctx.fillText(s, x, y);
  }
  function rr(x, y, w, h, r){
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(x, y, w, h, r); else ctx.rect(x, y, w, h);
  }

  function drawLight(t){
    // photons fall through water into a sensor grid; red is eaten first
    var cols = 26, rows = 12, cw = 15, ch = 15, ox = 300, oy = 120;
    txt('WATER', 40, 40, INK3, 11, 700); txt('FLAT PORT', 220, 40, INK3, 11, 700);
    txt('SENSOR — a grid of numbers', ox, 40, INK3, 11, 700);
    for (var i = 0; i < 46; i++){
      // a cheap hash, so the field looks scattered rather than swept
      var seed = ((i * 2654435761) % 4294967296) / 4294967296;
      var lane = ((i * 7919) % 97) / 97;
      var p = ((t / 2600) + seed) % 1;
      var y = 70 + lane * 300;
      var x = 30 + p * 240;
      var alive = Math.max(0, 1 - p * (0.45 + (seed % 7) / 12));   // absorption
      ctx.strokeStyle = (seed % 3 === 0 ? 'rgba(255,60,40,' : (seed % 3 === 1 ? 'rgba(90,220,140,' : 'rgba(90,160,255,'))
        + (alive * 0.9).toFixed(2) + ')';
      ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + 16, y); ctx.stroke();
    }
    // the port, and the bend
    ctx.strokeStyle = 'rgba(255,255,255,.22)'; ctx.lineWidth = 3;
    ctx.beginPath(); ctx.moveTo(276, 50); ctx.lineTo(276, 380); ctx.stroke();
    // the grid, filling as the exposure integrates
    var fill = ((t / 1400) % 1);
    for (var r = 0; r < rows; r++) for (var c = 0; c < cols; c++){
      var k = (r * cols + c) / (rows * cols);
      var lit = k < fill;
      var v = lit ? (0.10 + 0.5 * ((r * 7 + c * 13) % 10) / 10) : 0.04;
      ctx.fillStyle = 'rgba(160,200,255,' + v.toFixed(2) + ')';
      ctx.fillRect(ox + c * cw, oy + r * ch, cw - 2, ch - 2);
    }
    txt('exposure ' + (fill * 33).toFixed(0) + ' ms of 33', ox, oy + rows * ch + 24, INK3, 11);
    txt('asked 60 Hz · got 30.18', ox + 300, oy + rows * ch + 24, RED, 11, 700);
  }

  function drawMailbox(t){
    // a queue hands over the oldest frame; a mailbox keeps the newest
    var p = (t / 2400) % 1;
    txt('A QUEUE — four deep', 60, 60, INK3, 11, 700);
    txt('A MAILBOX — one slot, overwritten', 60, 240, INK3, 11, 700);
    for (var q = 0; q < 4; q++){
      var age = ((p * 4 + q) % 4);
      rr(70 + q * 92, 80, 80, 64, 8);
      ctx.fillStyle = 'rgba(255,255,255,.05)'; ctx.fill();
      ctx.strokeStyle = q === 3 ? RED : 'rgba(255,255,255,.18)'; ctx.lineWidth = 1.5; ctx.stroke();
      txt((age * 33).toFixed(0) + ' ms old', 82 + q * 92, 116, q === 3 ? RED : INK3, 11);
    }
    ctx.strokeStyle = RED; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(430, 112); ctx.lineTo(470, 112); ctx.stroke();
    txt('the detector reads THIS one — 396 ms of past', 480, 116, RED, 12, 700);
    rr(70, 260, 80, 64, 8); ctx.fillStyle = 'rgba(63,217,138,.14)'; ctx.fill();
    ctx.strokeStyle = GREEN; ctx.lineWidth = 1.5; ctx.stroke();
    txt((16.9).toFixed(1) + ' ms', 86, 296, GREEN, 12, 700);
    ctx.strokeStyle = GREEN; ctx.beginPath(); ctx.moveTo(160, 292); ctx.lineTo(200, 292); ctx.stroke();
    txt('the detector reads the newest frame there is', 210, 296, GREEN, 12, 700);
    // frames arriving and being dropped
    for (var i = 0; i < 6; i++){
      var fp = ((t / 1200) + i / 6) % 1;
      var x = 70 + fp * 700, drop = fp > 0.45;
      ctx.fillStyle = drop ? 'rgba(255,255,255,.10)' : 'rgba(63,217,138,.55)';
      ctx.fillRect(x, 360, 12, 12);
      if (drop && i % 2 === 0) txt('dropped', x - 6, 390, 'rgba(255,255,255,.25)', 9);
    }
    txt('frames nobody had time for are dropped, not queued', 70, 344, INK3, 11);
  }

  function drawChip(t){
    // an int8 systolic array: rows of MACs lighting as the layer sweeps
    var n = 16, cw = 18, ox = 70, oy = 90;
    txt('8-BIT MULTIPLY-ACCUMULATE ARRAY', ox, 60, INK3, 11, 700);
    var sweep = ((t / 1800) % 1) * n;
    for (var r = 0; r < n; r++) for (var c = 0; c < n; c++){
      var d = Math.abs(r - sweep);
      var v = d < 1.4 ? 0.85 - d * 0.5 : 0.05;
      ctx.fillStyle = 'rgba(139,124,255,' + v.toFixed(2) + ')';
      ctx.fillRect(ox + c * cw, oy + r * cw, cw - 3, cw - 3);
    }
    txt('int8 in · int32 accumulate · requantise out', ox, oy + n * cw + 22, INK3, 11);
    // the three costs, to scale
    var bx = 460, bw = 430;
    var parts = [['letterbox', 0.65, SEA], ['inference', 9.54, VIOLET], ['decode', 0.02, GREEN]];
    txt('10.20 ms A FRAME', bx, 60, INK3, 11, 700);
    var x = bx;
    parts.forEach(function(pp){
      var w = pp[1] / 10.21 * bw;
      ctx.fillStyle = pp[2]; ctx.fillRect(x, 80, Math.max(2, w - 2), 26);
      x += w;
    });
    parts.forEach(function(pp, i){
      txt(pp[0] + '  ' + pp[1] + ' ms', bx, 132 + i * 20, pp[2], 11.5, 700);
    });
    txt('98.0 frames a second through our own pipeline;', bx, 206, INK, 12);
    txt('the vendor measures 97.9 for the bare chip.', bx, 226, INK, 12);
    txt('decode stayed in the quantised domain:', bx, 258, INK3, 11);
    txt('31.5 ms → 0.93 ms, bit for bit identical', bx, 276, GREEN, 11.5, 700);
  }

  function drawGraph(t){
    // one detection hopping three processes, and the rate it costs
    var nodes = [['detector', 120], ['DDS', 420], ['the vehicle', 760]];
    nodes.forEach(function(nd){
      rr(nd[1] - 70, 150, 140, 70, 12);
      ctx.fillStyle = 'rgba(255,255,255,.04)'; ctx.fill();
      ctx.strokeStyle = 'rgba(255,255,255,.18)'; ctx.stroke();
      txt(nd[0], nd[1] - 52, 190, INK, 12, 700);
    });
    var p = (t / 1600) % 1;
    for (var k = 0; k < 3; k++){
      var pp = (p + k / 3) % 1;
      var x = 120 + pp * 640;
      ctx.beginPath(); ctx.arc(x, 185, 6, 0, 6.3);
      ctx.fillStyle = pp < 0.45 ? GREEN : SEA; ctx.fill();
    }
    ctx.strokeStyle = 'rgba(255,255,255,.12)'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(190, 185); ctx.lineTo(350, 185);
    ctx.moveTo(490, 185); ctx.lineTo(690, 185); ctx.stroke();
    txt('serialise', 230, 170, INK3, 10); txt('deliver', 560, 170, INK3, 10);
    // the two rates
    txt('99.0 Hz standalone', 120, 290, INK3, 12);
    ctx.fillStyle = 'rgba(255,255,255,.10)'; ctx.fillRect(120, 300, 640, 12);
    txt('53.9 Hz through the graph', 120, 342, RED, 12, 700);
    ctx.fillStyle = RED; ctx.fillRect(120, 352, 640 * (53.9 / 99.0), 12);
    txt('two runs, two models: what the hop costs is still owed',
        120, 392, INK3, 11);
  }

  function drawLock(t){
    // the ladder: box → coast → anchor → refusal, against a real gap
    var gap = ((t / 5200) % 1);
    var rung = gap < 0.35 ? 0 : gap < 0.6 ? 1 : gap < 0.85 ? 2 : 3;
    var names = ['live box', 'tracker coast', 'geometric anchor', 'LOST — said out loud'];
    var cols = [GREEN, SEA, VIOLET, RED];
    txt('THE DETECTOR’S VIEW', 70, 50, INK3, 11, 700);
    // frame with a target that blinks
    ctx.strokeStyle = 'rgba(255,255,255,.14)'; ctx.lineWidth = 1.5;
    ctx.strokeRect(70, 70, 380, 260);
    var tx = 200 + Math.sin(t / 1400) * 90, ty = 170 + Math.cos(t / 1900) * 50;
    if (rung === 0){
      ctx.strokeStyle = GREEN; ctx.lineWidth = 2; ctx.strokeRect(tx, ty, 90, 70);
      txt('gate 0.93', tx, ty - 8, GREEN, 11, 700);
    } else {
      ctx.setLineDash([4, 4]); ctx.strokeStyle = cols[rung]; ctx.lineWidth = 2;
      ctx.strokeRect(tx, ty, 90, 70); ctx.setLineDash([]);
      txt(rung === 3 ? 'nothing' : 'predicted', tx, ty - 8, cols[rung], 11, 700);
    }
    txt('no detection for ' + (gap * 4).toFixed(2) + ' s', 70, 352, rung ? RED : INK3, 11.5, 700);
    // the ladder
    txt('THE LADDER', 520, 50, INK3, 11, 700);
    names.forEach(function(nm, i){
      var y = 90 + i * 60, on = i === rung, past = i < rung;
      rr(520, y, 360, 46, 10);
      ctx.fillStyle = on ? 'rgba(255,255,255,.07)' : 'rgba(255,255,255,.02)'; ctx.fill();
      ctx.strokeStyle = on ? cols[i] : past ? 'rgba(255,255,255,.16)' : 'rgba(255,255,255,.08)';
      ctx.lineWidth = on ? 2 : 1; ctx.stroke();
      txt(nm, 540, y + 28, on ? cols[i] : INK3, 12.5, on ? 700 : 400);
      txt(['0.20 s', '0.65 s', '2.42 s', 'beyond'][i], 810, y + 28, INK3, 10.5);
    });
    txt('rungs sized against 71 real gaps: p50 0.155 s, p90 0.651, max 4.00',
        520, 352, INK3, 10.5);
  }

  function drawDecision(t){
    // pixel offset → lateral + yaw demand, with the deadband drawn
    var cx = 300, cy = 200;
    ctx.strokeStyle = 'rgba(255,255,255,.14)'; ctx.strokeRect(80, 70, 440, 260);
    ctx.setLineDash([3, 4]); ctx.strokeStyle = 'rgba(255,255,255,.2)';
    ctx.beginPath(); ctx.moveTo(cx, 70); ctx.lineTo(cx, 330); ctx.stroke(); ctx.setLineDash([]);
    var off = Math.sin(t / 1500) * 150;
    var dead = Math.abs(off) < 26;
    ctx.fillStyle = 'rgba(255,255,255,.04)'; ctx.fillRect(cx - 26, 70, 52, 260);
    txt('deadband', cx - 24, 88, INK3, 9.5);
    ctx.strokeStyle = dead ? INK3 : RED; ctx.lineWidth = 2;
    ctx.strokeRect(cx + off - 45, cy - 35, 90, 70);
    ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + off, cy); ctx.stroke();
    txt('x_px = ' + (off).toFixed(0), cx + off - 40, cy - 46, dead ? INK3 : RED, 11.5, 700);
    // the demand
    txt('THE DEMAND IT PRODUCES', 570, 50, INK3, 11, 700);
    [['lateral', dead ? 0 : off / 150], ['yaw', dead ? 0 : off / 190]].forEach(function(d, i){
      var y = 110 + i * 70;
      txt(d[0], 570, y - 10, INK3, 11);
      ctx.fillStyle = 'rgba(255,255,255,.07)'; ctx.fillRect(570, y, 300, 14);
      ctx.fillStyle = d[1] === 0 ? INK3 : RED;
      var w = d[1] * 150;
      ctx.fillRect(720 + Math.min(0, w), y, Math.abs(w), 14);
      ctx.fillStyle = 'rgba(255,255,255,.3)'; ctx.fillRect(719, y - 4, 2, 22);
      txt(d[1].toFixed(2), 880, y + 12, d[1] === 0 ? INK3 : RED, 11, 700);
    });
    txt(dead ? 'inside the deadband — it does nothing, on purpose'
             : 'outside it — push, in proportion to the error', 570, 300, dead ? INK3 : INK, 12, 700);
    txt('50 times a second, 0.00 % late ticks over 90 s', 570, 326, INK3, 10.5);
  }

  function drawCable(t){
    // bytes down a pipe, the 60 % bar, the queueing cliff
    txt('ONE USB-C CABLE · 11,520 BYTES A SECOND', 70, 50, INK3, 11, 700);
    rr(70, 70, 820, 56, 12); ctx.fillStyle = 'rgba(255,255,255,.04)'; ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,.14)'; ctx.stroke();
    ctx.fillStyle = SEA; ctx.fillRect(74, 74, 812 * 0.21, 48);
    ctx.fillStyle = RED; ctx.fillRect(74 + 812 * 0.6, 68, 2, 60);
    // the label goes beside the fill, not inside it: at 21 % it does not fit
    txt('21.0 %', 86, 104, '#04121f', 13, 700);
    txt('measured on the board, 2026-09-22', 74 + 812 * 0.21 + 14, 104, INK3, 11.5);
    txt('60 %', 74 + 812 * 0.6 + 8, 62, RED, 10.5, 700);
    for (var i = 0; i < 30; i++){
      var p = ((t / 900) + i / 30) % 1;
      ctx.fillStyle = 'rgba(255,255,255,' + (0.5 - Math.abs(p - 0.5)).toFixed(2) + ')';
      ctx.fillRect(74 + p * 812 * 0.21, 84 + (i % 4) * 8, 5, 4);
    }
    // the cliff
    var gx = 70, gy = 340, gw = 820, gh = 170;
    ctx.strokeStyle = 'rgba(255,255,255,.12)';
    ctx.beginPath(); ctx.moveTo(gx, gy); ctx.lineTo(gx + gw, gy); ctx.stroke();
    ctx.beginPath();
    for (var k = 0; k <= 230; k++){
      var r = k / 250, w = r / (1 - r);
      var yy = gy - Math.min(gh, w * 26);
      k ? ctx.lineTo(gx + r * gw, yy) : ctx.moveTo(gx + r * gw, yy);
    }
    ctx.strokeStyle = 'rgba(255,255,255,.45)'; ctx.lineWidth = 2; ctx.stroke();
    ctx.beginPath(); ctx.arc(gx + 0.21 * gw, gy - Math.min(gh, (0.21 / 0.79) * 26), 6, 0, 6.3);
    ctx.fillStyle = GREEN; ctx.fill();
    txt('waiting grows as ρ/(1−ρ) — flat, then vertical', gx + 16, gy - gh + 16, INK3, 11);
    txt('utilisation', gx + gw / 2 - 26, gy + 20, INK3, 10.5);
  }

  function drawBoard(t){
    // the 500 Hz comb, and what one tick contains
    txt('CORE 1 · ONE PASS EVERY 2 MILLISECONDS', 70, 50, INK3, 11, 700);
    var y = 150;
    for (var i = 0; i < 40; i++){
      var x = 70 + i * 20.5;
      var on = ((t / 60) | 0) % 40 === i;
      ctx.strokeStyle = on ? RED : 'rgba(255,255,255,.18)';
      ctx.lineWidth = on ? 3 : 1.5;
      ctx.beginPath(); ctx.moveTo(x, y - 26); ctx.lineTo(x, y + 26); ctx.stroke();
    }
    txt('sensors → control → DShot, every tick, nothing else on this core', 70, 210, INK, 12);
    // our commands, 10x slower
    var y2 = 300;
    for (var j = 0; j < 40; j++){
      if (j % 10 !== 0) continue;
      var x2 = 70 + j * 20.5;
      ctx.strokeStyle = SEA; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(x2, y2 - 20); ctx.lineTo(x2, y2 + 20); ctx.stroke();
    }
    ctx.strokeStyle = 'rgba(90,160,255,.3)'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(70, y2); ctx.lineTo(890, y2); ctx.stroke();
    txt('our demand, 50 Hz — 10 board corrections between any two of them',
        70, 350, SEA, 12, 700);
    txt('sampling: a loop answers disturbances to half its rate — 250 Hz of authority',
        70, 388, INK3, 11);
  }

  function drawMixer(t){
    // six axes into thrusters, and the two answers about how many
    var axes = ['surge', 'sway', 'heave', 'roll', 'pitch', 'yaw'];
    txt('SIX AXES', 70, 50, INK3, 11, 700);
    axes.forEach(function(a, i){
      var y = 80 + i * 48, v = Math.sin(t / 1100 + i);
      txt(a, 70, y + 14, INK3, 11.5, 700);
      ctx.fillStyle = 'rgba(255,255,255,.06)'; ctx.fillRect(140, y, 120, 12);
      ctx.fillStyle = SEA;
      ctx.fillRect(200 + Math.min(0, v * 58), y, Math.abs(v * 58), 12);
    });
    // seven: four tunnels, the axial unit, and the roll pair outside the body
    txt('SEVEN THRUSTERS · THE FINAL HULL', 430, 50, INK3, 11, 700);
    var pos = [[520, 150, 'VERT'], [520, 260, 'LAT'], [760, 150, 'VERT'], [760, 260, 'LAT'], [860, 205, 'AXIAL'],
               [640, 96, 'ROLL'], [640, 314, 'ROLL']];
    ctx.strokeStyle = 'rgba(255,255,255,.16)'; ctx.lineWidth = 1.5;
    rr(470, 120, 430, 170, 85); ctx.stroke();
    pos.forEach(function(pp, i){
      var v = Math.abs(Math.sin(t / 1100 + i * 0.7));
      var r = i === 4 ? 16 : i > 4 ? 18 : 26, red = i % 2 && i < 5;
      ctx.beginPath(); ctx.arc(pp[0], pp[1], r, 0, 6.3);
      ctx.strokeStyle = red ? RED : SEA; ctx.lineWidth = 2; ctx.stroke();
      ctx.beginPath(); ctx.arc(pp[0], pp[1], (r - 2) * v, 0, 6.3);
      ctx.fillStyle = (red ? 'rgba(255,42,20,' : 'rgba(90,160,255,') + (0.10 + v * 0.3).toFixed(2) + ')';
      ctx.fill();
      if (i > 4) txt(pp[2], pp[0] + 26, pp[1] + 4, INK3, 9.5);
      else txt(pp[2], pp[0] - 16, pp[1] + (i === 4 ? 34 : 46), INK3, 9.5);
    });
    txt('the firmware mixes for EIGHT vectored T200s. Both are true of something;', 430, 356, AMBER, 11.5, 700);
    txt('they are not true of the same vehicle.', 430, 376, AMBER, 11.5, 700);
    txt('allocation is a pseudo-inverse — and past a limit it must be scaled, not clipped',
        430, 404, INK3, 10.5);
  }

  function drawThrust(t){
    // a propeller that does not turn, and the 958 zeros
    var cx = 260, cy = 200;
    ctx.strokeStyle = 'rgba(255,255,255,.16)'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(cx, cy, 90, 0, 6.3); ctx.stroke();
    ctx.save(); ctx.translate(cx, cy);
    for (var b = 0; b < 4; b++){
      ctx.rotate(Math.PI / 2);
      ctx.fillStyle = 'rgba(255,255,255,.10)';
      rr(-7, -78, 14, 62, 7); ctx.fill();
    }
    ctx.restore();
    ctx.beginPath(); ctx.arc(cx, cy, 13, 0, 6.3); ctx.fillStyle = 'rgba(255,255,255,.18)'; ctx.fill();
    txt('0 RPM · NOTHING ATTACHED', cx - 92, cy + 130, RED, 12, 700);
    // 958 zeros
    txt('958 RECORDED ESC FRAMES', 470, 50, INK3, 11, 700);
    for (var i = 0; i < 480; i++){
      var x = 470 + (i % 40) * 10.6, y = 70 + ((i / 40) | 0) * 12;
      ctx.fillStyle = 'rgba(255,255,255,.14)';
      ctx.font = '9px ui-monospace, monospace';
      ctx.fillText('0', x, y);
    }
    txt('every one of them exactly zero — which is why a message count', 470, 236, INK, 11.5);
    txt('can never prove a thruster is alive', 470, 254, INK, 11.5);
    txt('thrust goes as the square of rotational speed and the fourth power', 470, 300, INK3, 10.5);
    txt('of diameter. Every term is a measurement this vehicle has not taken.', 470, 318, INK3, 10.5);
    txt('so the figure says 0 N, not a datasheet number.', 470, 344, RED, 11.5, 700);
  }

  var DRAW = [drawLight, drawMailbox, drawChip, drawGraph, drawLock,
              drawDecision, drawCable, drawBoard, drawMixer, drawThrust];

  function frame(now){
    bg();
    DRAW[cur](reduce ? 1200 : now);
    if (playing && !reduce && now - t0 > 9000) show(cur + 1);
    raf = requestAnimationFrame(frame);
  }

  tabs.forEach(function(b){
    b.addEventListener('click', function(){ show(+b.dataset.i); playing = false; setPlay(); });
  });
  function setPlay(){
    el.play.textContent = playing ? 'pause' : 'play';
    el.play.setAttribute('aria-pressed', playing ? 'true' : 'false');
  }
  el.play.addEventListener('click', function(){ playing = !playing; t0 = performance.now(); setPlay(); });
  document.getElementById('t-prev').addEventListener('click', function(){ show(cur - 1); playing = false; setPlay(); });
  document.getElementById('t-next').addEventListener('click', function(){ show(cur + 1); playing = false; setPlay(); });
  cv.addEventListener('click', function(){ show(cur + 1); playing = false; setPlay(); });

  show(0); setPlay();
  if ('IntersectionObserver' in window){
    new IntersectionObserver(function(es){
      if (es[0].isIntersecting && !raf) raf = requestAnimationFrame(frame);
      else if (!es[0].isIntersecting && raf){ cancelAnimationFrame(raf); raf = 0; }
    }, { threshold: 0.04 }).observe(cv);
  } else { raf = requestAnimationFrame(frame); }
})();

(function(){
  /* INSIDE ITS HEAD -- one run, three panes, one clock.

     Left: the forward camera as the detector sees it. Middle: what the vehicle
     believes -- its own position, the course it was told about, and how sure it
     is. Right: the demand that comes out, the verb in flight and the budget.

     The simulation is honest about its own nature: the vehicle's motion is a toy
     integrator, but every RATE, the detection-gap distribution (71 recorded
     gaps: p50 0.155 s, p90 0.651, max 4.00), the lock ladder's rungs, the
     50 Hz vision loop and the five outcome words are the measured, shipped
     ones. The narration is restricted to fields the code actually has. */
  var cv = document.getElementById('brain-cv');
  if (!cv) return;
  var ctx = cv.getContext('2d'), DPR = Math.min(2, devicePixelRatio || 1);
  var W = 1140, H = 470;
  cv.width = W * DPR; cv.height = H * DPR; ctx.scale(DPR, DPR);
  var reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  var css = getComputedStyle(document.documentElement);
  var RED = css.getPropertyValue('--signal').trim() || '#ff2a14',
      SEA = css.getPropertyValue('--medium-text').trim() || '#5aa0ff',
      INK = css.getPropertyValue('--ink').trim() || '#e4e8ef',
      INK3 = css.getPropertyValue('--ink-3').trim() || '#7b8598',
      SUNK = css.getPropertyValue('--s-sunk').trim() || '#04060b';
  var GREEN = '#3fd98a', VIOLET = '#8b7cff', AMBER = '#e0b341';

  /* the course, in metres, as a mission would carry it: a prior, not a truth */
  var TASKS = [
    { key: 'gate',    label: 'the gate',     at: [0, 6],     verb: 'vision.align → move_forward', budget: 12 },
    { key: 'slalom',  label: 'the slalom',   at: [3.2, 11],  verb: 'vision.align → move_left',    budget: 14 },
    { key: 'bins',    label: 'the bins',     at: [-2.4, 16], verb: 'vision.align → fire(1)',      budget: 16 },
    { key: 'torpedo', label: 'the torpedo board', at: [2.6, 21], verb: 'vision.align → fire(2)',  budget: 18 },
    { key: 'octagon', label: 'the octagon',  at: [0, 26],    verb: 'surface',                     budget: 10 }
  ];
  var steps = document.getElementById('brain-steps');
  steps.innerHTML = '<li><button role="tab" data-s="-1"><span class="n">00</span>' +
    '<span class="t">arm</span></button></li>' + TASKS.map(function(t, i){
      return '<li><button role="tab" data-s="' + i + '"><span class="n">' +
        ('0' + (i + 1)).slice(-2) + '</span><span class="t">' + t.label + '</span></button></li>';
    }).join('');
  var stepBtns = [].slice.call(steps.querySelectorAll('[data-s]'));

  var say = document.getElementById('brain-say');
  var playBtn = document.getElementById('brain-play');
  var speedEl = document.getElementById('brain-speed');
  var speedOut = document.getElementById('brain-speed-o');

  var st, playing = !reduce, last = 0, raf = 0;

  function reset(from){
    st = {
      t: 0, task: from === undefined ? -1 : from, phase: 'arm', phaseT: 0,
      x: 0, y: 0, hdg: 0,                  // truth
      bx: 0, by: 0, drift: 0,              // belief
      seen: false, gap: 0, nextGap: 1.2, rung: 0, xpx: 0, lostFor: 0,
      lat: 0, yaw: 0, fwd: 0, spent: 0, fired: 0, done: [], outcome: '',
      line: 'Armed. Firmware revision accepted, barometer read, kill switch clear. Nothing is commanded until a verb asks for it.'
    };
    if (from !== undefined && from >= 0){
      // jump: put the vehicle just short of that task
      var tk = TASKS[from];
      st.task = from; st.phase = 'search';
      st.x = tk.at[0] * 0.4; st.y = Math.max(0, tk.at[1] - 3.2);
      st.bx = st.x; st.by = st.y;
      st.done = TASKS.slice(0, from).map(function(t){ return t.key; });
      st.spent = TASKS.slice(0, from).reduce(function(a, t){ return a + t.budget; }, 0);
      // the narration must follow the jump, or it keeps saying "armed"
      st.line = 'Looking for ' + tk.label + '. I have a prior for where it should be, and a prior is not a sighting.';
    }
  }
  reset();

  /* the gap distribution, sampled by its own quantiles rather than a guess */
  function drawGap(){
    var r = Math.random();
    return r < 0.5 ? 0.06 + Math.random() * 0.12
         : r < 0.9 ? 0.155 + Math.random() * 0.5
         : r < 0.99 ? 0.65 + Math.random() * 1.7
                    : 2.4 + Math.random() * 1.6;
  }

  function step(dt){
    st.t += dt; st.phaseT += dt;
    var tk = TASKS[Math.max(0, st.task)];

    // ── the detector blinks on the real distribution
    if (st.gap > 0){
      st.gap -= dt; st.seen = false; st.lostFor += dt;
      if (st.gap <= 0){ st.seen = true; st.lostFor = 0; st.rung = 0; }
    } else {
      st.seen = true;
      st.nextGap -= dt;
      if (st.nextGap <= 0){ st.gap = drawGap(); st.nextGap = 0.8 + Math.random() * 1.6; }
    }
    // the ladder: which rung the lock is on, by measured dwell
    st.rung = st.lostFor === 0 ? 0 : st.lostFor < 0.20 ? 1 : st.lostFor < 0.65 ? 2
            : st.lostFor < 2.42 ? 3 : 4;

    if (st.phase === 'arm'){
      if (st.phaseT > 2.2){ st.phase = 'search'; st.phaseT = 0; st.task = 0;
        st.line = 'Looking for the gate. I have a prior for where it should be, and a prior is not a sighting.'; }
      return;
    }

    // ── where the target is, relative to the hull
    var dx = tk.at[0] - st.x, dy = tk.at[1] - st.y;
    var range = Math.hypot(dx, dy);
    var bearing = Math.atan2(dx, Math.max(0.2, dy));
    st.xpx = Math.max(-300, Math.min(300, bearing * 640));

    if (st.phase === 'search'){
      st.yaw = Math.sin(st.t * 1.1) * 0.5; st.fwd = 0.18; st.lat = 0;
      if (st.seen && Math.abs(bearing) < 0.5){
        st.phase = 'align'; st.phaseT = 0;
        st.line = 'I see ' + tk.label + '. It is ' + (st.xpx > 0 ? 'right' : 'left') +
                  ' of centre by ' + Math.abs(st.xpx).toFixed(0) + ' px; closing that is the whole job.';
      }
    } else if (st.phase === 'align'){
      var dead = Math.abs(st.xpx) < 24;
      st.lat = dead ? 0 : Math.max(-1, Math.min(1, -st.xpx / 220));
      st.yaw = dead ? 0 : Math.max(-1, Math.min(1, -st.xpx / 300));
      st.fwd = dead ? 0.42 : 0.2;
      if (st.rung >= 4){
        st.phase = 'lost'; st.phaseT = 0; st.outcome = 'LOST';
        st.line = 'The ladder ran out. ' + st.lostFor.toFixed(2) + ' s with no detection, no tracker and no anchor — I return LOST rather than invent a target.';
      } else if (dead && range < 1.1){
        st.phase = 'act'; st.phaseT = 0;
        st.line = tk.verb.indexOf('fire') >= 0
          ? 'Centred and holding. Firing channel ' + (tk.key === 'bins' ? '1' : '2') +
            ' — and the shot is gated on a NEW frame, not on the one that got me here.'
          : 'Centred and holding. Driving through on one SROT_MOVE; the board brakes it, not me.';
      }
    } else if (st.phase === 'lost'){
      st.lat = 0; st.yaw = 0.35; st.fwd = 0.1;
      if (st.phaseT > 2.0){ st.phase = 'search'; st.phaseT = 0; st.outcome = '';
        st.line = 'Searching again from where I actually am, not from where I hoped to be.'; }
    } else if (st.phase === 'act'){
      st.lat = 0; st.yaw = 0; st.fwd = 0.5;
      if (st.phaseT > 1.6){
        st.done.push(tk.key);
        if (tk.verb.indexOf('fire') >= 0) st.fired++;
        st.spent += tk.budget;
        st.outcome = 'ALIGNED';
        if (st.task >= TASKS.length - 1 || st.spent > 46){
          st.phase = 'end'; st.phaseT = 0;
          st.line = st.spent > 46 && st.task < TASKS.length - 1
            ? 'That is the budget. ' + (TASKS.length - 1 - st.task) + ' task(s) left unattempted on purpose — a run that tries everything scores less than a run that finishes something.'
            : 'Surfacing. Four tasks attempted, ' + st.fired + ' payload shots, every verb’s outcome in the scorecard.';
        } else {
          st.task++; st.phase = 'search'; st.phaseT = 0;
          st.line = 'Done with that one. Next: ' + TASKS[st.task].label + '.';
        }
      }
    } else if (st.phase === 'end'){
      st.lat = st.yaw = 0; st.fwd = 0;
    }

    // ── truth moves; belief integrates the same demand, but drifts while blind
    st.hdg += st.yaw * 0.9 * dt;
    st.x += Math.sin(st.hdg) * st.fwd * dt * 2.4;
    st.y += Math.cos(st.hdg) * st.fwd * dt * 2.4;
    st.bx += Math.sin(st.hdg + st.drift) * st.fwd * dt * 2.4;
    st.by += Math.cos(st.hdg + st.drift) * st.fwd * dt * 2.4;
    if (st.seen){ st.drift *= 0.94; st.bx += (st.x - st.bx) * 0.08; st.by += (st.y - st.by) * 0.08; }
    else st.drift += (Math.random() - 0.5) * 0.02 * dt * 10;

    chrome();
  }

  /* the HTML around the canvas -- which step is lit, and what it is saying.
     Called from step() AND from draw(), because a jump with nothing animating
     (reduced motion, or paused) must still leave the page describing the state
     it jumped to rather than the one it left. */
  function chrome(){
    stepBtns.forEach(function(b){
      var on = +b.dataset.s === st.task && st.phase !== 'arm';
      b.classList.toggle('on', on);
      b.classList.toggle('past', st.done.indexOf((TASKS[+b.dataset.s] || {}).key) >= 0);
    });
    say.textContent = st.line;
  }

  // ── drawing
  function panel(x, y, w, h, title){
    ctx.fillStyle = 'rgba(255,255,255,.02)';
    ctx.beginPath();
    ctx.roundRect ? ctx.roundRect(x, y, w, h, 12) : ctx.rect(x, y, w, h);
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,.10)'; ctx.lineWidth = 1; ctx.stroke();
    ctx.fillStyle = INK3; ctx.font = '700 10px ui-monospace, monospace';
    ctx.fillText(title, x + 14, y + 22);
  }
  function t(s, x, y, col, size, weight){
    ctx.fillStyle = col || INK3;
    ctx.font = (weight || 400) + ' ' + (size || 11) + 'px ui-monospace, monospace';
    ctx.fillText(s, x, y);
  }

  function draw(){
    chrome();
    ctx.clearRect(0, 0, W, H); ctx.fillStyle = SUNK; ctx.fillRect(0, 0, W, H);
    var tk = TASKS[Math.max(0, st.task)];

    // three EQUAL panes: 16 px margins, two 14 px gutters, the rest split three ways
    var PAD = 16, GAP = 14, PW = (W - PAD * 2 - GAP * 2) / 3;
    var px = PAD, py = PAD, pw = PW, ph = H - PAD * 2;
    panel(px, py, pw, ph, 'WHAT IT SEES · FORWARD CAMERA, 30.18 Hz');
    var fx = px + 18, fy = py + 42, fw = pw - 36, fh = 250;
    ctx.strokeStyle = 'rgba(255,255,255,.08)'; ctx.strokeRect(fx, fy, fw, fh);
    // a horizon and some water texture, so the frame is not empty
    for (var i = 0; i < 26; i++){
      var wy = fy + ((i * 37 + (st.t * 22)) % fh);
      ctx.fillStyle = 'rgba(90,160,255,.05)';
      ctx.fillRect(fx, wy, fw, 1);
    }
    ctx.setLineDash([3, 4]); ctx.strokeStyle = 'rgba(255,255,255,.18)';
    ctx.beginPath(); ctx.moveTo(fx + fw / 2, fy); ctx.lineTo(fx + fw / 2, fy + fh); ctx.stroke();
    ctx.setLineDash([]);
    if (st.phase !== 'arm' && st.phase !== 'end'){
      var bw = Math.max(26, 120 - Math.hypot(tk.at[0] - st.x, tk.at[1] - st.y) * 6);
      var bxp = fx + fw / 2 + st.xpx / 300 * (fw / 2 - 30) - bw / 2;
      var byp = fy + fh / 2 - bw / 2.6;
      if (st.rung === 0){
        ctx.strokeStyle = GREEN; ctx.lineWidth = 2; ctx.strokeRect(bxp, byp, bw, bw * 0.78);
        t(tk.key + '  0.9' + (3 + (((st.t * 3) | 0) % 5)), bxp, byp - 7, GREEN, 10.5, 700);
      } else if (st.rung < 4){
        ctx.setLineDash([4, 4]);
        ctx.strokeStyle = st.rung === 1 ? SEA : st.rung === 2 ? VIOLET : AMBER;
        ctx.lineWidth = 2; ctx.strokeRect(bxp, byp, bw, bw * 0.78); ctx.setLineDash([]);
        t(['', 'tracker coast', 'geometric anchor', 'anchor, fading'][st.rung],
          bxp, byp - 7, st.rung === 1 ? SEA : st.rung === 2 ? VIOLET : AMBER, 10.5, 700);
      } else {
        t('NOTHING — LOST', fx + fw / 2 - 48, fy + fh / 2, RED, 12, 700);
      }
      // the aim line: frame centre to the target, which IS the error
      ctx.strokeStyle = st.rung === 0 ? RED : 'rgba(255,42,20,.35)'; ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(fx + fw / 2, fy + fh / 2);
      ctx.lineTo(bxp + bw / 2, fy + fh / 2); ctx.stroke();
    }
    t(st.seen ? 'detection: fresh' : 'no detection for ' + st.lostFor.toFixed(2) + ' s',
      fx, fy + fh + 26, st.seen ? GREEN : RED, 11.5, 700);
    t('x_px ' + (st.xpx >= 0 ? '+' : '') + st.xpx.toFixed(0) +
      (Math.abs(st.xpx) >= 300 ? ' (clamped)' : ''), fx, fy + fh + 48, INK3, 10.5);
    t('rung: ' + ['live box', 'tracker coast', 'anchor', 'anchor', 'LOST'][st.rung],
      fx + 150, fy + fh + 48, INK3, 10.5);
    t('a lock is a promise about the target,', fx, fy + fh + 70, INK3, 9.5);
    t('not about the detector', fx, fy + fh + 84, INK3, 9.5);

    // ───── pane 2: what it believes
    var mx = PAD + PW + GAP, mw = PW;
    panel(mx, py, mw, ph, 'WHAT IT BELIEVES · NO GPS, NO DVL');
    var m0x = mx + mw / 2, m0y = py + ph - 60, sc = 11.5;
    function MX(wx){ return m0x + wx * sc; }
    function MY(wy){ return m0y - wy * sc; }
    ctx.strokeStyle = 'rgba(255,255,255,.05)';
    for (var g = 0; g <= 28; g += 4){
      ctx.beginPath(); ctx.moveTo(mx + 10, MY(g)); ctx.lineTo(mx + mw - 10, MY(g)); ctx.stroke();
    }
    TASKS.forEach(function(tt){
      var done = st.done.indexOf(tt.key) >= 0;
      ctx.beginPath(); ctx.arc(MX(tt.at[0]), MY(tt.at[1]), 7, 0, 6.3);
      ctx.strokeStyle = done ? GREEN : tt === tk ? RED : 'rgba(255,255,255,.22)';
      ctx.lineWidth = 2; ctx.stroke();
      t(tt.label, MX(tt.at[0]) + 12, MY(tt.at[1]) + 4, done ? GREEN : tt === tk ? RED : INK3, 9.5);
    });
    // the truth, and the belief, and how far apart they are
    ctx.beginPath(); ctx.arc(MX(st.x), MY(st.y), 5, 0, 6.3);
    ctx.fillStyle = 'rgba(255,255,255,.85)'; ctx.fill();
    var unc = 6 + Math.min(40, st.lostFor * 16 + Math.abs(st.drift) * 60);
    ctx.beginPath(); ctx.arc(MX(st.bx), MY(st.by), unc, 0, 6.3);
    ctx.fillStyle = 'rgba(90,160,255,.10)'; ctx.fill();
    ctx.strokeStyle = SEA; ctx.lineWidth = 1.2; ctx.stroke();
    ctx.beginPath(); ctx.arc(MX(st.bx), MY(st.by), 4, 0, 6.3); ctx.fillStyle = SEA; ctx.fill();
    t('truth', MX(st.x) + 9, MY(st.y) - 9, 'rgba(255,255,255,.8)', 9.5);
    t('belief', MX(st.bx) + unc + 6, MY(st.by) + 12, SEA, 9.5);
    var err = Math.hypot(st.x - st.bx, st.y - st.by);
    t('belief error ' + (err * 100).toFixed(0) + ' cm', mx + 16, py + ph - 26,
      err > 0.35 ? RED : INK3, 11, 700);
    t('the circle is how sure it is — it grows while blind', mx + 16, py + ph - 8, INK3, 9.5);

    // ───── pane 3: what it does
    var dx2 = PAD + (PW + GAP) * 2, dw = PW;
    panel(dx2, py, dw, ph, 'WHAT IT DOES · 50 Hz');
    t(st.phase === 'arm' ? 'arm' : st.phase === 'end' ? 'surface' : tk.verb,
      dx2 + 14, py + 50, INK, 12.5, 700);
    t('the verb in flight', dx2 + 14, py + 68, INK3, 9.5);
    [['lateral', st.lat], ['yaw', st.yaw], ['forward', st.fwd]].forEach(function(d, i){
      var y = py + 100 + i * 52;
      t(d[0], dx2 + 14, y, INK3, 10.5);
      ctx.fillStyle = 'rgba(255,255,255,.06)'; ctx.fillRect(dx2 + 14, y + 8, dw - 28, 14);
      var mid = dx2 + 14 + (dw - 28) / 2, wv = d[1] * (dw - 28) / 2;
      ctx.fillStyle = d[1] === 0 ? 'rgba(255,255,255,.18)' : RED;
      ctx.fillRect(mid + Math.min(0, wv), y + 8, Math.abs(wv), 14);
      ctx.fillStyle = 'rgba(255,255,255,.3)'; ctx.fillRect(mid - 1, y + 4, 2, 22);
      t(d[1].toFixed(2), dx2 + dw - 52, y + 20, d[1] === 0 ? INK3 : INK, 10.5, 700);
    });
    // outcome + budget
    t('last outcome', dx2 + 14, py + 280, INK3, 9.5);
    t(st.outcome || '—', dx2 + 14, py + 302,
      st.outcome === 'LOST' ? RED : st.outcome ? GREEN : INK3, 13, 700);
    t('budget spent', dx2 + 14, py + 336, INK3, 9.5);
    ctx.fillStyle = 'rgba(255,255,255,.06)'; ctx.fillRect(dx2 + 14, py + 344, dw - 28, 10);
    ctx.fillStyle = st.spent > 46 ? RED : SEA;
    ctx.fillRect(dx2 + 14, py + 344, (dw - 28) * Math.min(1, st.spent / 60), 10);
    t(st.spent + ' s of 60', dx2 + 14, py + 372, st.spent > 46 ? RED : INK3, 10.5, 700);
    t('tasks done ' + st.done.length + ' \u00b7 shots ' + st.fired, dx2 + 14, py + 396, INK3, 10.5);
    t('it abandons a task rather than spend', dx2 + 14, py + ph - 26, INK3, 9.5);
    t('a whole run finding out', dx2 + 14, py + ph - 12, INK3, 9.5);
  }

  function loop(now){
    var dt = Math.min(0.05, (now - (last || now)) / 1000) * (+speedEl.value);
    last = now;
    if (playing) step(dt);
    draw();
    raf = requestAnimationFrame(loop);
  }

  function setPlay(){
    playBtn.textContent = playing ? 'pause' : 'play';
    playBtn.setAttribute('aria-pressed', playing ? 'true' : 'false');
  }
  playBtn.addEventListener('click', function(){ playing = !playing; setPlay(); });
  document.getElementById('brain-again').addEventListener('click', function(){ reset(); playing = true; setPlay(); });
  speedEl.addEventListener('input', function(){ speedOut.textContent = (+speedEl.value) + '×'; });
  stepBtns.forEach(function(b){
    b.addEventListener('click', function(){
      reset(+b.dataset.s < 0 ? undefined : +b.dataset.s);
      playing = !reduce; setPlay();
      draw();                      /* paint the jump even when nothing is animating */
    });
  });
  setPlay(); draw();
  if ('IntersectionObserver' in window){
    new IntersectionObserver(function(es){
      if (es[0].isIntersecting && !raf){ last = 0; raf = requestAnimationFrame(loop); }
      else if (!es[0].isIntersecting && raf){ cancelAnimationFrame(raf); raf = 0; }
    }, { threshold: 0.05 }).observe(cv);
  } else raf = requestAnimationFrame(loop);
})();

(function(){
  /* SHOULDERS, as a dive. A list of influences is a bookshelf; this asks each
     voice to point at the instrument it moved on this vehicle, and shows what
     that instrument reads today. Depth is ordering, not measurement, and the
     caption says so -- the numbers are the measured ones. */
  var DATA = [{"who": "Feynman", "head": "“You must not fool yourself — and you are the easiest person to fool.”", "idea": "From the Caltech address on cargo-cult science, whose actual subject is not fraud but the <em>missing</em> step: reporting the things that could make you wrong, as hard as you looked for the things that made you right.", "changed": "the ledger is public and keeps its own retractions — <span class=\"num\">20</span> entries whose titles say they took an earlier result back, and <span class=\"num\">10</span> more that measured an idea and the answer was no. It would be a better-looking document with those removed, and a worthless one.", "link": ["Cargo Cult Science, 1974", "https://calteches.library.caltech.edu/51/2/CargoCult.htm"], "ins": "retractions", "num": "20", "unit": "entries that take an earlier result back", "kind": "ledger", "depth": 12}, {"who": "Hotz", "head": "“Complex things eventually collapse under their own weight.”", "idea": "The magic, he says, is more capability at <em>no extra</em> complexity — tinygrad as “the RISC of the machine learning stack.”", "changed": "the hull viewer in the machine room has no dependencies and no build step, because the alternative was 600&#8239;KB of library to draw one mesh. The same reflex deleted a second stylesheet that had quietly become a second design system.", "link": ["Latent Space interview", "https://www.latent.space/p/geohot"], "ins": "dependencies", "num": "0", "unit": "libraries in the hull viewer", "kind": "zero", "depth": 20}, {"who": "Carmack", "head": "“The speed of light sucks.”", "idea": "His latency work treats every stage of a pipeline as somewhere to claw back milliseconds, and he published his daily engineering notes for years on the conviction that work you will publish is work you do more honestly.", "changed": "photon to detection was <span class=\"num\">18.0 ms</span> when last measured, and each stage of it is measured separately — and the camera became a mailbox rather than a queue, which took frame staleness from <span class=\"num\">396 ms</span> to <span class=\"num\">16.9 ms</span>.", "link": ["Latency Mitigation Strategies", "https://danluu.com/latency-mitigation/"], "ins": "staleness", "num": "16.9", "unit": "ms — from 396, by deleting a queue", "kind": "drop", "depth": 28}, {"who": "Karpathy", "head": "Software 2.0 — the program compiled from data.", "idea": "A neural network is a different kind of software: you do not write the program, you shape the dataset and the objective.", "changed": "the detector is treated as a component with a measured operating envelope, not as an oracle — which is why the footage archive in the water room exists, why thresholds are measured on real footage rather than borrowed, and why “image enhancement helps” was tested seventeen ways before being thrown out.", "link": ["Software 2.0", "https://karpathy.medium.com/software-2-0-a64152b37c35"], "ins": "thresholds", "num": "17", "unit": "configurations tested before saying no", "kind": "tally", "depth": 36}, {"who": "Keller", "head": "Every few years, design it again rather than patch it.", "idea": "His argument is that the rewrite comes out both faster and simpler than the accreted thing it replaces, and that the reason teams do not do it is fear of a bad quarter.", "changed": "the whole of the machine room. The answer to a ceiling was not to tune harder — it was to move the boundary and write the inner loop ourselves.", "link": ["On designing from scratch", "https://www.techpowerup.com/270197/jim-keller-on-moores-law-microprocessors-and-designing-chips-from-scratch"], "ins": "inner loop", "num": "500", "unit": "Hz, ours — the boundary moved", "kind": "tick", "depth": 44}, {"who": "Lattner", "head": "“Work backwards from the speed of light of hardware.”", "idea": "A compiler exists so you need to know less about the machine; the mistake is working <em>forwards</em> from what you already have.", "changed": "the perception path is sized against what a Hailo-8 can actually do — <span class=\"num\">99.0 Hz</span> standalone — and the decode was kept in the quantised domain rather than converted to floats, which took it from 31.5&#8239;ms to 0.93&#8239;ms, bit-for-bit identical.", "link": ["Deep dive on Mojo", "https://www.modular.com/blog/developer-voices-deep-dive-with-chris-lattner-on-mojo"], "ins": "decode", "num": "0.93", "unit": "ms — from 31.5, bit for bit identical", "kind": "drop", "depth": 52}, {"who": "Graham", "head": "“Live in the future, then build what's missing.”", "idea": "And the verb, he insists, is not <em>think up</em> but <em>notice</em>: live at the front of something changing and the gaps announce themselves.", "changed": "the upstream folder. Twenty-six written asks to the firmware team, each one a gap somebody noticed while measuring something else — per-ESC RPM computed on the board and dropped one line before the wire; no message for the velocity our downward camera had just started producing; a kill switch that reported the same value for <em>live</em> and <em>I cannot hear the power board</em>. None of those were designed; all three were noticed.", "link": ["How to Get Startup Ideas", "https://paulgraham.com/startupideas.html"], "ins": "upstream asks", "num": "26", "unit": "gaps noticed while measuring something else", "kind": "tally", "depth": 60}, {"who": "Urban", "head": "The chef and the cook.", "idea": "“The chef reasons from first principles… the cook works off of some version of what's already out there — a recipe of some kind.” Both can make a good dinner; only one can find out the recipe is wrong.", "changed": "every borrowed threshold on this page was re-derived on our own footage. “Water eats red first” is a recipe — so it was measured, per venue, and one venue came back level, which says the camera differed, not the water. “Enhance the image underwater” is a recipe — tested seventeen ways across four props and three venues, never once positive, and on the gate it destroyed <span class=\"num\">95&#8239;%</span> of detections. It ships off.", "link": ["The Cook and the Chef", "https://waitbutwhy.com/2015/11/the-cook-and-the-chef-musks-secret-sauce.html"], "ins": "borrowed", "num": "0", "unit": "thresholds kept without re-measuring", "kind": "zero", "depth": 68}, {"who": "West", "head": "“The world can be saved through design, and everything needs to actually be architected.”", "idea": "Said to architecture students, and meant literally: the surface is not decoration laid over the thing, it is part of the argument the thing makes.", "changed": "this page is built out of the vehicle's own vocabulary rather than a template's — silk-screen labels, machined bezels, a depth readout shaped like an instrument capsule, and every measurement set in one monospaced face so columns of numbers line up and a changed digit is visible. Where a reading is missing, the capsule shows <span class=\"num\">--</span>; the design refuses to fill a gap it cannot measure, which is the same rule as the firmware's.", "link": ["At the Harvard GSD, 2013", "https://www.gsd.harvard.edu/2013/11/kanye-west-visits-gsd"], "ins": "surface", "num": "1", "unit": "design system, sampled from the CAD", "kind": "tally", "depth": 76}, {"who": "Rubin", "head": "“Inspiration comes first. You come next. The audience comes last.”", "idea": "And: keep removing until it hurts, because that is usually where the soul of the thing is.", "changed": "this page. The palette was not chosen — it was sampled out of the vehicle's own CAD materials, so the red here is the red the hull is painted. Every section that only restated another section was cut.", "link": ["The Creative Act", "https://www.goodreads.com/work/quotes/96114890-the-creative-act-a-way-of-being"], "ins": "palette", "num": "1", "unit": "red — the red the hull is painted", "kind": "tally", "depth": 84}];
  var scale = document.querySelector('.dive__scale');
  if (!scale) return;
  var cv = document.getElementById('dv-cv'), ctx = cv.getContext('2d');
  var DPR = Math.min(2, devicePixelRatio || 1);
  cv.width = 420 * DPR; cv.height = 150 * DPR; ctx.scale(DPR, DPR);
  var reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  var css = getComputedStyle(document.documentElement);
  var RED = css.getPropertyValue('--signal').trim() || '#ff2a14',
      SEA = css.getPropertyValue('--medium-text').trim() || '#5aa0ff',
      INK3 = css.getPropertyValue('--ink-3').trim() || '#7b8598';
  var el = {}; ['ins','num','unit','who','head','idea','changed','link'].forEach(function(k){
    el[k] = document.getElementById('dv-' + k);
  });

  scale.innerHTML = DATA.map(function(d, i){
    return '<button role="tab" data-i="' + i + '" style="--d:' + d.depth + '">' +
      '<span class="w">' + d.who + '</span>' +
      '<span class="m">' + d.depth + ' m</span>' +
      '<span class="i">' + d.ins + '</span></button>';
  }).join('');
  var btns = [].slice.call(scale.querySelectorAll('button'));
  var cur = 0, t0 = performance.now(), raf = 0;

  function show(i){
    cur = i; var d = DATA[i];
    el.ins.textContent = d.ins; el.num.textContent = d.num; el.unit.textContent = d.unit;
    el.who.textContent = d.who; el.head.innerHTML = d.head;
    el.idea.innerHTML = d.idea; el.changed.innerHTML = '<b>What it changed:</b> ' + d.changed;
    if (d.link){ el.link.textContent = d.link[0]; el.link.href = d.link[1]; el.link.hidden = false; }
    else el.link.hidden = true;
    btns.forEach(function(b, k){
      b.classList.toggle('on', k === i);
      b.setAttribute('aria-selected', k === i ? 'true' : 'false');
    });
    t0 = performance.now();
  }
  function draw(now){
    var d = DATA[cur], p = Math.min(1, (now - t0) / 900);
    var e = 1 - Math.pow(1 - p, 3);
    ctx.clearRect(0, 0, 420, 150);
    if (d.kind === 'ledger'){
      for (var i = 0; i < 50; i++){
        var h = 12 + ((i * 37) % 60), back = [15,16,19,20,21,22,27,38].indexOf(i) >= 0;
        ctx.fillStyle = back ? RED : 'rgba(255,255,255,.12)';
        var hh = h * (back ? e : 1);
        ctx.fillRect(10 + i * 8, 140 - hh, 5, hh);
      }
    } else if (d.kind === 'drop'){
      ctx.fillStyle = 'rgba(255,255,255,.12)'; ctx.fillRect(10, 40, 400, 20);
      ctx.fillStyle = RED; ctx.fillRect(10, 90, 400 * (1 - 0.957 * e), 20);
      ctx.fillStyle = INK3; ctx.font = '10px ui-monospace, monospace';
      ctx.fillText('before', 10, 34); ctx.fillText('after', 10, 84);
    } else if (d.kind === 'tick'){
      for (var k = 0; k < 40; k++){
        var on = (Math.floor(now / 40) % 40) === k;
        ctx.strokeStyle = on ? RED : 'rgba(255,255,255,.14)';
        ctx.lineWidth = on ? 3 : 1.5;
        ctx.beginPath(); ctx.moveTo(14 + k * 10, 50); ctx.lineTo(14 + k * 10, 100); ctx.stroke();
      }
    } else if (d.kind === 'zero'){
      ctx.strokeStyle = 'rgba(255,255,255,.18)'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(210, 75, 46 * e, 0, 6.3); ctx.stroke();
      ctx.strokeStyle = RED; ctx.beginPath();
      ctx.moveTo(178, 43); ctx.lineTo(242, 107); ctx.stroke();
    } else if (d.kind === 'dash'){
      ctx.fillStyle = RED; ctx.fillRect(170, 70, 34, 6); ctx.fillRect(216, 70, 34, 6);
    } else {
      var n = parseInt(d.num, 10) || 1;
      for (var j = 0; j < n; j++){
        var x = 24 + (j % 10) * 38, y = 46 + Math.floor(j / 10) * 40;
        ctx.beginPath(); ctx.arc(x, y, 13 * Math.min(1, e * (j + 1) / n), 0, 6.3);
        ctx.fillStyle = 'rgba(255,42,20,.22)'; ctx.fill();
        ctx.strokeStyle = RED; ctx.lineWidth = 1.5; ctx.stroke();
      }
    }
    raf = requestAnimationFrame(draw);
  }
  btns.forEach(function(b){ b.addEventListener('click', function(){ show(+b.dataset.i); }); });
  show(0);
  if (reduce) draw(performance.now());
  else if ('IntersectionObserver' in window){
    new IntersectionObserver(function(es){
      if (es[0].isIntersecting && !raf) raf = requestAnimationFrame(draw);
      else if (!es[0].isIntersecting && raf){ cancelAnimationFrame(raf); raf = 0; }
    }, { threshold: 0.05 }).observe(cv);
  } else raf = requestAnimationFrame(draw);
})();
/* A row of screenshots marked --tabs shows one at a time, with a tab per view
   named like Batighor's own: eight pictures in the height of one. Without
   this script it stays the grid. */
(function(){
  [].forEach.call(document.querySelectorAll('.shots__row--tabs'), function(row){
    var figs = [].slice.call(row.children).filter(function(f){ return f.tagName === 'FIGURE'; });
    if (figs.length < 2) return;
    var bar = document.createElement('div'); bar.className = 'shots__tabs'; bar.setAttribute('role', 'tablist');
    function show(k){
      figs.forEach(function(f, i){ f.classList.toggle('on', i === k); });
      [].forEach.call(bar.children, function(b, i){ b.setAttribute('aria-selected', i === k ? 'true' : 'false'); });
      var img = figs[k].querySelector('img'); if (img) img.loading = 'eager';
    }
    figs.forEach(function(f, i){
      var b = document.createElement('button'); b.type = 'button'; b.setAttribute('role', 'tab');
      var silk = f.querySelector('.silk'); b.textContent = silk ? silk.textContent : String(i + 1);
      b.addEventListener('click', function(){ show(i); });
      bar.appendChild(b);
    });
    bar.addEventListener('keydown', function(e){
      var k = figs.findIndex(function(f){ return f.classList.contains('on'); });
      if (e.key === 'ArrowRight') { show((k + 1) % figs.length); bar.children[(k + 1) % figs.length].focus(); }
      if (e.key === 'ArrowLeft') { show((k + figs.length - 1) % figs.length); bar.children[(k + figs.length - 1) % figs.length].focus(); }
    });
    row.parentNode.insertBefore(bar, row);
    row.classList.add('is-tabbed'); show(0);
  });
})();
