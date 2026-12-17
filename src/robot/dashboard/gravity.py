"""Serve an interactive side view of the arm's gravity-balance springs.

Side view of the turret, upper arm, forearm, the elbow rod parallelogram, and
the two zero-free-length springs that hang from one post above the shoulder
axis. Sliders set the shoulder and elbow angles; readouts show gravity and
spring torque on each motor. Numbers come from robot.arm.spec and parts.
"""

import json
import math

from robot.arm import parts, spec

ARM = spec.load()
LIFT, CRANK_X, CRANK_Z = parts.gravity_moments(ARM, mounted=True)
BODIES = parts.assembly(ARM, closed=True, mounted=True)[0]
FOREARM_CHAIN = [ARM.link_of(j) for j in ARM.joints[2:]]

bank = None
if ARM.bank.enabled:
    layout = ARM.bank_model.layout
    mass, center, _ = parts.mass_properties(ARM.bank_model.components)
    bank = {
        "mass": mass,
        "x": center[0],
        "setback": layout.bank.setback,
        "length": layout.bank.length,
        "diameter": layout.bank.diameter,
    }

PARAMS = {
    "bank": bank,
    "gravityPhase": math.atan2(CRANK_Z, CRANK_X),
    "L1": ARM.links["upper_arm"].length,
    "L2": sum(link.end[0] for link in FOREARM_CHAIN),
    "offset": ARM.links["elbow_hub"].end[2],
    "pins": ARM.drive.pins,
    "phase": math.radians(ARM.arm.anchor_angle),
    "range": ARM.joints[ARM.index["elbow_flex"]].range,
    "r1": parts.mass_properties(BODIES["upper_arm"])[1][0],
    "K1": LIFT,  # k·a·b of each spring, N·m
    "K2": math.hypot(CRANK_X, CRANK_Z),
    "a1": ARM.arm.lift_anchor,
    "a2": ARM.arm.anchor,
    "b": ARM.arm.post,
}

PAGE = r"""<!doctype html>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Gravity balance</title>
<style>
  body { font: 14px system-ui, sans-serif; margin: 0; color: #152d41; }
  header { display:flex; gap:18px; align-items:center; padding:14px 20px; border-bottom:1px solid #dae2eb; }
  a { color:inherit; }
  h1 { font-size:18px; margin:0; }
  main { display:flex; align-items:flex-start; }
  canvas { background: #fafafa; min-width:0; height:auto; }
  @media(max-width:800px) {
    main { flex-direction:column; }
    canvas, aside { max-width:100%; box-sizing:border-box; }
  }
  aside { padding: 12px 16px; width: 300px; flex:none; }
  label { display: block; margin: 8px 0 2px; }
  input[type=range] { width: 100%; }
  table { border-collapse: collapse; margin-top: 10px; width: 100%; }
  td { padding: 2px 4px; border-bottom: 1px solid #eee; }
  td:last-child { text-align: right; font-variant-numeric: tabular-nums; }
  .ok { color: #2a7; } .bad { color: #c33; }
</style>
<header>__HOME__<h1>Gravity balance</h1></header>
<main>
<canvas id="c" width="900" height="640"></canvas>
<aside>
  <label>Shoulder angle (upper arm from horizontal): <b id="v1"></b></label>
  <input id="s1" type="range" min="-60" max="120" value="15">
  <label>Elbow angle (between upper arm and forearm): <b id="v2"></b></label>
  <input id="s2" type="range" value="150">
  <label><input id="springs" type="checkbox" checked> springs attached</label>
  <label><input id="anim" type="checkbox"> animate</label>
  <table id="t"></table>
  <p>Ideal springs sized for the empty arm at the existing eye angles. Grey links and two pairs of rods. Orange elbow crank. Blue: shoulder spring from the upper arm. Green: elbow spring
  from the crank's forward end. Both cables run over pulleys on one post.</p>
</aside>
</main>
<script>
const {L1, L2, r1, K1, K2, a1, a2, b, pins, offset, phase, gravityPhase, bank, range} = __PARAMS__;
const k1 = K1 / (a1 * b), k2 = K2 / (a2 * b);

const cv = document.getElementById('c'), ctx = cv.getContext('2d');
const S = 380, OX = 380, OY = 420;   // px per metre and turret origin
const px = p => [OX + p[0] * S, OY - p[1] * S];
const add = (p, ang, d) => [p[0] + d * Math.cos(ang), p[1] + d * Math.sin(ang)];

function line(p, q, w, col) {
  ctx.beginPath(); ctx.moveTo(...px(p)); ctx.lineTo(...px(q));
  ctx.lineWidth = w; ctx.strokeStyle = col; ctx.stroke();
}
function dot(p, rad, col) {
  ctx.beginPath(); ctx.arc(...px(p), rad, 0, 7); ctx.fillStyle = col; ctx.fill();
}
function spring(p, q, col) {   // zigzag between two points
  const n = 14, [x0, y0] = px(p), [x1, y1] = px(q);
  const dx = x1 - x0, dy = y1 - y0, len = Math.hypot(dx, dy);
  const nx = -dy / len * 7, ny = dx / len * 7;
  ctx.beginPath(); ctx.moveTo(x0, y0);
  for (let i = 1; i < n; i++) {
    const t = i / n, s = i % 2 ? 1 : -1;
    ctx.lineTo(x0 + dx * t + nx * s, y0 + dy * t + ny * s);
  }
  ctx.lineTo(x1, y1); ctx.lineWidth = 2; ctx.strokeStyle = col; ctx.stroke();
}

function draw(phi1Deg, elbowDeg, springs) {
  const phi1 = phi1Deg * Math.PI / 180;
  const phi2 = phi1 - Math.PI + elbowDeg * Math.PI / 180;  // forearm absolute angle
  ctx.clearRect(0, 0, cv.width, cv.height);

  const P = [0, 0], T = [0, b];
  const E = add(P, phi1, L1), F = add(E, phi2 + Math.PI/2, offset), H = add(F, phi2, L2);
  const A1 = add(P, phi1, a1), A2 = add(P, phi2 + phase, a2);
  const anchor1 = [-0.22, b + 0.02], anchor2 = [-0.22, b - 0.03];

  // turret and post
  ctx.fillStyle = '#ddd'; ctx.fillRect(OX - 110, OY + 40, 220, 30);
  line([0, -0.1], T, 10, '#bbb');
  // links and rod
  line(P, E, 9, '#888'); line(E, F, 8, '#888'); line(F,H,8,'#888');
  if (bank) {
    const nose = add(F, phi2, -bank.setback);
    line(F, nose, 6, '#087c76');
    ctx.save();
    ctx.translate(...px(nose));
    ctx.rotate(-phi2);
    ctx.fillStyle = '#087c7640';
    ctx.fillRect(-bank.length*S, -bank.diameter*S/2, bank.length*S, bank.diameter*S);
    ctx.restore();
    dot(add(F, phi2, bank.x), 5, '#087c76');
  }
  line(P, A2, 5, '#e80');
  for (const [x,z] of pins) {
    const angle = phi2 + Math.atan2(z,x), r = Math.hypot(x,z);
    const C = add(P, angle, r), D = add(E, angle, r);
    line(C, D, 4, '#555'); line(P, C, 5, '#e80'); line(E, D, 5, '#888');
    dot(C,4,'#333'); dot(D,4,'#333');
  }
  dot(P, 7, '#333'); dot(E, 6, '#333'); dot(add(P, phi1, r1), 6, '#444');
  if (springs) {
    line(A1, T, 2, '#36c'); spring(T, anchor1, '#36c'); dot(A1, 4, '#36c');
    line(A2, T, 2, '#2a7'); spring(T, anchor2, '#2a7'); dot(A2, 4, '#2a7');
    dot(T, 6, '#333');
  }
  ctx.fillStyle = '#333'; ctx.font = '13px system-ui';
  ctx.fillText('shoulder / elbow-motor axis', OX + 12, OY + 18);
  ctx.fillText('post', OX + 10, OY - b * S);
  ctx.fillText('hand', ...px(add(H, phi2, 0.03)));

  // torques (N·m), positive = lifting
  const tg1 = K1 * Math.cos(phi1);
  const ts1 = springs ? k1 * a1 * b * Math.cos(phi1) : 0;
  const tg2 = K2 * Math.cos(phi2 + gravityPhase);
  const ts2 = springs ? k2 * a2 * b * Math.cos(phi2 + phase) : 0;
  const f = x => x.toFixed(2);
  const row = (n, v, cls = '') => `<tr><td>${n}</td><td class="${cls}">${v}</td></tr>`;
  document.getElementById('t').innerHTML =
    (bank ? row('Actuator bank (teal)', f(bank.mass) + ' kg') : '') +
    row('<b>Lift motor</b>', '') +
    row('gravity torque', f(tg1) + ' N·m') + row('shoulder spring', f(-ts1) + ' N·m') +
    row('motor must supply', f(tg1 - ts1) + ' N·m', Math.abs(tg1 - ts1) < 0.05 ? 'ok' : 'bad') +
    row('<b>Elbow motor</b>', '') +
    row('gravity torque', f(tg2) + ' N·m') + row('elbow spring', f(-ts2) + ' N·m') +
    row('motor must supply', f(tg2 - ts2) + ' N·m', Math.abs(tg2 - ts2) < 0.05 ? 'ok' : 'bad') +
    row('forearm absolute angle', (phi2 * 180 / Math.PI).toFixed(0) + '°') +
    row('spring k1 / k2', (k1 / 1000).toFixed(2) + ' / ' + (k2 / 1000).toFixed(2) + ' N/mm');
}

const s1 = document.getElementById('s1'), s2 = document.getElementById('s2');
const sp = document.getElementById('springs'), an = document.getElementById('anim');
s2.min = 180 - range[1]; s2.max = 180 - range[0]; s2.value = 150;
let t = 0;
function frame() {
  if (an.checked) {
    t += 0.012;
    s1.value = 30 + 60 * Math.sin(t);
    s2.value = (+s2.max + +s2.min)/2 + (s2.max - s2.min)/2 * Math.sin(0.7 * t + 1);
  }
  document.getElementById('v1').textContent = s1.value + '°';
  document.getElementById('v2').textContent = s2.value + '°';
  draw(+s1.value, +s2.value, sp.checked);
  requestAnimationFrame(frame);
}
frame();
</script>
"""


def render(*, standalone: bool = False) -> bytes:
    home = "" if standalone else '<a href="/">← Home</a>'
    page = PAGE.replace("__HOME__", home)
    return page.replace("__PARAMS__", json.dumps(PARAMS)).encode()
