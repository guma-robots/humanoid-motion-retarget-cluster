"""Interactive browser skeleton playback & 0.90x joint-limit heatmap viewer (zero dependencies).

Provides both:
  - export_playback_html(): self-contained offline HTML5 playback + joint heatmap file
  - create_playback_http_server(): local 127.0.0.1 HTTP server with live playback & .npz download
"""

from __future__ import annotations

import json
import re
import threading
import urllib.parse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, Union

from .npy_io import save_npz
from .retargeter import RetargetedMotion

MAX_CONCURRENT_REQUESTS = 16

PLAYBACK_HTML_TEMPLATE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Humanoid Motion Retarget Playback &amp; Soft-Limit Heatmap</title>
<style>
  :root { --bg:#0b1120; --panel:#111a2e; --fg:#e2e8f0; --muted:#94a3b8; --ok:#22c55e; --warn:#f59e0b; --err:#ef4444; --accent:#38bdf8; }
  * { box-sizing:border-box; font-family:system-ui,-apple-system,sans-serif; }
  body { margin:0; background:var(--bg); color:var(--fg); padding:16px; }
  h1 { margin:0 0 8px; font-size:20px; }
  .bar { display:flex; gap:10px; flex-wrap:wrap; align-items:center; margin-bottom:12px; }
  .pill { padding:5px 11px; border-radius:999px; font-size:12px; font-weight:600; background:#1e293b; }
  .pill.PASS { background:#14532d; color:#86efac; }
  .pill.FAIL { background:#7f1d1d; color:#fecaca; }
  button, select { border:0; border-radius:7px; padding:8px 13px; font-weight:600; cursor:pointer; background:#2563eb; color:#fff; font-size:13px; }
  button.sec { background:#334155; }
  a.dl { text-decoration:none; background:#059669; color:#fff; padding:8px 13px; border-radius:7px; font-size:13px; font-weight:600; }
  .grid { display:grid; grid-template-columns:1.25fr 1fr; gap:14px; max-width:1320px; }
  @media (max-width:920px) { .grid { grid-template-columns:1fr; } }
  .card { background:var(--panel); border:1px solid #1e293b; border-radius:12px; padding:14px; }
  canvas { width:100%; height:410px; background:#060a14; border-radius:8px; display:block; }
  .scrub { display:flex; align-items:center; gap:10px; margin-top:10px; }
  .scrub input[type=range] { flex:1; accent-color:var(--accent); }
  .heatmap { max-height:460px; overflow-y:auto; display:grid; grid-template-columns:1fr; gap:5px; }
  .jrow { display:grid; grid-template-columns:175px 1fr 56px 64px; align-items:center; gap:8px; font-size:11px; }
  .jname { color:#cbd5e1; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; font-family:monospace; }
  .barbg { height:12px; background:#0f172a; border-radius:6px; overflow:hidden; border:1px solid #1e293b; }
  .barfill { height:100%; transition:width 0.04s linear; }
  .num { text-align:right; font-family:monospace; color:#94a3b8; }
</style>
</head>
<body>
  <h1 id="title">Humanoid Motion Retarget Playback &amp; 0.90x Joint Heatmap</h1>
  <div class="bar">
    <span id="qaPill" class="pill">QA: ...</span>
    <span id="metaPill" class="pill">...</span>
    <span id="velPill" class="pill">Peak Vel: -- rad/s</span>
    <span id="gravPill" class="pill">Root Grav-Z: --</span>
    <button id="playBtn">Pause (Space)</button>
    <button id="prevBtn" class="sec">&lt; Prev</button>
    <button id="nextBtn" class="sec">Next &gt;</button>
    <select id="speedSel">
      <option value="0.25">0.25x</option>
      <option value="0.5">0.5x</option>
      <option value="1" selected>1.0x</option>
      <option value="2">2.0x</option>
    </select>
    __DOWNLOAD_BUTTON__
  </div>

  <div class="grid">
    <div class="card">
      <canvas id="stage" width="700" height="410"></canvas>
      <div class="scrub">
        <span id="frameLbl" style="font-family:monospace;font-size:12px;min-width:110px;">Frame 0 / 0</span>
        <input id="scrubber" type="range" min="0" max="0" value="0">
      </div>
      <p style="font-size:12px;color:var(--muted);margin:8px 0 0;">
        Dual-pane 3D FK skeleton playback (Left: Front Y-Z | Right: Side X-Z). Cyan = Left limbs, Orange = Right limbs, Slate = Torso/Pelvis, Green dashed = Ground plane.
      </p>
    </div>
    <div class="card">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;">
        <strong>Per-Joint 0.90x Soft-Limit Heatmap</strong>
        <span style="font-size:11px;color:var(--muted);">Green &lt;70% | Amber 70-90% | Red &gt;90%</span>
      </div>
      <div id="heatmap" class="heatmap"></div>
    </div>
  </div>

<script>
const MOTION = __MOTION_JSON__;
const N = MOTION.num_frames;
let cur = 0;
let playing = true;
let speed = 1.0;
let lastTs = performance.now();
let accMs = 0;

document.getElementById('title').textContent = `${MOTION.clip_id} (${MOTION.robot_profile}) — Retarget Playback & 0.90x Heatmap`;
const qa = MOTION.qa_report || {};
const qaPill = document.getElementById('qaPill');
qaPill.textContent = qa.passed ? '0.90x QA: PASS' : '0.90x QA: FAIL';
qaPill.className = 'pill ' + (qa.passed ? 'PASS' : 'FAIL');
document.getElementById('metaPill').textContent = `${MOTION.robot_profile} | ${N} frames @ ${MOTION.fps} Hz (${(N/MOTION.fps).toFixed(2)}s)`;
document.getElementById('velPill').textContent = `Peak Vel: ${qa.peak_joint_vel_rad_s ?? '--'} rad/s`;
document.getElementById('gravPill').textContent = `Worst Grav-Z: ${qa.worst_root_grav_z ?? '--'}`;

const scrubber = document.getElementById('scrubber');
scrubber.max = Math.max(0, N - 1);

const hmRoot = document.getElementById('heatmap');
const rowEls = MOTION.joint_names.map((jname) => {
  const row = document.createElement('div');
  row.className = 'jrow';
  const nameEl = document.createElement('div');
  nameEl.className = 'jname';
  nameEl.textContent = jname;
  nameEl.title = jname;
  const barBg = document.createElement('div');
  barBg.className = 'barbg';
  const fill = document.createElement('div');
  fill.className = 'barfill';
  barBg.appendChild(fill);
  const pct = document.createElement('div');
  pct.className = 'num';
  pct.textContent = '0%';
  const val = document.createElement('div');
  val.className = 'num';
  val.textContent = '0.00';
  row.append(nameEl, barBg, pct, val);
  hmRoot.appendChild(row);
  return { fill, pct, val };
});

const BONES = [
  ['pelvis','torso','#94a3b8',5], ['torso','head','#e2e8f0',4],
  ['left_shoulder','right_shoulder','#94a3b8',4], ['left_hip','right_hip','#94a3b8',4],
  ['left_hip','left_knee','#38bdf8',5], ['left_knee','left_ankle','#0ea5e9',4], ['left_ankle','left_toe','#22d3ee',3],
  ['right_hip','right_knee','#fb923c',5], ['right_knee','right_ankle','#f97316',4], ['right_ankle','right_toe','#f43f5e',3],
  ['left_shoulder','left_elbow','#38bdf8',5], ['left_elbow','left_wrist','#0ea5e9',4], ['left_wrist','left_hand','#22c55e',3],
  ['right_shoulder','right_elbow','#fb923c',5], ['right_elbow','right_wrist','#f97316',4], ['right_wrist','right_hand','#ef4444',3],
];

function drawFrame(idx) {
  const cv = document.getElementById('stage');
  const ctx = cv.getContext('2d');
  ctx.clearRect(0, 0, cv.width, cv.height);
  const fk = MOTION.frames_fk[idx];
  if (!fk) return;
  const rp = MOTION.root_pos[idx];

  const drawPane = (ox, oy, scale, proj, label) => {
    ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1; ctx.strokeRect(ox - 165, 12, 330, 386);
    ctx.fillStyle = '#94a3b8'; ctx.font = '12px sans-serif'; ctx.fillText(label, ox - 155, 30);
    // Ground line z = 0
    ctx.strokeStyle = '#15803d'; ctx.setLineDash([5, 4]);
    ctx.beginPath(); ctx.moveTo(ox - 160, oy); ctx.lineTo(ox + 160, oy); ctx.stroke();
    ctx.setLineDash([]);

    const P = (pt) => { const [u, v] = proj(pt); return [ox + u * scale, oy - v * scale]; };
    for (const [a, b, col, lw] of BONES) {
      if (!fk[a] || !fk[b]) continue;
      const [x1, y1] = P(fk[a]), [x2, y2] = P(fk[b]);
      ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.lineCap = 'round';
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    }
    for (const k of ['head','pelvis','left_hand','right_hand','left_ankle','right_ankle']) {
      if (!fk[k]) continue;
      const [x, y] = P(fk[k]);
      ctx.fillStyle = k === 'head' ? '#f8fafc' : '#fde047';
      ctx.beginPath(); ctx.arc(x, y, k === 'head' ? 7 : 4, 0, Math.PI * 2); ctx.fill();
    }
  };

  // Center panes horizontally on pelvis X/Y so walking stays cleanly in view
  drawPane(175, 360, 220, pt => [-(pt[1] - rp[1]), pt[2]], 'Front View (Pelvis-Centered Y-Z)');
  drawPane(525, 360, 220, pt => [(pt[0] - rp[0]), pt[2]], 'Side View (Pelvis-Centered X-Z)');

  // Update heatmap bars against signed 0.90x soft bounds
  const q = MOTION.dof_pos[idx];
  const bounds = MOTION.soft_signed_limits;
  for (let j = 0; j < rowEls.length; j++) {
    const [lo, hi] = bounds[j];
    const v = q[j];
    let ratio = 0;
    if (v > 0) {
      ratio = hi > 1e-6 ? v / hi : (v > 1e-4 ? 1.0 : 0.0);
    } else if (v < 0) {
      ratio = lo < -1e-6 ? Math.abs(v) / Math.abs(lo) : (v < -1e-4 ? 1.0 : 0.0);
    }
    const pct = Math.min(100, Math.round(ratio * 100));
    const el = rowEls[j];
    el.fill.style.width = `${pct}%`;
    el.fill.style.background = ratio > 0.90 ? '#ef4444' : (ratio > 0.70 ? '#f59e0b' : '#22c55e');
    el.pct.textContent = `${Math.round(ratio * 100)}%`;
    el.val.textContent = v.toFixed(2);
  }
  scrubber.value = String(idx);
  document.getElementById('frameLbl').textContent = `Frame ${idx + 1} / ${N} (${(idx / MOTION.fps).toFixed(2)}s)`;
}

function loop(ts) {
  const dt = ts - lastTs;
  lastTs = ts;
  if (playing && N > 1) {
    accMs += dt * speed;
    const stepMs = 1000.0 / MOTION.fps;
    if (accMs >= stepMs) {
      const adv = Math.floor(accMs / stepMs);
      accMs -= adv * stepMs;
      cur = (cur + adv) % N;
      drawFrame(cur);
    }
  }
  requestAnimationFrame(loop);
}

document.getElementById('playBtn').onclick = () => {
  playing = !playing;
  document.getElementById('playBtn').textContent = playing ? 'Pause (Space)' : 'Play (Space)';
};
document.getElementById('prevBtn').onclick = () => { playing = false; cur = (cur - 1 + N) % N; drawFrame(cur); };
document.getElementById('nextBtn').onclick = () => { playing = false; cur = (cur + 1) % N; drawFrame(cur); };
scrubber.oninput = () => { playing = false; cur = Number(scrubber.value); drawFrame(cur); };
document.getElementById('speedSel').onchange = (e) => { speed = Number(e.target.value); };
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); document.getElementById('playBtn').click(); }
});

drawFrame(0);
requestAnimationFrame(loop);
</script>
</body>
</html>
"""


def _safe_embedded_json(obj: Any) -> str:
    raw = json.dumps(obj, separators=(",", ":"), allow_nan=False)
    return raw.replace("<", "\\u003c").replace(">", "\\u003e").replace("&", "\\u0026")


def render_playback_html(motion: RetargetedMotion, enable_download: bool = False) -> str:
    payload = _safe_embedded_json(motion.to_playback_payload())
    dl_btn = '<a class="dl" href="/api/v1/motion.npz">Download .npz</a>' if enable_download else ""
    # Replace button placeholder BEFORE inserting JSON payload to prevent placeholder injection
    return (
        PLAYBACK_HTML_TEMPLATE
        .replace("__DOWNLOAD_BUTTON__", dl_btn)
        .replace("__MOTION_JSON__", payload)
    )


def export_playback_html(motion: RetargetedMotion, out_html: Union[str, Path]) -> Dict[str, Any]:
    """Export a standalone offline HTML5 skeleton playback + 0.90x joint heatmap viewer."""
    out_path = Path(out_html)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    html_text = render_playback_html(motion, enable_download=False)
    out_path.write_text(html_text, encoding="utf-8")
    return {"output_html": str(out_path), "bytes": out_path.stat().st_size}


def create_playback_http_server(
    motion: RetargetedMotion,
    host: str = "127.0.0.1",
    port: int = 8770,
) -> ThreadingHTTPServer:
    """Create a loopback-hardened HTTP server with pre-thread connection cap & safe Content-Disposition."""
    import tempfile

    html_bytes = render_playback_html(motion, enable_download=True).encode("utf-8")
    summary_bytes = json.dumps(
        {
            "clip_id": motion.clip_id,
            "robot_profile": motion.robot_profile,
            "fps": motion.fps,
            "num_frames": len(motion.dof_pos),
            "qa_report": motion.qa_report,
            "metadata": motion.metadata,
        },
        ensure_ascii=True,
        allow_nan=False,
    ).encode("utf-8")

    # Pre-build .npz bytes once using a fixed safe basename inside a TemporaryDirectory
    with tempfile.TemporaryDirectory() as td:
        tmp_npz = Path(td) / "motion.npz"
        save_npz(tmp_npz, motion.to_npz_dict())
        npz_bytes = tmp_npz.read_bytes()

    safe_stem = re.sub(r"[^A-Za-z0-9._-]", "_", f"{motion.clip_id}_{motion.robot_profile}").strip("._") or "motion"
    ascii_fname = f"{safe_stem[:80]}.npz"
    utf8_fname = urllib.parse.quote(ascii_fname)
    content_disp = f'attachment; filename="{ascii_fname}"; filename*=UTF-8\'\'{utf8_fname}'

    sem = threading.BoundedSemaphore(MAX_CONCURRENT_REQUESTS)
    allowed_hosts = {"127.0.0.1", "localhost", "::1", host}

    class Handler(BaseHTTPRequestHandler):
        timeout = 5.0

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _host_allowed(self) -> bool:
            raw_host = self.headers.get("Host", "").strip()
            if not raw_host:
                return True
            h = raw_host.rsplit(":", 1)[0].strip("[]")
            return h in allowed_hosts

        def _send(self, status: int, content_type: str, body: bytes, extra_headers: Dict[str, str] | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            if extra_headers:
                for k, v in extra_headers.items():
                    self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if not self._host_allowed():
                self._send(HTTPStatus.FORBIDDEN, "application/json; charset=utf-8", b'{"error":"invalid_host"}')
                return
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self._send(HTTPStatus.OK, "text/html; charset=utf-8", html_bytes)
            elif path == "/api/v1/summary":
                self._send(HTTPStatus.OK, "application/json; charset=utf-8", summary_bytes)
            elif path == "/api/v1/motion.npz":
                self._send(
                    HTTPStatus.OK,
                    "application/octet-stream",
                    npz_bytes,
                    {"Content-Disposition": content_disp},
                )
            else:
                self._send(HTTPStatus.NOT_FOUND, "application/json; charset=utf-8", b'{"error":"not_found"}')

    class BoundedThreadingHTTPServer(ThreadingHTTPServer):
        daemon_threads = True

        def process_request(self, request: Any, client_address: Any) -> None:
            if not sem.acquire(blocking=False):
                try:
                    request.sendall(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                except Exception:
                    pass
                self.shutdown_request(request)
                return
            try:
                super().process_request(request, client_address)
            except Exception:
                sem.release()
                raise

        def process_request_thread(self, request: Any, client_address: Any) -> None:
            try:
                super().process_request_thread(request, client_address)
            finally:
                sem.release()

    return BoundedThreadingHTTPServer((host, port), Handler)
