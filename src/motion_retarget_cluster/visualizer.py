"""Zero-dependency static HTML5 Canvas cluster scatter-plot exporter."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict


def export_cluster_html(report: Dict[str, Any], out_html: Path) -> Dict[str, Any]:
    payload = json.dumps(report, separators=(",", ":"), allow_nan=False).replace("</", r"<\/")
    html_doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Humanoid Motion Descriptor QA &amp; Static Cluster Plot</title>
  <style>
    body {{ margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #0b1120; color: #e2e8f0; padding: 20px; }}
    .wrap {{ max-width: 960px; margin: 0 auto; }}
    canvas {{ width: 100%; height: 480px; background: #111827; border: 1px solid #334155; border-radius: 10px; }}
    .meta {{ margin: 12px 0; font-size: 14px; color: #94a3b8; }}
    a {{ color: #38bdf8; }}
  </style>
</head>
<body>
  <div class="wrap">
    <h1>Humanoid Motion Descriptor 0.90x QA &amp; Static Cluster Plot</h1>
    <p class="meta" id="summary"></p>
    <canvas id="plot" width="960" height="480"></canvas>
    <p class="meta">Open-source Descriptor QA &amp; Static Cluster Plot (Apache-2.0) by <strong>GUMA Robots</strong> &middot;
    Explore commercial choreography workflows: <a href="https://www.lllrobots.com/en/motion-studio.html?utm_source=github&amp;utm_medium=cluster_viz&amp;utm_campaign=humanoid-motion-retarget-cluster">GUMA Motion Studio</a>.</p>
  </div>
  <script>
    const DATA = {payload};
    document.getElementById("summary").textContent = `Clips: ${{DATA.total_clips}} | 0.90x QA Pass: ${{DATA.qa_passed_count}} | Fail: ${{DATA.qa_failed_count}} | Clusters: ${{DATA.k}}`;
    const canvas = document.getElementById("plot");
    const ctx = canvas.getContext("2d");
    const COLORS = ["#38bdf8", "#34d399", "#fbbf24", "#f472b6", "#a78bfa", "#fb7185"];
    const xs = DATA.items.map((d) => d.pca_x), ys = DATA.items.map((d) => d.pca_y);
    const minX = Math.min(...xs) - 0.5, maxX = Math.max(...xs) + 0.5;
    const minY = Math.min(...ys) - 0.5, maxY = Math.max(...ys) + 0.5;
    const toX = (x) => 50 + ((x - minX) / ((maxX - minX) || 1)) * (canvas.width - 100);
    const toY = (y) => canvas.height - 50 - ((y - minY) / ((maxY - minY) || 1)) * (canvas.height - 100);
    DATA.items.forEach((d) => {{
      const cx = toX(d.pca_x), cy = toY(d.pca_y);
      ctx.fillStyle = d.qa_passed ? COLORS[d.cluster_id % COLORS.length] : "#ef4444";
      ctx.beginPath(); ctx.arc(cx, cy, d.qa_passed ? 6 : 8, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = "#cbd5e1"; ctx.font = "11px monospace"; ctx.fillText(d.clip_id, cx + 8, cy + 3);
    }});
  </script>
</body>
</html>
"""
    out_html = Path(out_html)
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")
    return {"output_html": str(out_html), "bytes": out_html.stat().st_size}
