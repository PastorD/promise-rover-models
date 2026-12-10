"""Render benchmark results (``run_benchmarks.py``) as one self-contained HTML file.

The report has no external assets: inline CSS, inline SVG charts and a small
script for tooltips and table toggles. It opens offline in any browser.
Colors follow a validated categorical palette (three slots, all-pairs CVD-safe
in light and dark). Every chart has a table view, so no value depends on
color or hover alone.
"""

from __future__ import annotations

import html
import json
import math

# Categorical slots 1-3 (blue, orange, aqua): validated all-pairs, light and dark.
SERIES_LIGHT = ("#2a78d6", "#eb6834", "#1baf7a")
SERIES_DARK = ("#3987e5", "#d95926", "#199e70")

CSS = """
.viz-root {
  color-scheme: light;
  --page: #f9f9f7; --surface-1: #fcfcfb; --text-primary: #0b0b0b; --text-secondary: #52514e;
  --muted: #898781; --grid: #e1e0d9; --axis: #c3c2b7; --border: rgba(11,11,11,0.10);
  --series-1: #2a78d6; --series-2: #eb6834; --series-3: #1baf7a;
  --good: #0ca30c; --critical: #d03b3b; --warning: #fab219;
}
@media (prefers-color-scheme: dark) {
  :root:where(:not([data-theme="light"])) .viz-root {
    color-scheme: dark;
    --page: #0d0d0d; --surface-1: #1a1a19; --text-primary: #f0efec; --text-secondary: #c3c2b7;
    --muted: #898781; --grid: #2c2c2a; --axis: #383835; --border: rgba(255,255,255,0.10);
    --series-1: #3987e5; --series-2: #d95926; --series-3: #199e70;
  }
}
:root[data-theme="dark"] .viz-root {
  color-scheme: dark;
  --page: #0d0d0d; --surface-1: #1a1a19; --text-primary: #f0efec; --text-secondary: #c3c2b7;
  --muted: #898781; --grid: #2c2c2a; --axis: #383835; --border: rgba(255,255,255,0.10);
  --series-1: #3987e5; --series-2: #d95926; --series-3: #199e70;
}
* { box-sizing: border-box; }
body { margin: 0; }
.viz-root { background: var(--page); color: var(--text-primary); min-height: 100vh;
  font: 14px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif; padding: 32px 24px 64px; }
main { max-width: 1080px; margin: 0 auto; }
h1 { font-size: 24px; font-weight: 600; margin: 0 0 4px; }
h2 { font-size: 18px; font-weight: 600; margin: 40px 0 4px; }
h3 { font-size: 15px; font-weight: 600; margin: 0 0 2px; }
p { margin: 4px 0 12px; color: var(--text-secondary); }
.sub { color: var(--text-secondary); margin-bottom: 24px; }
.toolbar { display: flex; gap: 8px; justify-content: flex-end; margin-bottom: 8px; }
button { font: inherit; color: var(--text-primary); background: var(--surface-1); border: 1px solid var(--border);
  border-radius: 6px; padding: 4px 10px; cursor: pointer; }
button:hover { background: var(--grid); }
button:focus-visible { outline: 2px solid var(--series-1); outline-offset: 2px; }
.card { background: var(--surface-1); border: 1px solid var(--border); border-radius: 10px; padding: 20px; margin: 12px 0; }
.card-head { display: flex; justify-content: space-between; align-items: flex-start; gap: 12px; }
.tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 12px; margin: 12px 0; }
.tile { background: var(--surface-1); border: 1px solid var(--border); border-radius: 10px; padding: 14px 16px; }
.tile .label { color: var(--text-secondary); font-size: 13px; }
.tile .value { font-size: 26px; font-weight: 600; margin-top: 2px; }
.tile .note { color: var(--muted); font-size: 12px; }
.hero { font-size: 48px; font-weight: 600; line-height: 1.1; }
.sys { display: grid; grid-template-columns: max-content 1fr; gap: 4px 20px; margin: 0; }
.sys dt { color: var(--text-secondary); }
.sys dd { margin: 0; }
.alert { border-left: 3px solid var(--critical); padding: 10px 14px; background: var(--surface-1); border-radius: 6px; margin: 12px 0; }
.alert.warn { border-left-color: var(--warning); }
.alert strong { display: inline-flex; gap: 6px; align-items: center; }
table { border-collapse: collapse; width: 100%; font-variant-numeric: tabular-nums; }
th, td { text-align: right; padding: 6px 10px; border-bottom: 1px solid var(--grid); white-space: nowrap; }
th { color: var(--text-secondary); font-weight: 500; }
th:first-child, td:first-child { text-align: left; }
td.fail { color: var(--critical); }
.table-wrap { overflow-x: auto; margin-top: 12px; }
.hidden { display: none; }
.legend { display: flex; flex-wrap: wrap; gap: 16px; margin: 8px 0 0; color: var(--text-secondary); font-size: 13px; }
.legend span { display: inline-flex; align-items: center; gap: 6px; }
.key-line { width: 16px; height: 2px; border-radius: 1px; display: inline-block; }
.key-dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }
svg { display: block; width: 100%; height: auto; overflow: visible; }
svg text { fill: var(--muted); font-size: 12px; font-variant-numeric: tabular-nums; }
svg .label-strong { fill: var(--text-primary); font-weight: 600; }
svg .label-mid { fill: var(--text-secondary); }
.tooltip { position: fixed; pointer-events: none; background: var(--surface-1); color: var(--text-primary);
  border: 1px solid var(--border); border-radius: 8px; padding: 8px 10px; font-size: 13px;
  box-shadow: 0 4px 16px rgba(0,0,0,0.12); opacity: 0; transition: opacity 80ms; z-index: 10; max-width: 320px; }
.tooltip .v { font-weight: 600; }
.tooltip .k { color: var(--text-secondary); }
.hit:hover + .mark, .hit:focus + .mark { filter: brightness(1.15); }
.hit { cursor: default; }
.hit:focus { outline: none; }
.empty { color: var(--muted); padding: 16px 0; }
@media print { .toolbar, button { display: none; } .hidden { display: block; } }
"""

SCRIPT = """
(() => {
  const root = document.documentElement;
  const tip = document.getElementById('tooltip');
  const themeBtn = document.getElementById('theme');
  themeBtn.addEventListener('click', () => {
    const dark = root.dataset.theme ? root.dataset.theme === 'dark'
      : matchMedia('(prefers-color-scheme: dark)').matches;
    root.dataset.theme = dark ? 'light' : 'dark';
  });
  document.querySelectorAll('[data-toggle]').forEach(btn => {
    btn.addEventListener('click', () => {
      const t = document.getElementById(btn.dataset.toggle);
      const show = t.classList.toggle('hidden') === false;
      btn.textContent = show ? 'Hide table' : 'Show table';
      btn.setAttribute('aria-expanded', String(show));
    });
  });
  const show = (el, x, y) => {
    tip.replaceChildren();
    for (const row of JSON.parse(el.dataset.tip)) {
      const line = document.createElement('div');
      if (row.color) {
        const key = document.createElement('span');
        key.className = 'key-line';
        key.style.background = row.color;
        key.style.marginRight = '6px';
        key.style.verticalAlign = 'middle';
        line.append(key);
      }
      const v = document.createElement('span');
      v.className = 'v';
      v.textContent = row.v;
      const k = document.createElement('span');
      k.className = 'k';
      k.textContent = row.k ? '  ' + row.k : '';
      line.append(v, k);
      tip.append(line);
    }
    const r = tip.getBoundingClientRect();
    tip.style.left = Math.min(x + 14, innerWidth - r.width - 8) + 'px';
    tip.style.top = Math.max(8, y - r.height - 10) + 'px';
    tip.style.opacity = 1;
  };
  document.querySelectorAll('[data-tip]').forEach(el => {
    el.addEventListener('pointermove', e => show(el, e.clientX, e.clientY));
    el.addEventListener('pointerleave', () => { tip.style.opacity = 0; });
    el.addEventListener('focus', () => {
      const b = el.getBoundingClientRect();
      show(el, b.left + b.width / 2, b.top);
    });
    el.addEventListener('blur', () => { tip.style.opacity = 0; });
  });
})();
"""


def esc(v) -> str:
    return html.escape(str(v), quote=True)


def fmt(v, digits=3) -> str:
    """Compact number: 3 significant digits, thousands separators for large values."""
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "–"
    if isinstance(v, int) or (isinstance(v, float) and v.is_integer() and abs(v) >= 1000):
        return f"{int(v):,}"
    av = abs(v)
    if av >= 100:
        return f"{v:,.0f}"
    if av >= 10:
        return f"{v:.1f}"
    if av >= 1:
        return f"{v:.2f}"
    if av == 0:
        return "0"
    return f"{v:.{max(digits, 1 - int(math.floor(math.log10(av))) + 1)}f}"


def tick(v) -> str:
    """Axis tick: shortest exact form (0.05, 0.1, 2.5, 1,000)."""
    if v is None:
        return ""
    if abs(v) >= 1000:
        return f"{v:,.0f}"
    return f"{v:.6g}"


def compact(n) -> str:
    if n is None:
        return "–"
    if n >= 1e6:
        return f"{n / 1e6:.2f}M".replace(".00M", "M")
    if n >= 1e3:
        return f"{n / 1e3:.0f}k"
    return f"{n:g}"


# ---------------------------------------------------------------------------------------------
# SVG charts
# ---------------------------------------------------------------------------------------------
def _nice_ticks(lo: float, hi: float, n: int = 5) -> list[float]:
    if hi <= lo:
        hi = lo + 1.0
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = min((s * mag for s in (1, 2, 2.5, 5, 10) if s * mag >= raw), default=mag * 10)
    start = math.floor(lo / step) * step
    ticks, t = [], start
    while t <= hi + 1e-9 * step:
        ticks.append(round(t, 10))
        t += step
    return ticks


def _log_ticks(lo: float, hi: float) -> list[float]:
    ticks = []
    for e in range(math.floor(math.log10(lo)), math.ceil(math.log10(hi)) + 1):
        for m in (1, 2, 5):
            v = m * 10**e
            if lo * 0.999 <= v <= hi * 1.001:
                ticks.append(v)
    return ticks


def line_chart(
    chart_id: str,
    series: list[dict],
    x_label: str,
    y_label: str,
    x_fmt=compact,
    y_fmt=tick,
    log_x: bool = False,
    log_y: bool = False,
    y_zero: bool = True,
    width: int = 960,
    height: int = 320,
) -> str:
    """Multi-series line chart with markers. ``series``: [{name, color_var, points: [(x, y, tip_rows)]}]."""
    pts = [(x, y) for s in series for x, y, _ in s["points"] if y is not None]
    if not pts:
        return '<div class="empty">No successful runs to plot.</div>'
    ml, mr, mt, mb = 64, 120, 16, 44
    pw, ph = width - ml - mr, height - mt - mb
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    xlo, xhi = min(xs), max(xs)
    if log_x:
        xlo, xhi = xlo / 1.3, xhi * 1.3
    else:
        pad = (xhi - xlo) * 0.04 or 1.0
        xlo, xhi = xlo - pad, xhi + pad
    if log_y:
        ylo, yhi = min(ys) / 2.0, max(ys) * 1.5
        yticks = _log_ticks(ylo, yhi)
        ylo, yhi = min(ylo, yticks[0]), max(yhi, yticks[-1])
    else:
        ylo = 0.0 if y_zero else min(ys)
        yticks = _nice_ticks(ylo, max(ys) * 1.08)
        ylo, yhi = yticks[0], yticks[-1]

    def sx(x):
        if log_x:
            return ml + (math.log(x) - math.log(xlo)) / (math.log(xhi) - math.log(xlo)) * pw
        return ml + (x - xlo) / (xhi - xlo) * pw

    def sy(y):
        if log_y:
            return mt + ph - (math.log(y) - math.log(ylo)) / (math.log(yhi) - math.log(ylo)) * ph
        return mt + ph - (y - ylo) / (yhi - ylo) * ph

    out = [f'<svg viewBox="0 0 {width} {height}" role="img" aria-labelledby="{chart_id}-title">']
    for t in yticks:
        y = sy(t)
        out.append(f'<line x1="{ml}" x2="{ml + pw}" y1="{y:.1f}" y2="{y:.1f}" stroke="var(--grid)" stroke-width="1"/>')
        out.append(f'<text x="{ml - 8}" y="{y + 4:.1f}" text-anchor="end">{esc(y_fmt(t))}</text>')
    xticks = _log_ticks(xlo, xhi) if log_x else _nice_ticks(xlo, xhi, 6)
    for t in xticks:
        if not (xlo <= t <= xhi):
            continue
        x = sx(t)
        out.append(f'<text x="{x:.1f}" y="{mt + ph + 18}" text-anchor="middle">{esc(x_fmt(t))}</text>')
    out.append(f'<line x1="{ml}" x2="{ml + pw}" y1="{mt + ph}" y2="{mt + ph}" stroke="var(--axis)" stroke-width="1"/>')
    out.append(f'<text x="{ml + pw / 2:.1f}" y="{height - 6}" text-anchor="middle" class="label-mid">{esc(x_label)}</text>')
    out.append(
        f'<text x="14" y="{mt + ph / 2:.1f}" text-anchor="middle" class="label-mid" '
        f'transform="rotate(-90 14 {mt + ph / 2:.1f})">{esc(y_label)}</text>'
    )
    ends = []
    for s in series:
        good = [(x, y, tip) for x, y, tip in s["points"] if y is not None]
        if not good:
            continue
        color = f"var({s['color_var']})"
        if len(good) > 1:
            d = " ".join(f"{'M' if i == 0 else 'L'}{sx(x):.1f},{sy(y):.1f}" for i, (x, y, _) in enumerate(good))
            out.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>')
        for x, y, tip in good:
            rows = [{"v": r[0], "k": r[1], "color": color if i == 0 else None} for i, r in enumerate(tip)]
            out.append(
                f'<circle class="hit" cx="{sx(x):.1f}" cy="{sy(y):.1f}" r="12" fill="transparent" tabindex="0" '
                f"data-tip='{esc(json.dumps(rows))}'/>"
                f'<circle class="mark" cx="{sx(x):.1f}" cy="{sy(y):.1f}" r="4.5" fill="{color}" '
                f'stroke="var(--surface-1)" stroke-width="2" pointer-events="none"/>'
            )
        x_end, y_end, _ = good[-1]
        ends.append((sx(x_end), sy(y_end), fmt(y_end), s["name"]))
    # Direct end labels carry the last value only; the legend names the series. Skip any that would collide.
    placed = []
    for x, y, value, _name in sorted(ends, key=lambda e: e[1]):
        top, bottom = y - 9, y + 7
        if any(abs(x - px) < 60 and top < pb and bottom > pt for px, pt, pb in placed):
            continue
        placed.append((x, top, bottom))
        out.append(f'<text x="{x + 10:.1f}" y="{y + 4:.1f}" class="label-strong">{esc(value)}</text>')
    out.append("</svg>")
    if len(series) > 1:
        out.append('<div class="legend">')
        for s in series:
            out.append(f'<span><i class="key-line" style="background:var({s["color_var"]})"></i>{esc(s["name"])}</span>')
        out.append("</div>")
    return "".join(out)


def bar_chart(chart_id: str, rows: list[dict], value_label: str, v_fmt=fmt, width: int = 960) -> str:
    """Horizontal bars, one series. ``rows``: [{label, value, tip_rows}]; value None = failed row."""
    if not rows:
        return '<div class="empty">No runs.</div>'
    bar, gap, ml, mr = 22, 14, 200, 90
    height = len(rows) * (bar + gap) + 30
    vmax = max((r["value"] for r in rows if r["value"] is not None), default=1.0) or 1.0
    ticks = _nice_ticks(0, vmax * 1.05, 5)
    if ticks[-1] < vmax * 1.04:
        ticks.append(ticks[-1] + (ticks[1] - ticks[0]))
    pw = width - ml - mr
    sx = lambda v: ml + v / ticks[-1] * pw  # noqa: E731
    out = [f'<svg viewBox="0 0 {width} {height}" role="img" aria-labelledby="{chart_id}-title">']
    for t in ticks:
        x = sx(t)
        out.append(f'<line x1="{x:.1f}" x2="{x:.1f}" y1="0" y2="{height - 24}" stroke="var(--grid)" stroke-width="1"/>')
        out.append(f'<text x="{x:.1f}" y="{height - 8}" text-anchor="middle">{esc(tick(t))}</text>')
    out.append(f'<line x1="{ml}" x2="{ml}" y1="0" y2="{height - 24}" stroke="var(--axis)" stroke-width="1"/>')
    for i, r in enumerate(rows):
        y = i * (bar + gap) + 4
        out.append(f'<text x="{ml - 10}" y="{y + bar / 2 + 4:.1f}" text-anchor="end" class="label-mid">{esc(r["label"])}</text>')
        if r["value"] is None:
            out.append(f'<text x="{ml + 8}" y="{y + bar / 2 + 4:.1f}" class="label-mid">✕ {esc(short_error(r.get("error")))}</text>')
            continue
        w = max(sx(r["value"]) - ml, 1.0)
        rad = min(4.0, w / 2)
        # Square at the baseline, 4 px rounded data end.
        d = (
            f"M{ml},{y} H{ml + w - rad:.1f} Q{ml + w:.1f},{y} {ml + w:.1f},{y + rad:.1f} "
            f"V{y + bar - rad:.1f} Q{ml + w:.1f},{y + bar} {ml + w - rad:.1f},{y + bar} H{ml} Z"
        )
        tip = [{"v": t[0], "k": t[1], "color": "var(--series-1)" if j == 0 else None} for j, t in enumerate(r["tip"])]
        out.append(
            f'<rect class="hit" x="{ml}" y="{y - gap / 2}" width="{pw}" height="{bar + gap}" fill="transparent" tabindex="0" '
            f"data-tip='{esc(json.dumps(tip))}'/>"
            f'<path class="mark" d="{d}" fill="var(--series-1)" pointer-events="none"/>'
            f'<text x="{ml + w + 8:.1f}" y="{y + bar / 2 + 4:.1f}" class="label-strong">{esc(v_fmt(r["value"]))}</text>'
        )
    out.append("</svg>")
    return "".join(out)


def short_error(text) -> str:
    """One readable line for a failure message."""
    t = str(text or "failed")
    low = t.lower()
    if "out of memory" in low or "failed to allocate" in low or "illegal memory access" in low:
        return "out of GPU memory"
    if "timed out" in low:
        return t
    return (t[:90] + "…") if len(t) > 90 else t


def table(headers: list[str], rows: list[list]) -> str:
    out = ["<table><thead><tr>"] + [f"<th>{esc(h)}</th>" for h in headers] + ["</tr></thead><tbody>"]
    for row in rows:
        out.append("<tr>")
        for cell in row:
            if isinstance(cell, tuple) and cell[0] == "fail":
                out.append(f'<td class="fail">✕ {esc(short_error(cell[1]))}</td>')
            else:
                out.append(f"<td>{esc(cell)}</td>")
        out.append("</tr>")
    out.append("</tbody></table>")
    return "".join(out)


def card(card_id: str, title: str, subtitle: str, chart_html: str, table_html: str) -> str:
    return (
        f'<figure class="card" aria-labelledby="{card_id}-title" style="margin:12px 0">'
        f'<div class="card-head"><div><h3 id="{card_id}-title">{esc(title)}</h3><p>{esc(subtitle)}</p></div>'
        f'<button data-toggle="{card_id}-table" aria-expanded="false">Show table</button></div>'
        f"{chart_html}"
        f'<div id="{card_id}-table" class="table-wrap hidden">{table_html}</div></figure>'
    )


# ---------------------------------------------------------------------------------------------
# Sections
# ---------------------------------------------------------------------------------------------
def _ok(rows):
    return [r for r in rows if "error" not in r and "skipped" not in r]


def _skips(rows):
    return [r["skipped"] for r in rows if "skipped" in r and len(r) == 1]


def section_system(data: dict) -> str:
    s = data["system"]
    cpu, mem, gpu, power, sw = s["cpu"], s["memory"], s["gpu"], s["power"], s["software"]
    devices = gpu["devices"]
    gpu_desc = "; ".join(f"{d['name']} ({d['memory_GB']} GB, compute {d['compute_capability']})" for d in devices) or "none usable"
    items = [
        ("Machine", s.get("machine") or s["hostname"]),
        ("CPU", f"{cpu['name']} — {cpu['physical_cores']} cores / {cpu['logical_cores']} threads"
         + (f", up to {cpu['max_mhz']} MHz" if cpu.get("max_mhz") else "")),
        ("GPU", gpu_desc),
        ("GPU memory", ", ".join(f"{d['memory_GB']} GB total, {d['free_memory_GB']} GB free at start" for d in devices) or "–"),
        ("GPU driver", ", ".join(str(d.get("driver") or "–") for d in devices) or "–"),
        ("RAM", f"{mem['total_GB']} GB ({mem['available_GB']} GB available at start), swap {mem['swap_GB']} GB"),
        ("OS", f"{s['os']} (kernel {s['kernel']})"),
        ("Power", "battery" if power.get("on_battery") else ("AC" if power.get("on_battery") is False else "–")
         + (f", profile {power['platform_profile']}" if power.get("platform_profile") else "")),
        ("CPU governor", cpu.get("governor") or "–"),
        ("Software", ", ".join(f"{k} {v}" for k, v in sw.items() if v)),
        ("CUDA toolkit / driver API", f"{gpu.get('cuda_toolkit') or '–'} / {gpu.get('cuda_driver_api') or '–'}"),
        ("PCI display devices", "; ".join(gpu.get("pci_display_devices") or []) or "–"),
    ]
    gpu_name = devices[0]["name"] if devices else "none"
    gpu_note = f"{devices[0]['memory_GB']} GB" if devices else "CUDA unavailable"
    tiles = (
        '<div class="tiles">'
        f'<div class="tile"><div class="label">GPU</div><div class="value" style="font-size:18px">{esc(gpu_name)}</div>'
        f'<div class="note">{esc(gpu_note)}</div></div>'
        f'<div class="tile"><div class="label">CPU threads</div><div class="value">{esc(cpu["logical_cores"])}</div><div class="note">{esc(cpu["physical_cores"])} physical cores</div></div>'
        f'<div class="tile"><div class="label">RAM</div><div class="value">{esc(mem["total_GB"])} GB</div><div class="note">{esc(mem["available_GB"])} GB available</div></div>'
        "</div>"
    )
    alerts = ""
    if gpu.get("problem"):
        alerts += f'<div class="alert"><strong>⚠ GPU problem</strong> {esc(gpu["problem"])}</div>'
    if power.get("on_battery"):
        alerts += ('<div class="alert warn"><strong>⚠ On battery</strong> Laptop CPU and GPU clocks are reduced on battery; '
                   "connect AC power for comparable results.</div>")
    dl = "".join(f"<dt>{esc(k)}</dt><dd>{esc(v)}</dd>" for k, v in items)
    return f'<h2>Machine</h2>{alerts}{tiles}<div class="card"><dl class="sys">{dl}</dl></div>'


def section_headline(data: dict) -> str:
    """The one number: RTF of the default 4 m regolith drive, if it ran."""
    reg = _ok(data["suites"].get("regolith", []))
    ref = next((r for r in reg if r.get("distance_m") == 4.0 and r.get("voxel_m") == 0.04 and r.get("mpm_iterations") == 60
                and r.get("bed_depth_m") == 0.30), None)
    rigid = _ok(data["suites"].get("rigid", []))
    best_rigid = max(rigid, key=lambda r: r["real_time_factor"], default=None)
    if ref is None and best_rigid is None:
        return ""
    parts = ['<div class="tiles" style="grid-template-columns: 2fr 1fr 1fr">']
    if ref is not None:
        particles = f"{ref['particles']:,}"
        parts.append(
            '<div class="tile"><div class="label">Real-time factor, default 4 m regolith drive</div>'
            f'<div class="hero">{esc(fmt(ref["real_time_factor"]))}</div>'
            f'<div class="note">{esc(particles)} particles, '
            f'{esc(fmt(1 / ref["real_time_factor"]))} s of wall time per simulated second</div></div>'
        )
    if best_rigid is not None:
        parts.append(
            '<div class="tile"><div class="label">Fastest rigid-ground setup</div>'
            f'<div class="value">{esc(fmt(best_rigid["real_time_factor"]))}</div>'
            f'<div class="note">{esc(best_rigid["mode"])}, {esc(best_rigid["substeps"])} substep(s)</div></div>'
        )
    par = [r for r in _ok(data["suites"].get("parallel", [])) if r.get("scene") == "rigid" and r.get("mode") == "worlds"]
    best_par = max(par, key=lambda r: r["aggregate_sim_s_per_wall_s"], default=None)
    if best_par is not None:
        parts.append(
            '<div class="tile"><div class="label">Best batched throughput</div>'
            f'<div class="value">{esc(fmt(best_par["aggregate_sim_s_per_wall_s"]))}</div>'
            f'<div class="note">simulated s per wall s, {esc(best_par["rovers"])} rovers, sensors: {esc(best_par["sensors"])}</div></div>'
        )
    parts.append("</div>")
    return "".join(parts)


def section_regolith(rows: list[dict]) -> str:
    out = ["<h2>Regolith: real-time factor vs particle count</h2>",
           "<p>Rover two-way coupled to implicit-MPM regolith, no sensors, 10 ms frames. Each point is a fresh process.</p>"]
    for skip in _skips(rows):
        out.append(f'<div class="alert warn"><strong>Skipped</strong> {esc(skip)}</div>')
    base = [r for r in rows if "skipped" not in r and r.get("mpm_iterations") == 60]
    ok = sorted(_ok(base), key=lambda r: r["particles"])
    if ok:
        pts = [
            (r["particles"], r["real_time_factor"],
             [(fmt(r["real_time_factor"]), "real-time factor"), (f"{r['particles']:,}", "particles"),
              (f"{r['voxel_m'] * 100:g} cm", "voxel"), (f"{1e3 * r['frame_wall_s']:.0f} ms", "per 10 ms frame"),
              (f"{r['gpu_mem_peak_GB']:.2f} GB" if r.get("gpu_mem_peak_GB") else "–", "GPU pool peak")])
            for r in ok
        ]
        chart = line_chart("reg-rtf", [{"name": "RTF", "color_var": "--series-1", "points": pts}],
                           "Regolith particles", "Real-time factor", log_x=True, log_y=True)
        trows = []
        for r in sorted(base, key=lambda r: (r.get("particles") or 0)):
            if "error" in r:
                trows.append([f"{r['distance_m']} m, {r['voxel_m'] * 100:g} cm voxel", "–", "–", "–", "–", "–", ("fail", r["error"])])
                continue
            b = r["breakdown_s"]
            trows.append([
                f"{r['distance_m']} m, {r['voxel_m'] * 100:g} cm voxel, {r['bed_depth_m']} m deep",
                f"{r['particles']:,}", f"{1e3 * r['frame_wall_s']:.1f}", fmt(r["real_time_factor"]),
                f"{1e3 * b['mpm']:.1f}", f"{1e3 * b['rigid_mujoco']:.1f}",
                f"{r['gpu_mem_peak_GB']:.2f}" if r.get("gpu_mem_peak_GB") else "–",
            ])
        failed = [r for r in base if "error" in r]
        if failed:
            beds = ", ".join(f"{r['distance_m']} m bed at {r['voxel_m'] * 100:g} cm" for r in failed)
            chart += f'<p style="margin-top:8px">✕ Did not run: {esc(beds)} ({esc(short_error(failed[0]["error"]))}).</p>'
        out.append(card("reg-rtf", "Real-time factor (log–log)",
                        "Higher is faster. 1.0 = real time.", chart,
                        table(["Bed", "Particles", "Frame (ms)", "RTF", "MPM (ms)", "MuJoCo (ms)", "GPU peak (GB)"], trows)))
        if len(ok) >= 2:
            n = [r["particles"] for r in ok]
            t = [r["frame_wall_s"] * 1e3 for r in ok]
            k = len(n)
            mx, my = sum(n) / k, sum(t) / k
            b = sum((a - mx) * (c - my) for a, c in zip(n, t)) / (sum((a - mx) ** 2 for a in n) or 1)
            a = my - b * mx
            ss = sum((c - (a + b * x)) ** 2 for x, c in zip(n, t))
            st = sum((c - my) ** 2 for c in t) or 1
            out.append(
                '<div class="card"><h3>Cost model (least squares)</h3>'
                f'<p>frame time ≈ <strong>{a:.1f} ms</strong> + <strong>{b * 1e5:.1f} ms per 100,000 particles</strong> '
                f"(R² = {1 - ss / st:.3f}). RTF ≈ 10 ms / frame time.</p></div>"
            )
    it = [r for r in _ok(rows) if r.get("distance_m") == 4.0 and r.get("voxel_m") == 0.04 and r.get("bed_depth_m") == 0.30]
    if len({r["mpm_iterations"] for r in it}) > 1:
        it = sorted(it, key=lambda r: r["mpm_iterations"])
        pts = [(r["mpm_iterations"], r["real_time_factor"],
                [(fmt(r["real_time_factor"]), "real-time factor"), (str(r["mpm_iterations"]), "iteration cap"),
                 (f"{1e3 * r['breakdown_s']['mpm']:.0f} ms", "MPM per frame")]) for r in it]
        chart = line_chart("reg-it", [{"name": "RTF", "color_var": "--series-1", "points": pts}],
                           "Rheology iteration cap", "Real-time factor", x_fmt=lambda v: f"{v:g}")
        trows = [[str(r["mpm_iterations"]), fmt(r["real_time_factor"]), f"{1e3 * r['breakdown_s']['mpm']:.1f}"] for r in it]
        out.append(card("reg-it", "Rheology iteration cap (4 m bed)",
                        "The MPM solver uses its full iteration budget every step; the default is 60.", chart,
                        table(["Iteration cap", "RTF", "MPM (ms/frame)"], trows)))
    return "".join(out)


def section_rigid(rows: list[dict]) -> str:
    out = ["<h2>Rigid ground, no regolith</h2>",
           "<p>Same rover, drives and 10 ms frame on a rigid plane, no sensors.</p>"]
    for skip in _skips(rows):
        out.append(f'<div class="alert warn"><strong>Skipped</strong> {esc(skip)}</div>')
    names = {"gpu": "GPU, Python loop", "gpu-graph": "GPU, CUDA graph", "cpu": "CPU MuJoCo"}
    bars = []
    for r in [r for r in rows if "skipped" not in r]:
        label = f"{names.get(r['mode'], r['mode'])}, {r['substeps']} substep{'s' if r['substeps'] != 1 else ''}"
        if "error" in r:
            bars.append({"label": label, "value": None, "error": r["error"], "tip": []})
            continue
        bars.append({"label": label, "value": r["real_time_factor"],
                     "tip": [(fmt(r["real_time_factor"]), "real-time factor"), (f"{1e3 * r['frame_wall_s']:.2f} ms", "per frame"),
                             (f"{r['measured_speed_m_s']:.3f} m/s", "rover speed")]})
    if bars:
        trows = [[b["label"], fmt(b["value"]) if b["value"] is not None else ("fail", b.get("error", ""))] for b in bars]
        out.append(card("rigid", "Real-time factor by solver setup", "Higher is faster.",
                        bar_chart("rigid", bars, "RTF"), table(["Setup", "RTF"], trows)))
    return "".join(out)


def section_sensors(rows: list[dict]) -> str:
    out = ["<h2>Sensor cost</h2>",
           "<p>Sensors render at 10 Hz and are copied to host memory, never written to disk.</p>"]
    for skip in _skips(rows):
        out.append(f'<div class="alert warn"><strong>Skipped</strong> {esc(skip)}</div>')
    labels = {"none": "a) none", "lidar": "b) lidar only", "1cam": "c) one camera", "2cam": "d) two cameras",
              "4cam": "four cameras", "all": "four cameras + lidar"}
    for scene, title in (("rigid", "Rigid ground"), ("regolith", "Regolith (1.09M particles)")):
        sel = [r for r in rows if r.get("scene") == scene and "skipped" not in r]
        if not sel:
            continue
        base = next((r["real_time_factor"] for r in sel if r.get("sensors") == "none" and "error" not in r), None)
        bars, trows = [], []
        for r in sel:
            label = labels.get(r["sensors"], r["sensors"])
            if "error" in r:
                bars.append({"label": label, "value": None, "error": r["error"], "tip": []})
                trows.append([label, ("fail", r["error"]), "", ""])
                continue
            per = 1e3 * r["sensors_s"] / r["sensor_updates"] if r["sensor_updates"] else 0.0
            change = "–" if base is None or r["sensors"] == "none" else f"{100 * (r['real_time_factor'] / base - 1):+.0f} %"
            bars.append({"label": label, "value": r["real_time_factor"],
                         "tip": [(fmt(r["real_time_factor"]), "real-time factor"), (change, "vs no sensors"),
                                 (f"{per:.1f} ms", "render per update")]})
            trows.append([label, fmt(r["real_time_factor"]), change, f"{per:.1f}" if per else "–"])
        device = sel[0].get("device", "")
        note = " (CPU MuJoCo and CPU ray tracing)" if device == "cpu" else ""
        out.append(card(f"sens-{scene}", f"{title}{note}", "Higher is faster.", bar_chart(f"sens-{scene}", bars, "RTF"),
                        table(["Sensors", "RTF", "Change", "Render per update (ms)"], trows)))
    return "".join(out)


def section_parallel(rows: list[dict]) -> str:
    out = ["<h2>Parallel simulations</h2>",
           "<p>All simulations run at once on one GPU over the same wall-clock window. "
           "<em>Separate processes</em> time-share the GPU; <em>batched worlds</em> are N rovers in one model and one process. "
           "Total = simulated seconds per wall second, summed over all simulations.</p>"]
    for skip in _skips(rows):
        out.append(f'<div class="alert warn"><strong>Skipped</strong> {esc(skip)}</div>')
    groups = [
        ("rigid", "processes", "all", "Rigid ground, separate processes, all sensors"),
        ("rigid", "worlds", "all", "Rigid ground, batched worlds, all sensors"),
        ("rigid", "worlds", "none", "Rigid ground, batched worlds, no sensors"),
        ("regolith", "processes", "all", "Regolith 1.09M particles, separate processes, all sensors"),
        ("regolith@0.06", "processes", "all", "Regolith 6 cm voxel, separate processes, all sensors"),
    ]
    summary_rows = []
    fit_rows = []
    series = []
    slot = 0
    for scene, mode, sensors, title in groups:
        sel = [r for r in rows if r.get("scene") == scene and r.get("mode") == mode and r.get("sensors") == sensors]
        if not sel:
            continue
        ok = [r for r in sel if "error" not in r and "skipped" not in r]
        fits = max((r["rovers"] for r in ok), default=0)
        for r in sel:
            n = r.get("processes", 1) * r.get("worlds_per_process", 1)
            if "skipped" in r:
                summary_rows.append([title, f"{n:,}", "–", "–", "–", ("fail", "skipped: " + r["skipped"])])
            elif "error" in r:
                summary_rows.append([title, f"{n:,}", "–", "–", f"{r.get('gpu_mem_used_peak_GB', 0):.2f}", ("fail", r["error"])])
            else:
                summary_rows.append([title, f"{n:,}", fmt(r["rtf_per_simulation"]), fmt(r["aggregate_sim_s_per_wall_s"]),
                                     f"{r['gpu_mem_used_peak_GB']:.2f}", "✓ ran"])
        if ok and scene == "rigid" and slot < 3:
            pts = [(r["rovers"], r["aggregate_sim_s_per_wall_s"],
                    [(fmt(r["aggregate_sim_s_per_wall_s"]), "total sim-s per wall-s"), (f"{r['rovers']:,}", "simulations"),
                     (fmt(r["rtf_per_simulation"]), "RTF each"), (f"{r['gpu_mem_used_peak_GB']:.2f} GB", "GPU memory")])
                   for r in sorted(ok, key=lambda r: r["rovers"])]
            series.append({"name": title.replace("Rigid ground, ", ""), "color_var": f"--series-{slot + 1}", "points": pts})
            slot += 1
        fit_rows.append([title, f"{fits:,}" if fits else "none"])
    if series:
        out.append(card("par", "Total throughput vs number of simulations (rigid ground)",
                        "Flat = the GPU is shared without gain; rising = batching adds throughput. Log–log.",
                        line_chart("par", series, "Simulations running at once", "Total sim-s per wall-s",
                                   x_fmt=lambda v: f"{v:g}", log_x=True, log_y=True),
                        table(["Configuration", "Simulations", "RTF each", "Total", "GPU used (GB)", "Status"], summary_rows)))
    elif summary_rows:
        out.append('<div class="card">' + table(["Configuration", "Simulations", "RTF each", "Total", "GPU used (GB)", "Status"], summary_rows) + "</div>")
    if fit_rows:
        out.append('<div class="card"><h3>Most simulations that ran at once</h3>'
                   "<p>Larger counts ran out of GPU memory, or were not attempted after a smaller count failed.</p>"
                   + table(["Configuration", "Most that fit"], fit_rows) + "</div>")
    reg = [r for r in rows if str(r.get("scene", "")).startswith("regolith")]
    if reg:
        trows = []
        names = {"regolith": "1.09M particles (4 cm voxel)", "regolith@0.06": "325k particles (6 cm voxel)"}
        for r in reg:
            n = r.get("processes", 1)
            r = dict(r, scene=names.get(r["scene"], r["scene"]))
            if "skipped" in r:
                trows.append([r["scene"], str(n), "–", "–", "–", ("fail", "skipped")])
            elif "error" in r:
                trows.append([r["scene"], str(n), "–", "–", f"{r.get('gpu_mem_used_peak_GB', 0):.2f}", ("fail", r["error"])])
            else:
                trows.append([r["scene"], str(n), fmt(r["rtf_per_simulation"]), fmt(r["aggregate_sim_s_per_wall_s"]),
                              f"{r['gpu_mem_used_peak_GB']:.2f}", "✓ ran"])
        out.append('<div class="card"><h3>Regolith in parallel</h3>'
                   "<p>GPU memory, not compute, decides how many regolith runs fit.</p>"
                   + table(["Bed", "Processes", "RTF each", "Total", "GPU used (GB)", "Status"], trows) + "</div>")
    return "".join(out)


def render_html(data: dict) -> str:
    s = data["system"]
    title = f"PROMISE Newton benchmarks — {s.get('machine') or s['hostname']}"
    status = f"finished {data['finished']}" if data.get("finished") else "in progress (partial results)"
    suites = data["suites"]
    body = [
        '<div class="toolbar"><button id="theme" type="button">Toggle light/dark</button></div>',
        f"<h1>{esc(title)}</h1>",
        f'<div class="sub">Started {esc(data["started"])}, {esc(status)}. Plan: {esc(data["plan"])}. '
        f"Command: <code>{esc(data['command'])}</code></div>",
        section_headline(data),
        section_system(data),
    ]
    if "regolith" in suites:
        body.append(section_regolith(suites["regolith"]))
    if "rigid" in suites:
        body.append(section_rigid(suites["rigid"]))
    if "sensors" in suites:
        body.append(section_sensors(suites["sensors"]))
    if "parallel" in suites:
        body.append(section_parallel(suites["parallel"]))
    body.append(
        "<h2>Notes</h2><p>Real-time factor (RTF) = simulated time ÷ wall time; 1.0 is real time. "
        "Times include GPU synchronization. Laptop GPUs vary by ±5 % between runs with clock and temperature. "
        "Raw data: <code>results.json</code> next to this file.</p>"
    )
    return (
        "<!doctype html><html lang='en'><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width, initial-scale=1'>"
        f"<title>{esc(title)}</title><style>{CSS}</style></head>"
        f"<body><div class='viz-root'><main>{''.join(body)}</main>"
        f"<div id='tooltip' class='tooltip' role='status'></div></div><script>{SCRIPT}</script></body></html>"
    )
