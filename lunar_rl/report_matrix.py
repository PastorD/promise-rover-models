"""Report: success matrix over grade and terrain frequency for every controller.

    python -m lunar_rl.report_matrix --matrix lunar_rl/report_matrix/matrix.json

Writes index.html next to the matrix file. Earlier reports are not read or changed.
"""

import argparse
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np

from .report import HEAD, MIDDLE
from .soil import SPECTRAL_SPREAD, SPECTRAL_WAVES

NAMES = {
    "naive_4": "Naive 4 rad/s", "pid_4": "PID lane keeper, 4 rad/s", "learned_4": "Learned, 4 rad/s",
    "naive_8": "Naive 8 rad/s", "pid_8": "PID lane keeper, 8 rad/s", "learned_8": "Learned, 8 rad/s",
}
ORDER = ["naive_4", "pid_4", "learned_4", "naive_8", "pid_8", "learned_8"]


def summarize(matrix):
    out = {}
    for name, entry in matrix["results"].items():
        runs = entry["runs"]
        s = np.array([r["success"] for r in runs])  # runs x grades x wavelengths
        d = np.array([r["distance"] for r in runs])
        causes = {k: np.array([r["causes"][k] for r in runs]).mean(0).round(4).tolist() for k in runs[0]["causes"]}
        out[name] = {
            "limit": entry["limit"],
            "mean": s.mean(0).round(4).tolist(),
            # Spread of the 5 run means, as one standard deviation across runs.
            "std": s.std(0, ddof=1).round(4).tolist() if len(runs) > 1 else np.zeros_like(s[0]).tolist(),
            "distance": d.mean(0).round(3).tolist(),
            "causes": causes,
            "overall": float(s.mean()),
        }
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--matrix", type=Path, required=True)
    args = parser.parse_args()
    matrix = json.loads(args.matrix.read_text())
    stats = summarize(matrix)
    order = [k for k in ORDER if k in stats]
    best = max(order, key=lambda k: stats[k]["overall"])
    data = {
        "grades": matrix["grades"], "wavelengths": matrix["wavelengths"], "height": matrix["height"],
        "lanes": matrix["lanes"], "seeds": matrix["seeds"], "stats": stats, "order": order, "names": NAMES,
        "best": best, "waves": SPECTRAL_WAVES, "spread": SPECTRAL_SPREAD,
        "rms_slope": [round(math.degrees(math.atan(matrix["height"] * 2 * math.pi / w / math.sqrt(2))), 1)
                      for w in matrix["wavelengths"]],
        "out": str(args.matrix.parent),
    }
    page = HEAD + BODY + MIDDLE + RENDER + TAIL
    page = page.replace("__TITLE__", "PROMISE lunar climb: success over grade and terrain frequency")
    page = page.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    page = page.replace("__GENERATED__", datetime.now().strftime("%Y-%m-%d %H:%M"))
    out = args.matrix.parent / "index.html"
    out.write_text(page)
    print(f"Report written to {out}")


BODY = r"""<div class="toolbar"><button id="theme" type="button" aria-label="Toggle light or dark theme">Theme</button></div>
<header>
  <h1>Where each controller stops climbing</h1>
  <p id="intro"></p>
</header>

<section class="card" style="margin-top:24px">
  <div class="kpis" id="kpis"></div>
</section>

<h2>Success matrices</h2>
<p class="lede" id="matrix-lede"></p>
<div class="legend" id="scale" style="margin-bottom:12px"></div>
<div class="grid3" id="matrices"></div>

<h2>Best controller at each cell</h2>
<p class="lede" id="diff-lede"></p>
<div class="grid2" id="diffs"></div>

<h2>Why the hardest cells fail</h2>
<p class="lede" id="cause-lede"></p>
<div class="grid2" id="causes"></div>

<h2>The terrain axis</h2>
<div class="card method">
<dl id="terrain"></dl>
</div>

<h2>Reproduce</h2>
<pre id="repro"></pre>

<h2>Limits</h2>
<div class="card">
<ul class="caveats" id="limits"></ul>
</div>
<p class="note" style="margin-top:24px">Generated __GENERATED__ by <code>python -m lunar_rl.report_matrix</code>.</p>
"""

RENDER = r"""
// Sequential blue ramp (palette.md, steps 100 -> 700) for success, light = low. This is continuous magnitude, so the
// near-zero step may recede toward the surface. Each cell also prints its value, and the panel has a table view.
const RAMP = ["#cce3fd", "#b6d5f8", "#9dc8f7", "#84b9f3", "#6aabf1", "#519ced", "#338ced", "#257de0", "#2370cd", "#1b64be", "#1757ac", "#0f4a96", "#0e3d7e"];
const rampColor = v => RAMP[Math.max(0, Math.min(RAMP.length - 1, Math.round(v * (RAMP.length - 1))))];
const inkOn = v => v >= 0.55 ? "#ffffff" : "#191919";

function heatmap(container, { title, sub, rows, cols, rowLabel, colLabel, value, label, detail }) {
  const fig = h("figure", { class: "card" }, container);
  const cap = h("figcaption", {}, fig, title);
  if (sub) h("span", { class: "sub" }, cap, sub);
  const wrap = h("div", { class: "chart" }, fig);
  const cw = 52, ch = 30, m = { l: 46, t: 8, r: 6, b: 38 };
  const W = m.l + cols.length * cw + m.r, H = m.t + rows.length * ch + m.b;
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": title }, wrap);
  const tip = h("div", { class: "tooltip" }, wrap);
  // Rows run from the steepest grade at the top to the gentlest at the bottom.
  rows.forEach((r, i) => {
    const y = m.t + (rows.length - 1 - i) * ch;
    const t = el("text", { x: m.l - 6, y: y + ch / 2 + 4, "text-anchor": "end" }, svg); t.textContent = r + "°";
    cols.forEach((c, j) => {
      const x = m.l + j * cw, v = value(i, j);
      const rect = el("rect", { x: x + 1, y: y + 1, width: cw - 2, height: ch - 2, rx: 3, fill: rampColor(v), tabindex: 0, "data-v": v }, svg);
      const tx = el("text", { x: x + cw / 2, y: y + ch / 2 + 4, "text-anchor": "middle", style: `fill:${inkOn(v)};font-size:11px` }, svg);
      tx.textContent = label(i, j);
      const on = () => { tip.replaceChildren(); h("div", { class: "t-head" }, tip, `${r}° grade, ${c} m wavelength`);
        for (const line of detail(i, j)) { const row = h("div", { class: "t-row" }, tip); h("b", {}, row, line[0]); h("span", {}, row, line[1]); }
        const bb = wrap.getBoundingClientRect(); tip.style.left = Math.min((x + cw) / W * bb.width + 6, bb.width - tip.offsetWidth - 4) + "px";
        tip.style.top = Math.max(0, y / H * bb.height - 10) + "px"; tip.style.opacity = 1; rect.setAttribute("stroke", "var(--text-primary)"); rect.setAttribute("stroke-width", 1.5); };
      const off = () => { tip.style.opacity = 0; rect.removeAttribute("stroke"); };
      rect.addEventListener("pointerenter", on); rect.addEventListener("focus", on);
      rect.addEventListener("pointerleave", off); rect.addEventListener("blur", off);
    });
  });
  cols.forEach((c, j) => { const t = el("text", { x: m.l + j * cw + cw / 2, y: m.t + rows.length * ch + 14, "text-anchor": "middle" }, svg); t.textContent = c; });
  const xl = el("text", { x: m.l + cols.length * cw / 2, y: H - 6, "text-anchor": "middle", class: "axis-title" }, svg); xl.textContent = colLabel;
  const yl = el("text", { x: 4, y: m.t - 1, class: "axis-title" }, svg); yl.textContent = rowLabel;
  tableToggle(fig, ["grade", ...cols.map(c => `${c} m`)], rows.map((r, i) => [r + "°", ...cols.map((_, j) => label(i, j))]));
  return fig;
}

function render() {
  const D = DATA, S = D.stats, G = D.grades, Wl = D.wavelengths, N = D.names;
  const pct = v => fmt(100 * v, 0) + "%";
  const best = D.best, B = S[best];
  const iMax = G.length - 1, jMax = Wl.length - 1;
  document.getElementById("intro").textContent =
    `Six controllers on a ${G.length} × ${Wl.length} grid of grade and terrain frequency. Each cell averages ${D.seeds.length} independent runs of ${D.lanes} lanes, ${D.seeds.length * D.lanes} lanes per cell and ${(D.seeds.length * D.lanes * G.length * Wl.length).toLocaleString()} per controller. ` +
    `The roughness axis changes the bump wavelength from ${Wl[0]} m to ${Wl[jMax]} m at a fixed ${fmt(100 * D.height, 0)} cm RMS bump height, so rougher here means more frequent bumps, not taller ones. ` +
    `Every run draws new random bump directions and phases. ` +
    `Each axis ends where the best controller in that row or column climbs less than half the lanes. At ${G[iMax]}° no controller climbs more than ${pct(Math.max(...D.order.flatMap(k => S[k].mean[iMax])))} of lanes on any terrain. At ${Wl[jMax]} m no controller climbs more than ${pct(Math.max(...D.order.flatMap(k => S[k].mean.map(r => r[jMax]))))}, even on flat ground.`;

  const kpis = document.getElementById("kpis"); kpis.replaceChildren();
  const ranking = [...D.order].sort((a, b) => S[b].overall - S[a].overall);
  for (const k of ranking) { const t = h("div", { class: "kpi" }, kpis); h("div", { class: "label" }, t, N[k]); h("div", { class: "value" }, t, pct(S[k].overall)); h("div", { class: "sub" }, t, `mean over all ${G.length * Wl.length} cells`); }

  document.getElementById("matrix-lede").textContent = `Share of lanes reaching 8 m, mean of ${D.seeds.length} runs. Darker is more successful. Hover a cell for the run-to-run spread, mean progress and failure causes. Each panel has a table view.`;
  const sc = document.getElementById("scale"); sc.replaceChildren();
  for (const v of [0, 0.25, 0.5, 0.75, 1]) { const it = h("span", {}, sc); const k = h("span", { class: "key box" }, it); k.style.background = rampColor(v); it.append(pct(v)); }
  const mx = document.getElementById("matrices"); mx.replaceChildren();
  for (const k of D.order) {
    const s = S[k];
    heatmap(mx, { title: N[k], sub: `wheel limit ${s.limit} rad/s, ${pct(s.overall)} overall`, rows: G, cols: Wl, rowLabel: "grade", colLabel: "bump wavelength (m), smooth → rough",
      value: (i, j) => s.mean[i][j], label: (i, j) => fmt(100 * s.mean[i][j], 0),
      detail: (i, j) => [[pct(s.mean[i][j]), `success, ±${fmt(100 * s.std[i][j], 0)} across runs`], [s.distance[i][j].toFixed(1) + " m", "mean progress"],
        [pct(s.causes.lane[i][j]), "left the lane"], [pct(s.causes.stall[i][j]), "stalled"], [pct(s.causes.tilt[i][j]), "tipped"]] });
  }

  // Best-in-cell and PID minus learned, per wheel limit.
  const df = document.getElementById("diffs"); df.replaceChildren();
  const fig = h("figure", { class: "card" }, df);
  h("figcaption", {}, fig, "Which controller climbs most at each cell");
  h("span", { class: "sub" }, fig.firstChild, "Ties within 3 points list every controller in the tie. A blank cell means no controller climbs any lane.");
  const tbl = h("table", { style: "margin-top:8px" }, fig);
  const th = h("tr", {}, h("thead", {}, tbl)); ["grade", ...Wl.map(w => `${w} m`)].forEach(c => h("th", {}, th, c));
  const tb = h("tbody", {}, tbl);
  const short = { naive_4: "N4", pid_4: "P4", learned_4: "L4", naive_8: "N8", pid_8: "P8", learned_8: "L8" };
  for (let i = iMax; i >= 0; i--) {
    const r = h("tr", {}, tb); h("td", {}, r, G[i] + "°");
    for (let j = 0; j <= jMax; j++) {
      const top = Math.max(...D.order.map(k => S[k].mean[i][j]));
      const who = top < 0.005 ? "" : D.order.filter(k => S[k].mean[i][j] >= top - 0.03).map(k => short[k]).join(" ");
      h("td", {}, r, who ? `${who} ${pct(top)}` : "–");
    }
  }
  h("p", { class: "note", style: "margin:8px 0 0" }, fig, "N = naive, P = PID lane keeper, L = learned; 4 and 8 are the wheel limits in rad/s.");
  for (const lim of [8, 4]) {
    const p = S[`pid_${lim}`], l = S[`learned_${lim}`];
    if (!p || !l) continue;
    const g2 = h("figure", { class: "card" }, df);
    const cap = h("figcaption", {}, g2, `PID minus learned, ${lim} rad/s`);
    h("span", { class: "sub" }, cap, "points of success; positive means the PID climbs more lanes");
    const t2 = h("table", { style: "margin-top:8px" }, g2);
    const h2 = h("tr", {}, h("thead", {}, t2)); ["grade", ...Wl.map(w => `${w} m`)].forEach(c => h("th", {}, h2, c));
    const b2 = h("tbody", {}, t2);
    for (let i = iMax; i >= 0; i--) {
      const r = h("tr", {}, b2); h("td", {}, r, G[i] + "°");
      for (let j = 0; j <= jMax; j++) {
        const d = 100 * (p.mean[i][j] - l.mean[i][j]);
        const se = 100 * Math.sqrt((p.std[i][j] ** 2 + l.std[i][j] ** 2) / D.seeds.length);
        const td = h("td", {}, r, (d > 0 ? "+" : "") + fmt(d, 0));
        if (Math.abs(d) > 2 * se && Math.abs(d) >= 5) td.style.fontWeight = "600";
      }
    }
    h("p", { class: "note", style: "margin:8px 0 0" }, g2, "Bold: the gap exceeds 5 points and twice its standard error over the runs.");
  }
  const leaderText = () => {
    const lead = Object.fromEntries(D.order.map(k => [k, 0])); let live = 0;
    G.forEach((_, i) => Wl.forEach((_, j) => { const top = Math.max(...D.order.map(k => S[k].mean[i][j])); if (top < 0.05) return; live++;
      D.order.forEach(k => { if (S[k].mean[i][j] >= top - 0.03) lead[k]++; }); }));
    const ranked = D.order.filter(k => lead[k]).sort((a, b) => lead[b] - lead[a]);
    const r0 = 0, smooth = 0, j15 = Wl.indexOf(1.5) >= 0 ? Wl.indexOf(1.5) : jMax - 2;
    return `Of the ${live} cells where some controller climbs at least 5% of lanes, ${ranked.map(k => `${N[k]} is best or within 3 points of best in ${lead[k]}`).join(", ")}. ` +
      `The wheel limit trades off between the two axes. On rough, gentle terrain the 4 rad/s PID climbs ${pct(S.pid_4.mean[r0][j15])} at ${G[r0]}° and ${Wl[j15]} m, and the 8 rad/s PID climbs ${pct(S.pid_8.mean[r0][j15])}. The faster rover is knocked out of the lane more often (${pct(S.pid_8.causes.lane[r0][j15])} against ${pct(S.pid_4.causes.lane[r0][j15])} lane exits). ` +
      `On steep, smooth terrain it is the reverse: at ${G[iMax - 1]}° and ${Wl[smooth]} m the 8 rad/s PID climbs ${pct(S.pid_8.mean[iMax - 1][smooth])} and the 4 rad/s PID ${pct(S.pid_4.mean[iMax - 1][smooth])}.`;
  };
  const wins = (a, b) => S[a] && S[b] ? G.flatMap((_, i) => Wl.map((_, j) => S[a].mean[i][j] - S[b].mean[i][j])) : [];
  const w8 = wins("pid_8", "learned_8"), w4 = wins("pid_4", "learned_4");
  const count = (arr, f) => arr.filter(f).length;
  document.getElementById("diff-lede").textContent =
    (w8.length ? `At 8 rad/s the PID beats the learned policy by more than 5 points in ${count(w8, d => d > 0.05)} of ${w8.length} cells and loses by more than 5 in ${count(w8, d => d < -0.05)}. ` : "") +
    (w4.length ? `At 4 rad/s the counts are ${count(w4, d => d > 0.05)} and ${count(w4, d => d < -0.05)}. ` : "") +
    leaderText();

  // Failure causes for the best controller along the two axis edges.
  const cz = document.getElementById("causes"); cz.replaceChildren();
  const causeKeys = [["lane", "left the lane", "--series-1"], ["stall", "stalled", "--series-2"], ["tilt", "tipped", "--series-3"]];
  const along = (label, idx) => barChart(cz, { title: `${N[best]}: ${label}`, sub: "share of lanes per failure cause, mean of all runs", keys: causeKeys.map(c => c[0]), names: causeKeys.map(c => c[1]), colors: causeKeys.map(c => c[2]), yMax: 100, groups: idx.map(([i, j, lab]) => ({ label: lab, values: causeKeys.map(c => 100 * B.causes[c[0]][i][j]) })) });
  along(`steeper grades on the smoothest terrain (${Wl[0]} m)`, G.map((g, i) => [i, 0, g + "°"]));
  along(`shorter wavelengths on the gentlest grade (${G[0]}°)`, Wl.map((w, j) => [0, j, w + " m"]));
  const c0 = B.causes;
  document.getElementById("cause-lede").textContent = `Failure causes for ${N[best]} along the two edges of the grid. At ${G[iMax]}° on the smoothest terrain, ${pct(c0.stall[iMax][0])} of lanes stall and ${pct(c0.lane[iMax][0])} leave the lane, because traction runs out. At ${Wl[jMax]} m on flat ground, ${pct(c0.lane[0][jMax])} leave the lane and ${pct(c0.stall[0][jMax])} stall: bumps knock the rover sideways or stop it. A lane can count under more than one cause.`;

  const tr = document.getElementById("terrain"); tr.replaceChildren();
  const row = (k, v) => { h("dt", {}, tr, k); h("dd", {}, tr, v); };
  row("Surface", `The same flat start, 1 m transition and ramp as before. On top sit ${D.waves} sinusoids with random directions and phases, each wavenumber spread ±${fmt(100 * D.spread, 0)}% (log-normal) around 2π ÷ wavelength. Equal amplitudes keep the RMS bump height at ${fmt(100 * D.height, 0)} cm for every wavelength.`);
  row("Bump slope", `Shorter wavelengths at the same height mean steeper bumps. The RMS bump slope is ${Wl.map((w, j) => `${D.rms_slope[j]}° at ${w} m`).join(", ")}.`);
  row("Why the axis stops at 1 m", "Difficulty does not keep rising as wavelength falls. In pilot runs at 15 cm and 0°, the best controller climbed about 50–65% of lanes at 1 m but about 90–98% at 0.5 m. Bumps much shorter than the 0.53 m wheels and the 2.25 m wheelbase are bridged and averaged out by the rocker-bogie. The axis therefore runs from long swells into the hardest band near 1 m, not to the shortest wavelength.");
  row("Bump height", `${fmt(100 * D.height, 0)} cm RMS. Pilots set this so frequency alone fails the best controller on more than half the lanes at the gentlest grade. At 5 cm every controller climbed over 85% of lanes at 20° for every wavelength from 3 m to 0.35 m. At 15 cm the best one still climbed 63% at 0° and 1 m. The height that met the 50% rule was 19 cm.`);
  row("Runs", `Seeds ${D.seeds.join(", ")}. Each seed draws its own terrain for every lane and its own soil stiffness (±15%). The learned policies and PID gains never saw these seeds or this terrain family. The learned policies trained on the fixed three-wavelength terrain, and the PID was tuned on seed 777 with that terrain.`);
  row("Scoring", "One deterministic episode per lane: success means 8 m of progress within 30 s without leaving the ±1.2 m lane, tipping, grounding or stalling for 5 s.");

  const o = D.out;
  document.getElementById("repro").textContent = [
    "source .build-rl/bin/activate",
    `python -m lunar_rl.matrix --grades ${G.join(" ")} --wavelengths ${Wl.join(" ")} --height ${D.height} \\`,
    `    --lanes ${D.lanes} --seeds ${D.seeds.join(" ")} --output ${o}/matrix.json`,
    `python -m lunar_rl.report_matrix --matrix ${o}/matrix.json`,
  ].join("\n");

  const lim = document.getElementById("limits"); lim.replaceChildren();
  for (const t of [
    "This terrain family is new to every controller. The learned policies trained on a fixed three-wavelength surface, so short-wavelength cells are out of their training distribution, as they are for the PID gains.",
    `Bump height is fixed at ${fmt(100 * D.height, 0)} cm RMS, about three times the original terrain at roughness ×1 and about a third of the 0.53 m wheel diameter. Lower bumps would move every matrix toward success, and the frequency effect would mostly vanish.`,
    `Each cell's spread across runs reflects terrain draws and the GPU soil model's small run-to-run differences. With ${D.seeds.length * D.lanes} lanes per cell, the 95% interval on a 50% cell is about ±${fmt(196 * Math.sqrt(0.25 / (D.seeds.length * D.lanes)), 0)} points.`,
  ]) h("li", {}, lim, t);
}
"""

TAIL = r"""document.getElementById("theme").addEventListener("click", () => {
  const root = document.documentElement;
  const dark = root.dataset.theme ? root.dataset.theme === "dark" : matchMedia("(prefers-color-scheme: dark)").matches;
  root.dataset.theme = dark ? "light" : "dark";
});
render();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
