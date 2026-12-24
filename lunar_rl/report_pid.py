"""Report: can a naive full-speed drive with a PID lane keeper match the learned policies?

    python -m lunar_rl.report_pid --dir lunar_rl/report_pid

Reads gains, sweeps, paired tests, robustness results and recordings from --dir, and the two earlier
reports' sweeps for the learned policies. Writes --dir/index.html. Earlier reports are only read.
"""

import argparse
import json
import shutil
from datetime import datetime
from pathlib import Path

from .report import HEAD, MIDDLE, TAIL, esc, summarize

PIECES = {
    "naive_fast": "naive_fast",
    "learned": "learned",
    "pid_8": "pid_8",
    "pid_4": "pid_4",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--dir", type=Path, default=Path("lunar_rl/report_pid"))
    parser.add_argument("--base", type=Path, default=Path("lunar_rl/report"), help="4 rad/s report folder")
    parser.add_argument("--fast", type=Path, default=Path("lunar_rl/report_fast_wheels"), help="8 rad/s report folder")
    parser.add_argument("--video-lanes", type=int, nargs="+", default=[0, 2, 9, 11])
    parser.add_argument("--trace-lane", type=int, default=9)
    args = parser.parse_args()
    d = args.dir
    rows = json.loads((d / "sweep_pid.json").read_text())["rows"]
    for r in json.loads((args.fast / "sweep.json").read_text())["rows"]:
        if r["policy"] in ("naive", "naive_fast", "learned"):
            rows.append({**r, "policy": {"learned": "learned_8"}.get(r["policy"], r["policy"])})
    for r in json.loads((args.base / "sweep.json").read_text())["rows"]:
        if r["policy"] == "learned":
            rows.append({**r, "policy": "learned_4"})
    recordings = {key: summarize(d / f"{name}.npz", args.trace_lane) for key, name in PIECES.items()}
    videos = {}
    for key, name in PIECES.items():
        videos[key] = {"src": f"{name}.mp4", "poster": f"{name}.png" if (d / f"{name}.png").exists() else ""}
    gains = {limit: json.loads((d / f"gains_{limit}.json").read_text()) for limit in (4, 8)}
    for g in gains.values():
        g.pop("history", None)
    data = {
        "sweep": rows,
        "recordings": recordings,
        "gains": gains,
        "paired": {limit: json.loads((d / f"paired_{limit}.json").read_text()) for limit in (4, 8)},
        "robustness": json.loads((d / "robustness_8.json").read_text()),
        "video_lanes": args.video_lanes,
        "trace_lane": args.trace_lane,
        "lanes": rows[0]["lanes"],
        "seed": 10001,
        "fast_report": "../report_fast_wheels/index.html",
        "base_report": "../report/index.html",
        "out_dir": str(d),
    }
    page = HEAD + BODY + MIDDLE.replace("<script>\nconst DATA = __DATA__;",
                                        "<script>\nconst DATA = __DATA__;\nconst VIDEOS = __VIDEOS__;") + RENDER + TAIL
    page = page.replace("__TITLE__", "PROMISE lunar climb: PID lane keeper vs learned policies")
    page = page.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    page = page.replace("__VIDEOS__", json.dumps(videos))
    page = page.replace("__GENERATED__", datetime.now().strftime("%Y-%m-%d %H:%M"))
    page = page.replace("__FAST__", esc(data["fast_report"])).replace("__BASE__", esc(data["base_report"]))
    (d / "index.html").write_text(page)
    print(f"Report written to {d / 'index.html'}")


BODY = r"""<div class="toolbar"><button id="theme" type="button" aria-label="Toggle light or dark theme">Theme</button></div>
<header>
  <h1>Does a PID lane keeper match the learned policy?</h1>
  <p>Both naive drives failed mostly by drifting out of the ±1.2 m lane. This report gives the naive full-speed drive a
  steering loop that reads the same heading, lane offset and yaw rate as the learned actor. A PID on heading
  error turns the lane offset into a heading reference. The wheels stay at the limit, or slow on the inside of a turn if
  tuning asks for it. The gains were tuned by random search on lanes from a separate seed (777) and scored on the
  same unseen lanes (seed 10001) as the <a href="__BASE__">4 rad/s</a> and <a href="__FAST__">8 rad/s</a> reports,
  which are unchanged.</p>
</header>

<section class="card" style="margin-top:24px">
  <div class="hero" id="hero"></div>
  <div class="kpis" id="kpis"></div>
</section>

<h2>Answer</h2>
<div class="card"><ul class="caveats" id="answer"></ul></div>

<h2>Success across grades on unseen lanes</h2>
<p class="lede" id="sweep-lede"></p>
<div class="grid2" id="sweep"></div>

<h2>Paired test on the same lanes</h2>
<p class="lede">Each row runs the learned policy and the PID on the same lanes from three seeds. The exact McNemar test
  counts lanes that only one of the two climbs.</p>
<div id="paired"></div>

<h2>Videos on the same terrain</h2>
<p class="lede" id="video-lede"></p>
<div class="grid3" id="videos"></div>
<div class="toolbar" style="justify-content:flex-start;margin-top:10px"><button id="sync" type="button">Play all from start</button></div>

<h2>Paths taken by every recorded lane</h2>
<p class="lede" id="paths-lede"></p>
<div class="grid3" id="paths"></div>

<h2>How the two steer</h2>
<p class="lede" id="trace-lede"></p>
<div class="grid2" id="trace"></div>

<h2>How fragile is the PID?</h2>
<p class="lede" id="robust-lede"></p>
<div class="grid2" id="robust"></div>

<h2>The controller</h2>
<div class="card method">
<dl>
  <dt>Inputs</dt><dd>Heading ψ, lane offset y and body yaw rate r, from the learned actor's own observation vector.
    No terrain, slip, load or grade.</dd>
  <dt>Outer loop</dt><dd>Heading reference ψ<sub>ref</sub> = −clamp(k<sub>y</sub>·y, ±ψ<sub>max</sub>), which turns
    back toward the centreline.</dd>
  <dt>Inner loop</dt><dd>Steering δ = −(k<sub>p</sub>·e + k<sub>i</sub>·∫e dt + k<sub>d</sub>·r) with
    e = ψ − ψ<sub>ref</sub>. Yaw rate is the derivative term. The integral pauses while steering is saturated at
    ±0.35 rad and resets with each episode.</dd>
  <dt>Wheels</dt><dd>All six at one speed, by default the limit. With differential d &gt; 0, the inside wheels slow by
    d × |δ| ÷ 0.35 of that speed.</dd>
  <dt>Tuning</dt><dd>Random search over 64 gain sets, then 32 local perturbations. The objective is mean success over
    64 lanes each at 28° ×1.5, 30° ×1, 30° ×1.5 and 32° ×1, with progress breaking ties, all on seed 777.
    Tuning took about 10 minutes per limit. Training a learned policy took about 20.</dd>
  <dt>Same limits</dt><dd>4 rad/s² wheel acceleration, 80 N·m torque, ±0.35 rad steering at 0.6 rad/s, the same
    rover, soil and terrain as the learned policies.</dd>
</dl>
<div id="gains" style="margin-top:14px"></div>
</div>

<h2>Reproduce</h2>
<pre id="repro"></pre>

<h2>Limits</h2>
<div class="card">
<ul class="caveats">
  <li>The PID uses the same idealized heading and lane offset as the learned actor. It survives heading noise and a
    0.03 rad bias, but a 0.1 rad bias drives it out of the lane on nearly every lane. Gyro dead reckoning alone works
    here because each episode lasts under 30 s and the simulated gyro has no drift.</li>
  <li>Both controllers share the simulator's limits: SCM smooths over grousers, and there are no rocks, berms or
    motor heating. 8 rad/s is twice the URDF drive limit.</li>
  <li>The learned policies were trained once each with one seed, under a reward that also penalized slip, lane offset
    and command changes. A different reward or more training could close the gap. The point is that the learned
    policies here are not better than a tuned classical loop on this task.</li>
</ul>
</div>
<p class="note" style="margin-top:24px">Generated __GENERATED__ by <code>python -m lunar_rl.report_pid</code>.</p>
"""

RENDER = r"""function render() {
  const rows = DATA.sweep, rec = DATA.recordings;
  Object.assign(NAMES, { naive: "Naive 4 rad/s", naive_fast: "Naive 8 rad/s", pid_4: "PID lane keeper, 4 rad/s",
    pid_8: "PID lane keeper, 8 rad/s", learned_4: "Learned, 4 rad/s", learned_8: "Learned, 8 rad/s", learned: "Learned, 8 rad/s" });
  // Per chart at most three hues (all-pairs validated) plus neutral grey for the naive reference.
  Object.assign(COLORS, { pid_4: "--series-2", pid_8: "--series-2", learned_4: "--series-1", learned_8: "--series-1",
    learned: "--series-1", naive: "--text-secondary", naive_fast: "--text-secondary" });
  const roughs = [...new Set(rows.map(r => r.roughness))].sort((a, b) => a - b);
  const grades = [...new Set(rows.map(r => r.grade))].sort((a, b) => a - b);
  const pick = (p, g, r) => rows.find(x => x.policy === p && x.grade === g && x.roughness === r);
  const pct = v => v == null ? "–" : fmt(100 * v, 0) + "%";
  const maxR = Math.max(...roughs);

  // Hero at the cell with the largest PID margin over the learned 8 rad/s policy.
  const cells = grades.flatMap(g => roughs.map(r => [g, r])).filter(([g, r]) => pick("pid_8", g, r) && pick("learned_8", g, r));
  const [hg, hr] = cells.reduce((b, c) => (pick("pid_8", ...c).success - pick("learned_8", ...c).success) > (pick("pid_8", ...b).success - pick("learned_8", ...b).success) ? c : b, cells[0]);
  const hero = document.getElementById("hero"); hero.replaceChildren();
  for (const p of ["pid_8", "learned_8", "naive_fast"]) {
    const d = h("div", {}, hero); h("div", { class: "value" }, d, pct(pick(p, hg, hr)?.success));
    const l = h("div", { class: "label" }, d); const k = h("span", { class: "key" }, l); k.style.background = `var(${COLORS[p]})`; l.append(NAMES[p]);
  }
  h("div", { class: "note", style: "max-width:300px" }, hero, `Lanes reaching 8 m at ${hg}° grade and roughness ×${hr}, on ${DATA.lanes} unseen lanes (seed ${DATA.seed}), first episode per lane.`);
  const kpis = document.getElementById("kpis"); kpis.replaceChildren();
  const solved = (p, r) => Math.max(-Infinity, ...grades.filter(g => (pick(p, g, r)?.success ?? 0) >= 0.8));
  const fg = g => isFinite(g) ? g + "°" : "none";
  const P8 = DATA.paired[8], P4 = DATA.paired[4];
  const t = (p, g, r) => pick(p, g, r)?.elapsed_s;
  const tiles = [
    [`Steepest grade with ≥80% success, ×1`, `${fg(solved("pid_8", 1))} / ${fg(solved("learned_8", 1))}`, "PID / learned, 8 rad/s"],
    [`Steepest grade with ≥80% success, ×${maxR}`, `${fg(solved("pid_8", maxR))} / ${fg(solved("learned_8", maxR))}`, "PID / learned, 8 rad/s"],
    ["Mean time at 30° ×1.5", `${t("pid_8", 30, maxR).toFixed(1)} s / ${t("learned_8", 30, maxR).toFixed(1)} s`, "PID / learned, 8 rad/s"],
    ["Gains tuned", "7 numbers", "random search, 96 candidates, 10 min"],
  ];
  for (const [label, value, sub] of tiles) { const tl = h("div", { class: "kpi" }, kpis); h("div", { class: "label" }, tl, label); h("div", { class: "value" }, tl, value); h("div", { class: "sub" }, tl, sub); }

  const ans = document.getElementById("answer"); ans.replaceChildren();
  const pr = (x) => `${pct(x.ablation)} PID vs ${pct(x.learned)} learned at ${x.grade}° ×${x.rough} (${x.ablation_only} lanes only PID climbs, ${x.learned_only} only learned, p ${x.p < 0.001 ? "< 0.001" : "= " + x.p.toFixed(2)})`;
  const li = (html) => { const e = h("li", {}, ans); e.textContent = html; };
  li(`Yes, and it does better. With the 8 rad/s limit, the PID matches the learned policy wherever the learned policy always succeeds, and beats it where the learned policy struggles: ${P8.filter(x => x.p < 0.05).map(pr).join("; ")}.`);
  li(`At the 4 rad/s limit the PID matches or beats the learned 4 rad/s policy: ${P4.map(pr).join("; ")}. It also fails where that policy fails: 30° ×1.5 and 32° are beyond what 4 rad/s wheels can climb on this soil, steered or not.`);
  li(`So the learned policies' advantage over the naive drives was almost all lane keeping. Steering to hold the heading is a task a well-tuned PD loop already does well. What the raised limit added was wheel speed, and the PID uses all of it, keeping every wheel at 8 rad/s.`);
  li(`The learned 8 rad/s policy slows its wheels and climbs more slowly (it was also paid to reduce slip), and its steering is a less precise heading hold. On recorded lane ${DATA.trace_lane}, it stalls at ${rec.learned.trace.x[rec.learned.trace.x.length - 1].toFixed(1)} m while the PID reaches 8 m.`);

  document.getElementById("sweep-lede").textContent = `Each point is the share of ${DATA.lanes} unseen lanes reaching 8 m. The grey line is the naive drive at the same wheel limit. The PID and the learned policy at each limit share the chart.`;
  const sw = document.getElementById("sweep"); sw.replaceChildren();
  for (const [lim, keys] of [[8, ["pid_8", "learned_8", "naive_fast"]], [4, ["pid_4", "learned_4", "naive"]]]) {
    for (const r of roughs) {
      const ser = keys.map(p => ({ key: p, name: NAMES[p], color: COLORS[p], points: grades.map(g => [g, 100 * (pick(p, g, r)?.success ?? NaN)]).filter(q => isFinite(q[1])) })).filter(s => s.points.length);
      lineChart(sw, { title: `${lim} rad/s limit, roughness ×${r}`, sub: `${DATA.lanes} unseen lanes per point`, series: ser, xLabel: "grade (°)", yMin: 0, yMax: 100, unit: "%", markers: true, height: 230, endLabels: false, yFmt: v => fmt(v, 0) });
    }
  }
  const tf = h("figure", { class: "card", style: "grid-column: 1 / -1" }, sw);
  h("figcaption", {}, tf, "All cells");
  const tt = h("table", { style: "margin-top:8px" }, tf); const th = h("tr", {}, h("thead", {}, tt));
  ["grade", "roughness", "naive 4", "PID 4", "learned 4", "naive 8", "PID 8", "learned 8", "time PID 8", "time learned 8"].forEach(c => h("th", {}, th, c));
  const tb = h("tbody", {}, tt);
  for (const r of roughs) for (const g of grades) {
    const row = h("tr", {}, tb);
    [g + "°", "×" + r, ...["naive", "pid_4", "learned_4", "naive_fast", "pid_8", "learned_8"].map(p => pct(pick(p, g, r)?.success)),
     ...["pid_8", "learned_8"].map(p => pick(p, g, r) ? pick(p, g, r).elapsed_s.toFixed(1) + " s" : "–")].forEach(c => h("td", {}, row, c));
  }

  const pd = document.getElementById("paired"); pd.replaceChildren();
  const pf = h("figure", { class: "card" }, pd);
  h("figcaption", {}, pf, "PID vs learned policy, same lanes");
  h("span", { class: "sub" }, pf.firstChild, `${P8[0].lanes} lanes per row from seeds ${P8[0].seeds.join(", ")}. Bold rows pass p < 0.01.`);
  const pt = h("table", { style: "margin-top:10px" }, pf); const ph = h("tr", {}, h("thead", {}, pt));
  ["limit", "terrain", "PID", "learned", "only PID climbs", "only learned climbs", "p"].forEach(c => h("th", {}, ph, c));
  const pb = h("tbody", {}, pt);
  for (const [lim, list] of [[8, P8], [4, P4]]) for (const x of list) {
    const r = h("tr", {}, pb); if (x.p < 0.01) r.style.fontWeight = "600";
    [`${lim} rad/s`, `${x.grade}° ×${x.rough}`, pct(x.ablation), pct(x.learned), x.ablation_only, x.learned_only, x.p < 0.001 ? "< 0.001" : x.p.toFixed(3)].forEach(c => h("td", {}, r, c));
  }

  const keys = ["naive_fast", "learned", "pid_8"];
  const vids = document.getElementById("videos"); vids.replaceChildren();
  for (const p of keys) {
    const c = h("div", { class: "card video-card" }, vids);
    const tl = h("h3", {}, c); const k = h("span", { class: "key" }, tl); k.style.background = `var(${COLORS[p]})`; tl.append(NAMES[p]);
    h("p", {}, c, `${rec[p].lanes.filter(l => l.success).length} of ${rec[p].lanes.length} recorded lanes reach 8 m at ${rec[p].meta.slope}°, roughness ×${rec[p].meta.roughness}.`);
    h("video", { controls: "", loop: "", muted: "", playsinline: "", preload: "metadata", poster: VIDEOS[p].poster, src: VIDEOS[p].src }, c);
  }
  document.getElementById("video-lede").textContent = `Lanes ${DATA.video_lanes.join(", ")} of the 16 recorded at ${rec.pid_8.meta.slope}° and roughness ×${rec.pid_8.meta.roughness}, the same clips as the 8 rad/s report plus the PID. The per-wheel gauge at the top right shows the PID holding every wheel at 8 rad/s. A rear wheel bar dips when the 80 N·m torque limit holds it below its command.`;
  document.getElementById("paths-lede").textContent = `All 16 recorded lanes for each 8 rad/s controller. A PID at 4 rad/s climbs none of these lanes (${rec.pid_4.lanes.filter(l => l.success).length} of 16).`;
  const paths = document.getElementById("paths"); paths.replaceChildren();
  for (const p of keys) pathPlot(paths, p);

  const tl = DATA.trace_lane, T = (p, f) => rec[p].trace.t.map((t, i) => [t, rec[p].trace[f][i]]);
  const rms = a => Math.sqrt(a.reduce((s, v) => s + v * v, 0) / a.length), peak = a => Math.max(...a.map(Math.abs));
  const yp = rec.pid_8.trace.yaw, yl = rec.learned.trace.yaw;
  document.getElementById("trace-lede").textContent = `Lane ${tl} at ${rec.pid_8.meta.slope}° ×${rec.pid_8.meta.roughness}. The PID keeps the heading within ${peak(yp).toFixed(2)} rad (RMS ${rms(yp).toFixed(3)}) and holds the wheels at the limit. The learned policy swings to ${peak(yl).toFixed(2)} rad (RMS ${rms(yl).toFixed(3)}) and slows its wheels while it recovers, then stalls at ${rec.learned.trace.x[rec.learned.trace.x.length - 1].toFixed(1)} m. Across all 16 recorded lanes, the PID's steering changes faster (it is a stiffer loop) and its wheels never slow.`;
  const tr = document.getElementById("trace"); tr.replaceChildren();
  const two = f => ["pid_8", "learned"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p], points: T(p, f) }));
  lineChart(tr, { title: "Uphill progress", sub: "goal at 8 m", series: two("x"), xLabel: "time (s)", yMin: 0, yMax: 8.5, unit: " m", xFmt: v => fmt(v, 0), endLabels: false });
  lineChart(tr, { title: "Heading", sub: "0 is straight uphill", series: two("yaw"), xLabel: "time (s)", unit: " rad", yFmt: v => fmt(v, 2), xFmt: v => fmt(v, 0), endLabels: false });
  lineChart(tr, { title: "Steering command", sub: "±0.35 rad limit", series: two("steer"), xLabel: "time (s)", yMin: -0.36, yMax: 0.36, unit: " rad", yFmt: v => fmt(v, 2), xFmt: v => fmt(v, 0), endLabels: false });
  const meanWheel = p => rec[p].trace.t.map((t, i) => [t, rec[p].trace.wheel_cmd.reduce((a, w) => a + w[i], 0) / 6]);
  lineChart(tr, { title: "Mean wheel speed command", sub: "average of the six drives", series: ["pid_8", "learned"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p], points: meanWheel(p) })), xLabel: "time (s)", yMin: 0, yMax: 8.4, unit: " rad/s", yFmt: v => fmt(v, 1), xFmt: v => fmt(v, 0), endLabels: false });

  const R = DATA.robustness, rc = R.cells;
  const SHORT = { "tuned": "tuned", "kp ×0.5": "kp ½", "kp ×2": "kp ×2", "kd ×0.5": "kd ½", "kd ×2": "kd ×2",
    "no integral (ki = 0)": "no ki", "PD on heading only (ki = 0, ky = 0)": "PD", "untuned starting gains": "untuned",
    "ideal heading and lane offset": "ideal", "no lane offset (ky = 0)": "no y", "heading noise 0.02 rad": "σ .02",
    "heading noise 0.05 rad": "σ .05", "heading bias ±0.03 rad": "bias .03", "heading bias ±0.1 rad": "bias .1",
    "gyro dead reckoning, no heading or lane sensor": "gyro" };
  const gainRows = R.rows.filter(x => x.group === "gains" && x.variant !== "untuned starting gains");
  const worstGain = Math.min(...gainRows.flatMap(x => rc.map(c => x[c])));
  const untuned = R.rows.find(x => x.variant === "untuned starting gains");
  document.getElementById("robust-lede").textContent = `Success on ${R.lanes} unseen lanes per terrain at ${R.limit} rad/s. Halving or doubling any one gain still climbs at least ${pct(worstGain)} of lanes. Dropping the integral and lane-offset terms changes nothing on these two terrains, so a PD heading hold does most of the work. The untuned starting gains climb ${rc.map(c => pct(untuned[c])).join(" and ")}, so the tuning matters, but only coarsely. Heading noise up to 0.05 rad and a 0.03 rad bias barely matter. A 0.1 rad bias steers the rover out of the lane on almost every lane, so the heading sensor's bias is the real requirement.`;
  const rb = document.getElementById("robust"); rb.replaceChildren();
  for (const group of ["gains", "sensors"]) {
    const list = R.rows.filter(x => x.group === group);
    barChart(rb, { title: group === "gains" ? "Gain changes" : "Sensor changes", sub: "share of lanes reaching 8 m", keys: rc,
      names: rc.map(c => `${c.split(":")[0]}° ×${c.split(":")[1]}`), colors: ["--series-2", "--series-3"],
      groups: list.map(x => ({ label: SHORT[x.variant] ?? x.variant, values: rc.map(c => 100 * x[c]) })) });
  }
  const rf = h("figure", { class: "card", style: "grid-column: 1 / -1" }, rb);
  h("figcaption", {}, rf, "All variants");
  const rt = h("table", { style: "margin-top:8px" }, rf); const rh = h("tr", {}, h("thead", {}, rt));
  ["group", "variant", ...rc.map(c => `${c.split(":")[0]}° ×${c.split(":")[1]}`)].forEach(c => h("th", {}, rh, c));
  const rbd = h("tbody", {}, rt);
  for (const x of R.rows) { const r = h("tr", {}, rbd); [x.group, x.variant, ...rc.map(c => pct(x[c]))].forEach(c => h("td", {}, r, c)); }

  const gbox = document.getElementById("gains"); gbox.replaceChildren();
  const gt = h("table", {}, gbox); const gh = h("tr", {}, h("thead", {}, gt));
  ["limit", "kp", "ki", "kd", "ky", "ψmax", "differential", "tuning objective"].forEach(c => h("th", {}, gh, c));
  const gb = h("tbody", {}, gt);
  for (const lim of [4, 8]) {
    const G = DATA.gains[lim].gains, r = h("tr", {}, gb);
    [`${lim} rad/s`, G.kp.toFixed(2), G.ki.toFixed(2), G.kd.toFixed(2), G.ky.toFixed(2), G.max_heading.toFixed(2), G.differential.toFixed(2), DATA.gains[lim].objective.toFixed(3)].forEach(c => h("td", {}, r, c));
  }

  const o = DATA.out_dir, vl = DATA.video_lanes.join(" ");
  document.getElementById("repro").textContent = [
    "source .build-rl/bin/activate",
    `for L in 4 8; do python -m lunar_rl.tune_pid --max-wheel-speed $L --candidates 64 --refine 32 --output ${o}/gains_$L.json; done`,
    `python -m lunar_rl.sweep --checkpoint lunar_rl/report_fast_wheels/policy.pt --lanes ${DATA.lanes} --grades ${grades.join(" ")} --roughness ${roughs.join(" ")} \\`,
    `    --policies pid_4 pid_8 --pid-gains ${o}/gains_4.json ${o}/gains_8.json --output ${o}/sweep_pid.json`,
    `python -m lunar_rl.paired --checkpoint lunar_rl/report_fast_wheels/policy.pt --pid ${o}/gains_8.json --cells ${P8.map(x => x.grade + ":" + x.rough).join(" ")} --output ${o}/paired_8.json`,
    `python -m lunar_rl.paired --checkpoint lunar_rl/report/policy.pt --pid ${o}/gains_4.json --cells ${P4.map(x => x.grade + ":" + x.rough).join(" ")} --output ${o}/paired_4.json`,
    `python -m lunar_rl.pid_robustness --gains ${o}/gains_8.json --output ${o}/robustness_8.json`,
    `for L in 4 8; do python -m lunar_rl.record --pid ${o}/gains_$L.json --slope 30 --roughness 1.5 --num-envs 16 --output ${o}/pid_$L.npz; done`,
    `for L in 4 8; do MUJOCO_GL=egl python -m lunar_rl.render ${o}/pid_$L.npz --lanes ${vl} --output ${o}/pid_$L.mp4 --poster ${o}/pid_$L.png; done`,
    `cp lunar_rl/report_fast_wheels/{naive_fast,learned}.{npz,mp4,png} ${o}/`,
    `python -m lunar_rl.report_pid --dir ${o} --video-lanes ${vl} --trace-lane ${DATA.trace_lane}`,
  ].join("\n");
}

"""


if __name__ == "__main__":
    main()
