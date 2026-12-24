"""Failure gallery: videos of how each controller fails on the matrix terrain.

    python -m lunar_rl.report_failures --dir lunar_rl/report_failures

Each clip comes from lunar_rl.record on the spectral terrain of lunar_rl.matrix (seed 10001, the matrix's
first run) and lunar_rl.render. The page lists every recorded lane, not only the four in each clip.
"""

import argparse
import json
from datetime import datetime
from pathlib import Path

import numpy as np

from .report import HEAD, MIDDLE, summarize

# name, controller label, title, lanes shown, what to look for
CLIPS = [
    ("tip_pid8_34_1.25", "pid_8", "Tipping over on a steep, bumpy slope", [2, 6, 12, 14],
     "The rover pitches and rolls on each crest. Most lanes end within a few seconds, "
     "tipped past 55° or knocked out of the lane, after less than 3 m. The 8 rad/s PID still drives every wheel at "
     "the limit, so it hits each bump at full speed."),
    ("stall_pid4_30_4", "pid_4", "Running out of traction on a long, smooth swell", [0, 1, 3, 15],
     "With 4 rad/s wheels the rover slows on each crest and finally stops gaining "
     "ground. Measured wheel speed falls below the command as the rear motors reach their 80 N·m limit, and the "
     "regolith shears away under the wheels. The rear motors hit that limit about 40% of the time on the lanes "
     "that stall, the front motors about 5%."),
    ("lane_naive8_22_2", "naive_8", "No steering: pushed out of the lane", [0, 3, 9, 14],
     "The naive drive never steers, so every sideways nudge from a bump adds up until the "
     "rover crosses the amber lane edge. Steering gains here are zero by design."),
    ("lane_pid8_0_1.5", "pid_8", "Even a steering loop loses the lane at 8 rad/s", [0, 3, 4, 15],
     "The PID steers hard, at its ±0.35 rad limit 40% of the time on the lanes it loses, but at 8 rad/s each bump "
     "knocks the rover sideways faster than the steering can bring it back. The 4 rad/s PID climbs 84% of these "
     "lanes against 53% at 8 rad/s."),
    ("mixed_learned8_0_1", "learned_8", "Learned policy on terrain it never saw", [0, 1, 3, 6],
     "This is the roughest column of the matrix. The learned 8 rad/s policy trained on gentler "
     "three-wavelength terrain. Here it swings its heading by about 25° and slows the inside wheels hard. "
     "Of the 11 lanes it loses, 5 stall, 5 leave the lane and 1 tips."),
    ("stall_pid4_18_1", "pid_4", "Spinning in place among dense bumps", [0, 4, 5, 8],
     "The bumps sit about half a wheelbase apart. After about 3 m the rover stops gaining ground while its "
     "wheels keep turning at about 3 rad/s, so the regolith shears away under them. The steering sits at its "
     "±0.35 rad limit almost the whole time, fighting the sideways push from the bumps."),
]
NAMES = {"naive_8": "Naive 8 rad/s", "pid_4": "PID lane keeper, 4 rad/s", "pid_8": "PID lane keeper, 8 rad/s",
         "learned_8": "Learned, 8 rad/s"}
FAILS = ("lane", "stall", "tilt", "clearance", "rollback")


def lane_outcomes(path):
    rec = np.load(path)
    out = []
    for i in range(len(rec["end"])):
        causes = [c for c in FAILS if f"final_fail_{c}" in rec.files and rec[f"final_fail_{c}"][i] > 0]
        out.append({"success": bool(rec["final_success"][i] > 0), "causes": causes,
                    "distance": round(float(rec["final_distance_m"][i]), 2), "time": round(float(rec["final_elapsed_s"][i]), 1)})
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--dir", type=Path, default=Path("lunar_rl/report_failures"))
    parser.add_argument("--matrix", type=Path, default=Path("lunar_rl/report_matrix/matrix.json"))
    args = parser.parse_args()
    d = args.dir
    matrix = json.loads(args.matrix.read_text())
    clips = []
    for name, ctrl, title, lanes, text in CLIPS:
        rec = summarize(d / f"{name}.npz", lanes[0])
        meta = rec["meta"]
        g, w = meta["slope"], meta["wavelength"]
        i, j = matrix["grades"].index(g), matrix["wavelengths"].index(w)
        runs = matrix["results"][ctrl]["runs"]
        cell = {k: float(np.mean([r["causes"][k][i][j] for r in runs])) for k in runs[0]["causes"]}
        cell["success"] = float(np.mean([r["success"][i][j] for r in runs]))
        clips.append({"name": name, "controller": ctrl, "label": NAMES[ctrl], "title": title, "text": text,
                      "video": f"{name}.mp4", "poster": f"{name}.png", "lanes_shown": lanes, "grade": g,
                      "wavelength": w, "height": meta["height"], "outcomes": lane_outcomes(d / f"{name}.npz"),
                      "paths": rec["lanes"], "matrix": cell, "matrix_lanes": len(runs) * matrix["lanes"]})
    data = {"clips": clips, "seed": 10001, "matrix_report": "../report_matrix/index.html", "out": str(d)}
    page = HEAD + BODY + MIDDLE + RENDER + TAIL
    page = page.replace("__TITLE__", "PROMISE lunar climb: how the controllers fail")
    page = page.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    page = page.replace("__GENERATED__", datetime.now().strftime("%Y-%m-%d %H:%M"))
    (d / "index.html").write_text(page)
    print(f"Report written to {d / 'index.html'}")


BODY = r"""<div class="toolbar"><button id="theme" type="button" aria-label="Toggle light or dark theme">Theme</button></div>
<header>
  <h1>How the controllers fail</h1>
  <p>Six failure modes from the <a href="../report_matrix/index.html">grade and terrain frequency matrix</a>, each
  replayed from recorded Newton states on the same 19 cm RMS spectral terrain. Every clip tiles four of 16 recorded
  lanes. The table under each clip lists all 16 lanes, and the path plot shows them from above. The gauge at the top
  right of each tile shows the six wheels: the bar fills to measured speed, the white tick marks the command, and a
  bar turns orange when its command drops below 87.5% of the limit.</p>
</header>
<div id="clips"></div>
<h2>Reproduce</h2>
<pre id="repro"></pre>
<p class="note" style="margin-top:24px">Generated __GENERATED__ by <code>python -m lunar_rl.report_failures</code>.</p>
"""

RENDER = r"""
const WORDS = { lane: "left the lane", stall: "stalled", tilt: "tipped", clearance: "grounded", rollback: "rolled back" };
function render() {
  const root = document.getElementById("clips"); root.replaceChildren();
  const pct = v => fmt(100 * v, 0) + "%";
  for (const c of DATA.clips) {
    h("h2", {}, root, c.title);
    const o = c.outcomes, fails = o.filter(x => !x.success);
    const count = k => fails.filter(x => x.causes.includes(k)).length;
    const lede = h("p", { class: "lede" }, root);
    lede.textContent = `${c.label} at ${c.grade === 0 ? "0° (flat)" : c.grade + "°"} with ${c.wavelength} m bumps. ${c.text}`;
    const grid = h("div", { class: "grid2" }, root);
    const vc = h("div", { class: "card video-card" }, grid);
    h("h3", {}, vc, `Lanes ${c.lanes_shown.join(", ")}`);
    h("p", {}, vc, `${o.length - fails.length} of ${o.length} recorded lanes reach 8 m. Failures: ${Object.keys(WORDS).filter(count).map(k => `${count(k)} ${WORDS[k]}`).join(", ") || "none"}.`);
    h("video", { controls: "", loop: "", muted: "", playsinline: "", preload: "metadata", poster: c.poster, src: c.video }, vc);
    const side = h("div", {}, grid);
    DATA.recordings = DATA.recordings || {};
    DATA.recordings[c.name] = { lanes: c.paths, meta: { slope: c.grade, roughness: `${c.wavelength} m` } };
    NAMES[c.name] = `${c.label}, all ${o.length} recorded lanes`; COLORS[c.name] = "--series-1";
    pathPlot(side, c.name);
    // pathPlot's subtitle names the roughness multiplier; this terrain is set by wavelength instead.
    const sub = side.querySelector("figcaption .sub");
    if (sub) sub.textContent = `${o.length - fails.length} of ${o.length} lanes reach 8 m at ${c.grade}° with ${c.wavelength} m bumps, ${fmt(100 * c.height, 0)} cm RMS`;
    const fig = h("figure", { class: "card", style: "margin-top:16px" }, side);
    h("figcaption", {}, fig, "The same cell in the matrix");
    h("span", { class: "sub" }, fig.firstChild, `Over ${c.matrix_lanes} lanes and 5 runs: ${pct(c.matrix.success)} success, ${pct(c.matrix.lane)} lane exits, ${pct(c.matrix.stall)} stalls, ${pct(c.matrix.tilt)} tipped. A lane can count under more than one cause.`);
    tableToggle(fig, ["lane", "in clip", "outcome", "progress", "time"], o.map((x, i) =>
      [i, c.lanes_shown.includes(i) ? "yes" : "", x.success ? "reached 8 m" : x.causes.map(k => WORDS[k]).join(", ") || "timed out", x.distance.toFixed(1) + " m", x.time.toFixed(1) + " s"]));
  }
  document.getElementById("repro").textContent = [
    "source .build-rl/bin/activate",
    ...DATA.clips.map(c => {
      const src = { pid_4: "--pid lunar_rl/report_pid/gains_4.json", pid_8: "--pid lunar_rl/report_pid/gains_8.json",
        naive_8: "--speed 8 --max-wheel-speed 8", learned_8: "--checkpoint lunar_rl/report_fast_wheels/policy.pt" }[c.controller];
      return `python -m lunar_rl.record ${src} --slope ${c.grade} --wavelength ${c.wavelength} --height ${c.height} --num-envs 16 --seed ${DATA.seed} --output ${DATA.out}/${c.name}.npz`;
    }),
    ...DATA.clips.map(c => `MUJOCO_GL=egl python -m lunar_rl.render ${DATA.out}/${c.name}.npz --lanes ${c.lanes_shown.join(" ")} --output ${DATA.out}/${c.name}.mp4 --poster ${DATA.out}/${c.name}.png`),
    `python -m lunar_rl.report_failures --dir ${DATA.out}`,
  ].join("\n");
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
