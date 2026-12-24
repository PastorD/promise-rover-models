"""Build a self-contained HTML report comparing the naive drive with a trained policy.

    python -m lunar_rl.report --run lunar_rl/runs/steep_rough --sweep sweep.json \\
        --naive-video naive.mp4 --learned-video learned.mp4 --output report/index.html

Charts are inline SVG with hover readouts and a table view, so the page needs no network.
Videos are copied next to the HTML.
"""

import argparse
import glob
import html
import json
import shutil
from datetime import datetime
from pathlib import Path

import numpy as np
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

NAIVE, LEARNED, NAIVE_FAST = "naive", "learned", "naive_fast"
FAILS = ("lane", "stall", "tilt", "clearance", "rollback", "numerical")


def scalars(run):
    ea = EventAccumulator(glob.glob(str(run / "events*"))[0], size_guidance={"scalars": 0})
    ea.Reload()
    out = {}
    for tag in ea.Tags()["scalars"]:
        events = ea.Scalars(tag)
        out[tag] = {"step": [e.step for e in events], "value": [e.value for e in events],
                    "wall": [e.wall_time for e in events]}
    return out


def smooth(values, window):
    """Trailing mean, so a point never borrows from updates that had not happened yet."""
    v = np.asarray(values, dtype=float)
    c = np.cumsum(np.insert(v, 0, 0.0))
    idx = np.arange(1, len(v) + 1)
    lo = np.maximum(0, idx - window)
    return ((c[idx] - c[lo]) / (idx - lo)).tolist()


def thin(steps, values, limit=400):
    if len(steps) <= limit:
        return steps, values
    keep = np.linspace(0, len(steps) - 1, limit).round().astype(int)
    return [steps[i] for i in keep], [values[i] for i in keep]


def series(log, tag, window=15, scale=1.0):
    s = log[tag]
    steps, values = thin(s["step"], smooth([v * scale for v in s["value"]], window))
    return [[int(a), round(float(b), 4)] for a, b in zip(steps, values, strict=True)]


WHEELS = ("front left", "middle left", "rear left", "front right", "middle right", "rear right")
SETTLE = 20  # skip the one-second spin-up from rest
SLOW = 0.875  # a wheel counts as slowed below this fraction of the limit (3.5 of 4 rad/s)


def wheel_stats(rec, limit):
    """Per-wheel command, speed, load and slip over every recorded lane after spin-up."""
    slow_at = SLOW * limit
    # Skip the spin-up from rest: 1 s at 4 rad/s, 2 s at 8 rad/s with the 4 rad/s² slew limit.
    settle = max(SETTLE, int(round(limit / 4.0 / 0.05)))
    end = rec["end"]
    lanes = range(len(end))

    def gather(name):
        return np.concatenate([rec[name][i, settle:end[i]] for i in lanes])

    cmd, speed = gather("command"), gather("wheel_speed")
    load, slip = gather("wheel_load"), gather("wheel_slip")
    steer = cmd[:, 6]
    cmd = cmd[:, :6]
    turning = steer < -0.1
    return {
        "names": list(WHEELS),
        "cmd": cmd.mean(0).round(3).tolist(),
        "speed": speed.mean(0).round(3).tolist(),
        "slow": (100 * (cmd < slow_at).mean(0)).round(1).tolist(),
        "slow_any": round(100 * float((cmd < slow_at).any(1).mean()), 1),
        "slow_at": slow_at,
        "settle_s": settle * 0.05,
        "at_limit": (100 * (cmd >= limit - 0.05).mean(0)).round(1).tolist(),
        "spread": round(float((cmd.max(1) - cmd.min(1)).mean()), 3),
        "left_right": round(float((cmd[:, :3].mean(1) - cmd[:, 3:].mean(1)).std()), 3),
        "front_rear": round(float((cmd[:, [0, 3]].mean(1) - cmd[:, [2, 5]].mean(1)).mean()), 3),
        "hist": np.histogram(cmd, bins=np.linspace(0, limit, 17))[0].tolist(),
        "hist_edges": np.linspace(0, limit, 17).round(3).tolist(),
        "load": load.mean(0).round(1).tolist(),
        "slip": slip.mean(0).round(3).tolist(),
        "limited": (100 * ((cmd - speed) > 0.2).mean(0)).round(1).tolist(),
        "right_turn_share": round(100 * float(turning.mean()), 1),
        "rear_left_in_turn": round(float(cmd[turning, 2].mean()), 2) if turning.any() else None,
        "rear_left_straight": round(float(cmd[~turning, 2].mean()), 2) if (~turning).any() else None,
        "rear_left_slow_in_turn": round(100 * float((cmd[turning, 2] < slow_at).mean()), 1) if turning.any() else None,
        "rear_left_slow_straight": round(100 * float((cmd[~turning, 2] < slow_at).mean()), 1) if (~turning).any() else None,
    }


def summarize(path, trace_lane):
    """Paths, outcomes, one lane's trace and per-wheel statistics from a lunar_rl.record file."""
    rec = np.load(path)
    meta = json.loads(str(rec["meta"]))
    lanes = []
    for lane in range(meta["lanes"]):
        end = int(rec["end"][lane])
        q = rec["q"][lane, :end]
        lanes.append({
            "x": np.round(q[:, 0], 3).tolist()[::2],
            "y": np.round(q[:, 1], 3).tolist()[::2],
            "success": bool(rec["final_success"][lane] > 0),
            "time": round(float(rec["final_elapsed_s"][lane]), 2),
        })
    end = int(rec["end"][trace_lane])
    dt = meta["step_dt"]
    x, y, z, w = (rec["q"][trace_lane, :end, k] for k in range(3, 7))
    trace = {
        "t": np.round(np.arange(end) * dt, 2).tolist()[::2],
        "y": np.round(rec["q"][trace_lane, :end, 1], 3).tolist()[::2],
        "x": np.round(rec["q"][trace_lane, :end, 0], 3).tolist()[::2],
        "yaw": np.round(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), 4).tolist()[::2],
        # command[k] is applied during step k, so the pose at k reflects command[k - 1].
        "steer": np.round(np.concatenate(([0.0], rec["command"][trace_lane, :end - 1, 6])), 4).tolist()[::2],
        # Per-wheel command and measured speed, one list per wheel in WHEELS order.
        "wheel_cmd": [np.round(np.concatenate(([0.0], rec["command"][trace_lane, :end - 1, i])), 3).tolist()[::2]
                      for i in range(6)],
        "wheel_speed": [np.round(rec["wheel_speed"][trace_lane, :end, i], 3).tolist()[::2] for i in range(6)],
    }
    return {"meta": meta, "lanes": lanes, "trace": trace,
            "wheels": wheel_stats(rec, meta.get("max_wheel_speed", 4.0)),
            "success": float(rec["final_success"].mean())}


def esc(text):
    return html.escape(str(text), quote=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--sweep", type=Path, required=True)
    parser.add_argument("--naive-video", type=Path, required=True)
    parser.add_argument("--learned-video", type=Path, required=True)
    parser.add_argument("--naive-recording", type=Path, required=True)
    parser.add_argument("--learned-recording", type=Path, required=True)
    parser.add_argument("--video-lanes", type=int, nargs="+", default=[0, 1, 2, 3])
    parser.add_argument("--trace-lane", type=int, default=1, help="Lane whose commands are plotted over time")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--layout", choices=("base", "fast"), default="base",
                        help="base: the 4 rad/s report. fast: a raised wheel limit with a fast naive drive.")
    parser.add_argument("--fast-naive-video", type=Path, help="fast layout: naive drive at the raised limit")
    parser.add_argument("--fast-naive-recording", type=Path)
    parser.add_argument("--previous-sweep", type=Path, help="fast layout: sweep.json of the 4 rad/s report")
    parser.add_argument("--previous-report", default="../report/index.html", help="fast layout: link to the 4 rad/s report")
    parser.add_argument("--paired", type=Path, help="fast layout: per-lane paired ablation test from lunar_rl.paired")
    args = parser.parse_args()
    if args.layout == "fast" and not (args.fast_naive_video and args.fast_naive_recording and args.previous_sweep):
        parser.error("--layout fast needs --fast-naive-video, --fast-naive-recording and --previous-sweep")

    out_dir = args.output.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    videos = {}
    sources = [(NAIVE, args.naive_video), (LEARNED, args.learned_video)]
    if args.layout == "fast":
        sources.append((NAIVE_FAST, args.fast_naive_video))
    for key, src in sources:
        dst = out_dir / f"{key}.mp4"
        if src.resolve() != dst.resolve():
            shutil.copyfile(src, dst)
        videos[key] = dst.name
        poster, target = src.with_suffix(".png"), out_dir / f"{key}.png"
        if poster.exists():
            if poster.resolve() != target.resolve():
                shutil.copyfile(poster, target)
            videos[key + "_poster"] = target.name

    log = scalars(args.run)
    run_args = json.loads((args.run / "arguments.json").read_text())
    sweep = json.loads(args.sweep.read_text())
    recordings = {}
    rec_paths = [(NAIVE, args.naive_recording), (LEARNED, args.learned_recording)]
    if args.layout == "fast":
        rec_paths.append((NAIVE_FAST, args.fast_naive_recording))
    for key, path in rec_paths:
        recordings[key] = summarize(path, args.trace_lane)

    steps = log["Climb/success"]["step"]
    wall = log["Climb/success"]["wall"]
    total_updates = max(log["Loss/value"]["step"]) + 1
    transitions = total_updates * 64 * run_args["num_envs"]
    hours = (wall[-1] - wall[0]) / 3600

    training = {
        "success": series(log, "Climb/success", scale=100),
        "grade": series(log, "Climb/grade_deg"),
        "time": series(log, "Climb/elapsed_s"),
        "slip": series(log, "Climb/slip_mps"),
        "reward": series(log, "Training/mean_reward"),
        "std": series(log, "Model/mean_policy_std", window=1),
        "value_loss": series(log, "Loss/value"),
        "lane": series(log, "Climb/fail_lane", scale=100),
        "stall": series(log, "Climb/fail_stall", scale=100),
    }
    # Headline on the hardest evaluated cell where the naive drive still makes progress.
    rows = sweep["rows"]

    def cell(policy, grade, rough):
        for r in rows:
            if r["policy"] == policy and r["grade"] == grade and r["roughness"] == rough:
                return r
        return None

    data = {
        "training": training,
        "sweep": rows,
        "recordings": recordings,
        "run": run_args,
        "updates": total_updates,
        "transitions": transitions,
        "hours": hours,
        "checkpoint": str(args.checkpoint),
        "seed": sweep["seed"],
        "lanes": rows[0]["lanes"] if rows else 0,
        "video_lanes": args.video_lanes,
        "trace_lane": args.trace_lane,
        "limit": float(run_args.get("max_wheel_speed") or 4.0),
        "previous": json.loads(args.previous_sweep.read_text())["rows"] if args.previous_sweep else [],
        "previous_report": args.previous_report,
        "out_dir": str(out_dir),
        "paired": json.loads(args.paired.read_text()) if args.paired else [],
    }
    hero_meta = recordings[LEARNED]["meta"]
    hero_naive = cell(NAIVE, hero_meta["slope"], hero_meta["roughness"])
    hero_learned = cell(LEARNED, hero_meta["slope"], hero_meta["roughness"])
    page = TEMPLATE if args.layout == "base" else FAST_TEMPLATE
    replacements = {
        "__DATA__": json.dumps(data, separators=(",", ":")),
        "__TITLE__": ("PROMISE lunar climb: naive drive vs learned policy" if args.layout == "base"
                      else "PROMISE lunar climb with a raised wheel speed limit"),
        "__NAIVE_VIDEO__": esc(videos[NAIVE]),
        "__LEARNED_VIDEO__": esc(videos[LEARNED]),
        "__NAIVE_POSTER__": esc(videos.get(NAIVE + "_poster", "")),
        "__FAST_VIDEO__": esc(videos.get(NAIVE_FAST, "")),
        "__FAST_POSTER__": esc(videos.get(NAIVE_FAST + "_poster", "")),
        "__LIMIT__": f"{float(run_args.get('max_wheel_speed') or 4.0):g}",
        "__PREVIOUS__": esc(args.previous_report),
        "__VIDEOS__": json.dumps({k: {"src": videos[k], "poster": videos.get(k + "_poster", "")}
                                  for k in (NAIVE, LEARNED, NAIVE_FAST) if k in videos}),
        "__SPINUP__": f"{float(run_args.get('max_wheel_speed') or 4.0) / 4.0:g}",
        "__LEARNED_POSTER__": esc(videos.get(LEARNED + "_poster", "")),
        "__GRADE__": f"{hero_meta['slope']:g}",
        "__ROUGH__": f"{hero_meta['roughness']:g}",
        "__HERO_NAIVE__": f"{100 * hero_naive['success']:.0f}" if hero_naive else "–",
        "__HERO_LEARNED__": f"{100 * hero_learned['success']:.0f}" if hero_learned else "–",
        "__GENERATED__": datetime.now().strftime("%Y-%m-%d %H:%M"),
        "__UPDATES__": f"{total_updates:,}",
        "__TRANSITIONS__": f"{transitions / 1e6:.0f}M",
        "__HOURS__": f"{60 * hours:.0f} min",
        "__ENVS__": f"{run_args['num_envs']:,}",
        "__MAXSLOPE__": f"{run_args['max_slope']:g}",
        "__MINSLOPE__": f"{run_args['max_slope'] - 8:g}",
        "__MAXROUGH__": f"{run_args['max_roughness']:g}",
        "__CHECKPOINT__": esc(Path(args.checkpoint).name),
    }
    for key, value in replacements.items():
        page = page.replace(key, value)
    args.output.write_text(page)
    print(f"Report written to {args.output}")


HEAD = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
.viz-root {
  color-scheme: light;
  --page: #f9f9f9; --surface-1: #ffffff; --text-primary: #191919; --text-secondary: #666666;
  --grid: #e7e7e7; --axis: #c2c2c2; --border: rgba(11,11,11,0.10);
  --series-1: #257de0; --series-2: #f47230; --series-3: #00b894; --good: #006c10; --critical: #dc3c3d;
}
@media (prefers-color-scheme: dark) {
  :root:where(:not([data-theme="light"])) .viz-root {
    color-scheme: dark;
    --page: #0b0b0b; --surface-1: #191919; --text-primary: #efefef; --text-secondary: #9c9c9c;
    --grid: #303030; --axis: #474747; --border: rgba(255,255,255,0.10);
    --series-1: #338ced; --series-2: #e76624; --series-3: #00a888; --good: #53c556; --critical: #eb6263;
  }
}
:root[data-theme="dark"] .viz-root {
  color-scheme: dark;
  --page: #0b0b0b; --surface-1: #191919; --text-primary: #efefef; --text-secondary: #9c9c9c;
  --grid: #303030; --axis: #474747; --border: rgba(255,255,255,0.10);
  --series-1: #338ced; --series-2: #e76624; --series-3: #00a888; --good: #53c556; --critical: #eb6263;
}
* { box-sizing: border-box; }
body { margin: 0; }
.viz-root { background: var(--page); color: var(--text-primary); min-height: 100vh;
  font: 15px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif; }
main { max-width: 1180px; margin: 0 auto; padding: 32px 24px 64px; }
header h1 { font-size: 26px; font-weight: 600; margin: 0 0 6px; }
header p { margin: 0; color: var(--text-secondary); max-width: 860px; }
.toolbar { display: flex; gap: 8px; justify-content: flex-end; margin-bottom: 8px; }
button { font: inherit; font-size: 13px; color: var(--text-primary); background: var(--surface-1);
  border: 1px solid var(--border); border-radius: 6px; padding: 4px 10px; cursor: pointer; }
button:hover { background: var(--grid); }
h2 { font-size: 19px; font-weight: 600; margin: 40px 0 4px; }
h2 + p.lede { margin: 0 0 16px; color: var(--text-secondary); max-width: 860px; }
h3.subhead { font-size: 15px; font-weight: 600; margin: 24px 0 2px; }
.card { background: var(--surface-1); border: 1px solid var(--border); border-radius: 10px; padding: 16px 18px; }
.grid2 { display: grid; grid-template-columns: repeat(auto-fit, minmax(420px, 1fr)); gap: 16px; }
.grid3 { display: grid; grid-template-columns: repeat(auto-fit, minmax(330px, 1fr)); gap: 16px; }
.kpis { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 12px; margin-top: 24px; }
.kpi .label { color: var(--text-secondary); font-size: 13px; }
.kpi .value { font-size: 30px; font-weight: 600; line-height: 1.2; }
.kpi .sub { color: var(--text-secondary); font-size: 13px; }
.hero { display: flex; gap: 40px; align-items: flex-end; flex-wrap: wrap; }
.hero .value { font-size: 56px; font-weight: 600; line-height: 1; }
.hero .label { color: var(--text-secondary); font-size: 14px; margin-top: 6px; }
.key { display: inline-block; width: 14px; height: 3px; border-radius: 2px; vertical-align: middle; margin-right: 6px; }
.key.box { height: 10px; width: 10px; border-radius: 2px; }
figure { margin: 0; }
figcaption { font-weight: 600; font-size: 15px; }
figcaption .sub { display: block; font-weight: 400; color: var(--text-secondary); font-size: 13px; }
.legend { display: flex; gap: 16px; flex-wrap: wrap; font-size: 13px; color: var(--text-secondary); margin: 6px 0 2px; }
.chart { position: relative; }
.chart svg { display: block; width: 100%; height: auto; overflow: visible; }
.chart text { fill: var(--text-secondary); font-size: 11px; font-variant-numeric: tabular-nums; }
.chart .axis-title { font-size: 11px; }
.chart .label-strong { fill: var(--text-primary); font-size: 12px; font-weight: 600; }
.tooltip { position: absolute; pointer-events: none; background: var(--surface-1); border: 1px solid var(--border);
  border-radius: 8px; padding: 8px 10px; font-size: 12px; box-shadow: 0 4px 16px rgba(0,0,0,.12);
  white-space: nowrap; opacity: 0; transition: opacity .08s; z-index: 5; }
.tooltip .t-head { color: var(--text-secondary); margin-bottom: 4px; }
.tooltip .t-row { display: flex; align-items: center; gap: 6px; }
.tooltip .t-row b { font-variant-numeric: tabular-nums; min-width: 48px; }
.tableview { display: none; margin-top: 10px; max-height: 280px; overflow: auto; }
.tableview.open { display: block; }
table { border-collapse: collapse; width: 100%; font-size: 12.5px; font-variant-numeric: tabular-nums; }
th, td { text-align: right; padding: 4px 8px; border-bottom: 1px solid var(--grid); }
th:first-child, td:first-child { text-align: left; }
th { color: var(--text-secondary); font-weight: 600; position: sticky; top: 0; background: var(--surface-1); }
.toggle { margin-top: 8px; font-size: 12px; padding: 2px 8px; }
video { width: 100%; border-radius: 8px; background: #000; display: block; }
.video-card h3 { margin: 0 0 2px; font-size: 16px; }
.video-card p { margin: 0 0 10px; color: var(--text-secondary); font-size: 13px; }
.pill { display: inline-flex; align-items: center; gap: 4px; font-size: 12px; padding: 1px 8px; border-radius: 999px;
  border: 1px solid var(--border); color: var(--text-primary); }
.pill svg { width: 12px; height: 12px; }
.method dl { display: grid; grid-template-columns: 220px 1fr; gap: 6px 16px; margin: 0; font-size: 14px; }
.method dt { color: var(--text-secondary); }
.method dd { margin: 0; }
code { font: 12.5px ui-monospace, SFMono-Regular, Menlo, monospace; background: var(--grid); padding: 1px 5px; border-radius: 4px; }
pre { font: 12.5px/1.5 ui-monospace, SFMono-Regular, Menlo, monospace; background: var(--page); border: 1px solid var(--border);
  padding: 12px; border-radius: 8px; overflow-x: auto; }
.note { color: var(--text-secondary); font-size: 13px; }
.caveats li { margin-bottom: 6px; }
</style>
</head>
<body>
<div class="viz-root">
<main>
"""

BODY_V1 = r"""<div class="toolbar"><button id="theme" type="button" aria-label="Toggle light or dark theme">Theme</button></div>
<header>
  <h1>Teaching PROMISE to climb steeper, rougher lunar slopes</h1>
  <p>PPO in Isaac Lab 3.1 with Newton 1.9 and MuJoCo Warp, on deformable lunar regolith (SCM:
  Bekker–Wong pressure and Janosi–Hanamoto shear) at 1.62 m/s². Each rover starts at rest and must make
  8 m of uphill progress within 30 s without leaving its ±1.2 m lane. Here the trained policy is compared
  with the naive controller: every wheel at the 4 rad/s limit, steering straight.</p>
</header>

<section class="card" style="margin-top:24px">
  <div class="hero">
    <div><div class="value" id="hero-learned">__HERO_LEARNED__%</div>
      <div class="label"><span class="key" style="background:var(--series-1)"></span>learned policy, lanes reaching 8 m</div></div>
    <div><div class="value" id="hero-naive">__HERO_NAIVE__%</div>
      <div class="label"><span class="key" style="background:var(--series-2)"></span>naive full speed, same lanes</div></div>
    <div class="note" style="max-width:360px">Unseen terrain at __GRADE__° grade and roughness ×__ROUGH__
      (bump amplitude relative to the original task's maximum). Deterministic actions, seed <span id="seed"></span>,
      <span id="lanes"></span> lanes, first episode per lane only.</div>
  </div>
  <div class="kpis" id="kpis"></div>
</section>

<h2>Videos on the same terrain</h2>
<p class="lede">Each clip replays the recorded Newton states of four lanes on the SCM surface. Ruts deepen
  as the wheels pass. Amber lines mark the lane edges and green marks the 8 m goal. Both policies drive the same
  four lanes with the same soil. The gauge at the top right of each tile is laid out like the rover seen from above.
  Each bar fills to the measured wheel speed, the white tick marks the commanded speed, and a bar turns orange when its
  command drops below 3.5 rad/s. <span id="video-lanes"></span></p>
<div class="grid2">
  <div class="card video-card">
    <h3><span class="key" style="background:var(--series-2)"></span>Naive: all wheels 4 rad/s, no steering</h3>
    <p id="naive-sub"></p>
    <video controls loop muted playsinline preload="metadata" poster="__NAIVE_POSTER__" src="__NAIVE_VIDEO__"></video>
  </div>
  <div class="card video-card">
    <h3><span class="key" style="background:var(--series-1)"></span>Learned PPO policy (__CHECKPOINT__)</h3>
    <p id="learned-sub"></p>
    <video controls loop muted playsinline preload="metadata" poster="__LEARNED_POSTER__" src="__LEARNED_VIDEO__"></video>
  </div>
</div>
<div class="toolbar" style="justify-content:flex-start;margin-top:10px"><button id="sync" type="button">Play both from start</button></div>

<h2>Paths taken by every recorded lane</h2>
<p class="lede">Top view of the base path for every lane in the recording. The naive drive slews sideways on the
  ripples and leaves the lane. The learned policy steers back toward the centreline.</p>
<div class="grid2" id="paths"></div>

<h2>What the policy does on one lane</h2>
<p class="lede" id="trace-lede"></p>
<div class="grid2" id="trace"></div>

<h2>Does the policy use individual wheel speeds?</h2>
<p class="lede" id="wheels-lede"></p>
<div class="grid2" id="wheel-ablation"></div>
<h3 class="subhead" id="wheel-trace-title"></h3>
<p class="note" id="wheel-trace-sub" style="margin:0 0 10px"></p>
<div class="grid3" id="wheel-trace"></div>
<div class="grid2" id="wheel-stats" style="margin-top:16px"></div>

<h2>Success across grades on unseen lanes</h2>
<p class="lede">Each point is the fraction of fresh lanes that reach 8 m, scored once per lane. The policy never
  trained on these seeds. Training ended on a __MINSLOPE__–__MAXSLOPE__° band.</p>
<div class="grid2" id="sweep"></div>
<div class="grid2" id="sweep-time" style="margin-top:16px"></div>

<h2>Why the failures happen</h2>
<p class="lede">The share of unseen lanes that end by leaving the lane or by stalling (5 s without 5 cm of new
  progress), at the roughest setting. No lane in the sweep tipped, grounded, rolled back or went numerically unstable.
  At 30° and above, the learned policy mostly trades lane exits for stalls. Even at full wheel speed, slip on this
  soil rises to about 0.8 at 32°, and both controllers make the same mean progress there.</p>
<div class="grid2" id="causes"></div>

<h2>Training logs</h2>
<p class="lede">__UPDATES__ PPO updates with __ENVS__ parallel lanes, __TRANSITIONS__ transitions in __HOURS__ on one
  RTX 3080 Ti. Curves show a 15-update trailing mean of the training episodes that finished in each update. The
  curriculum makes the training terrain harder over time, so success during training is not comparable with the
  fixed-grade sweep above. Success dipped twice as the grade rose, each time with a burst of lane exits, and recovered
  as the policy learned to steer back.</p>
<div class="grid2" id="training"></div>

<h2>Method</h2>
<div class="card method">
<dl>
  <dt>Simulator</dt><dd>Isaac Lab <code>DirectRLEnv</code> on the Newton backend, MuJoCo Warp solver, 20 Hz policy,
    10 × 5 ms physics substeps per decision. URDF inertias, passive rocker-bogie with differential.</dd>
  <dt>Soil</dt><dd>Warp SCM kernel before every substep: 4 cm columns on a 14 × 6.8 m patch, Bekker–Wong n=1 pressure
    with elastic unloading, Janosi–Hanamoto shear with contact memory, permanent ruts, soil stiffness ±15% per lane.</dd>
  <dt>Terrain curriculum</dt><dd>Grade rises from 6–12° to __MINSLOPE__–__MAXSLOPE__° and bump amplitude from
    20–30% to 65–100% of ×__MAXROUGH__ over 64,000 policy steps per lane (1,000 updates). Then it holds.</dd>
  <dt>Actions (7)</dt><dd>Six wheel-speed corrections and one coordinated steering correction. Wheel speeds run from
    0 to 4 rad/s with a 4 rad/s² slew limit. Steering is limited to ±0.35 rad with a 0.6 rad/s slew limit;
    the front wheels turn together and the rear wheels countersteer. The actor's mean starts exactly at the naive
    command, 4 rad/s straight.</dd>
  <dt>Actor inputs (38)</dt><dd>Body-frame gravity and angular rate, wheel speeds, steering and suspension angles and
    rates, previous commands, plus heading (sin, cos − 1) and lane offset, as from a star tracker or visual
    odometry.</dd>
  <dt>Critic inputs (51)</dt><dd>Actor inputs plus body linear velocity, progress, grade, roughness, soil stiffness
    and six wheel normal loads. These are privileged and used only during training.</dd>
  <dt>Reward</dt><dd>Uphill progress per second minus small costs for load-weighted slip (0.05), lane offset²
    (0.12), heading² (0.1), command changes and time. +15 on reaching 8 m, −20 on any failure.</dd>
  <dt>PPO</dt><dd>RSL-RL, MLP 128-128-64 ELU, γ 0.995, λ 0.95, fixed learning rate 3e-4, no entropy bonus,
    log-std clamped to [0.05, 0.6], 64 steps × __ENVS__ lanes per update.</dd>
</dl>
</div>

<h2>What changed to make training stable</h2>
<div class="card">
<ul class="caveats">
  <li><b>Entropy bonus removed and std capped.</b> With the mean at the 4 rad/s limit, clipped samples cost nothing.
    An entropy bonus of 0.003 inflated the action std from 0.45 to over 1.8 within 500 updates, and success
    collapsed from 100% to 0.</li>
  <li><b>Fixed learning rate.</b> The adaptive-KL schedule raised the rate to 7e-3 once the KL became small. One
    such update locked in a steering bias, and every lane drifted out at 20°.</li>
  <li><b>Heading, lane offset and an asymmetric critic.</b> A proprioceptive policy cannot sense sideways drift, and
    at 30° and roughness ×1.5 lane exits caused most failures for both controllers. The privileged critic
    reduces value noise from terrain the actor cannot see.</li>
  <li><b>Wider steering.</b> On 64 lanes at 30° and roughness ×1.25, the naive drive left the lane on 70%. A
    hand-tuned heading and lane feedback controller limited to ±0.12 rad still left on 66%. With ±0.35 rad the
    same feedback cut lane exits to 19%. The steering joints allow ±1.4 rad.</li>
  <li><b>A small slip cost and one failure penalty.</b> With slip weighted at 0.25 and lane exits penalized more
    than stalls, the first run learned to slow its wheels on 30° lanes. It stopped leaving the lane but stalled on 92%
    of the roughest 30° lanes. SCM shear saturates with slip, so slowing a wheel loses thrust without gaining
    traction. The final run weights slip at 0.05 and penalizes every failure equally.</li>
</ul>
</div>

<h2>Reproduce</h2>
<pre id="repro"></pre>

<h2>Limits</h2>
<div class="card">
<ul class="caveats">
  <li>SCM here smooths over grousers and omits berms, granular flow, rigid rocks and chassis contact. A successful
    simulated climb does not validate the soil model or predict flight performance.</li>
  <li>Heading and lane offset are noiseless here. Real VO or star-tracker estimates would add noise and latency.</li>
  <li>One training seed. Success fractions come from <span id="lanes2"></span> lanes per cell, so differences of a
    few points are within sampling noise (±<span id="ci"></span> points at 50%, 95% CI).</li>
  <li>Per-wheel speed control is available to the policy but barely used. Locking all six wheels at 4 rad/s and
    keeping the learned steering gives the same results within sampling noise. The 4 rad/s limit may simply be too
    low for wheel speed to be a useful lever on this soil.</li>
  <li>The learned policy runs with ±0.35 rad steering. The naive drive keeps its wheels straight, so its steering
    range does not matter.</li>
  <li>Neither controller climbs 32°, and at roughness ×1.5 neither climbs 30°. The gain is in the 26–30° band,
    where the naive drive's failures were mostly lane exits.</li>
</ul>
</div>
<p class="note" style="margin-top:24px">Generated __GENERATED__ by <code>python -m lunar_rl.report</code>.</p>
"""

MIDDLE = r"""</main>
</div>

<script>
const DATA = __DATA__;
const NS = "http://www.w3.org/2000/svg";
const css = (name) => getComputedStyle(document.querySelector(".viz-root")).getPropertyValue(name).trim();
const COLORS = { naive: "--series-2", learned: "--series-1", steer_only: "--series-3" };
const NAMES = { naive: "Naive 4 rad/s", learned: "Learned policy", steer_only: "Learned steering, wheels locked at 4 rad/s" };

function el(tag, attrs = {}, parent) {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
}
function h(tag, attrs = {}, parent, text) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (text != null) e.textContent = text;
  if (parent) parent.appendChild(e);
  return e;
}
function niceTicks(lo, hi, n = 5) {
  const span = hi - lo || 1, raw = span / n, mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const step = [1, 2, 2.5, 5, 10].map(m => m * mag).find(s => span / s <= n) || 10 * mag;
  const out = []; for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(10));
  return out;
}
const fmt = (v, d = 1) => (Math.abs(v) >= 10000 ? (v / 1000).toFixed(0) + "K" : v.toLocaleString(undefined, { maximumFractionDigits: d, minimumFractionDigits: 0 }));

// Generic line chart: series = [{key, name, color, points: [[x,y],...], marker}]
function lineChart(container, { title, sub, series, xLabel, yLabel, yMin, yMax, xFmt = v => fmt(v, 0), yFmt = v => fmt(v, 1),
                                 unit = "", markers = false, height = 240, refLines = [], endLabels = true, legend = true, compact = false }) {
  const fig = h("figure", { class: "card" }, container);
  if (compact) fig.style.padding = "12px 14px";
  const cap = h("figcaption", {}, fig, title);
  if (sub) h("span", { class: "sub" }, cap, sub);
  if (series.length > 1 && legend) {
    const lg = h("div", { class: "legend" }, fig);
    for (const s of series) { const it = h("span", {}, lg); const k = h("span", { class: "key" }, it); k.style.background = `var(${s.color})`; it.append(s.name); }
  }
  const wrap = h("div", { class: "chart" }, fig);
  const W = 520, H = height, m = { l: 44, r: 16, t: 12, b: 36 };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": title }, wrap);
  const xs = series.flatMap(s => s.points.map(p => p[0])), ys = series.flatMap(s => s.points.map(p => p[1]));
  const x0 = Math.min(...xs), x1 = Math.max(...xs);
  const y0 = yMin ?? Math.min(0, ...ys), y1 = yMax ?? Math.max(...ys) * 1.05;
  const X = v => m.l + (v - x0) / (x1 - x0 || 1) * (W - m.l - m.r);
  const Y = v => H - m.b - (v - y0) / (y1 - y0 || 1) * (H - m.t - m.b);
  for (const t of niceTicks(y0, y1)) {
    el("line", { x1: m.l, x2: W - m.r, y1: Y(t), y2: Y(t), stroke: "var(--grid)", "stroke-width": 1 }, svg);
    const tx = el("text", { x: m.l - 6, y: Y(t) + 4, "text-anchor": "end" }, svg); tx.textContent = yFmt(t);
  }
  el("line", { x1: m.l, x2: W - m.r, y1: Y(y0), y2: Y(y0), stroke: "var(--axis)", "stroke-width": 1 }, svg);
  for (const t of niceTicks(x0, x1, 6)) {
    const tx = el("text", { x: X(t), y: H - m.b + 16, "text-anchor": "middle" }, svg); tx.textContent = xFmt(t);
  }
  if (xLabel) { const t = el("text", { x: (m.l + W - m.r) / 2, y: H - 4, "text-anchor": "middle", class: "axis-title" }, svg); t.textContent = xLabel; }
  if (yLabel) { const t = el("text", { x: 4, y: m.t - 2, class: "axis-title" }, svg); t.textContent = yLabel; }
  for (const r of refLines) {
    el("line", { x1: X(r.x), x2: X(r.x), y1: m.t, y2: H - m.b, stroke: "var(--axis)", "stroke-width": 1 }, svg);
    const t = el("text", { x: X(r.x) + 4, y: m.t + 10 }, svg); t.textContent = r.label;
  }
  for (const s of series) {
    const d = s.points.map((p, i) => `${i ? "L" : "M"}${X(p[0]).toFixed(1)},${Y(p[1]).toFixed(1)}`).join("");
    el("path", { d, fill: "none", stroke: `var(${s.color})`, "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round" }, svg);
    if (markers) for (const p of s.points) el("circle", { cx: X(p[0]), cy: Y(p[1]), r: 4, fill: `var(${s.color})`, stroke: "var(--surface-1)", "stroke-width": 2 }, svg);
  }
  // Direct end labels when two series separate at the right edge.
  if (series.length === 2 && endLabels) {
    const ends = series.map(s => s.points[s.points.length - 1]);
    if (Math.abs(Y(ends[0][1]) - Y(ends[1][1])) > 14) series.forEach((s, i) => {
      const above = Y(ends[i][1]) < Y(ends[1 - i][1]) || Y(ends[i][1]) + 16 > H - m.b - 2;
      const ly = Math.max(m.t + 10, Y(ends[i][1]) + (above ? -8 : 16));
      const t = el("text", { x: X(ends[i][0]) - 4, y: ly, "text-anchor": "end", class: "label-strong" }, svg);
      t.textContent = yFmt(ends[i][1]) + unit;
    });
  }
  // Crosshair + tooltip.
  const cross = el("line", { y1: m.t, y2: H - m.b, stroke: "var(--axis)", "stroke-width": 1, opacity: 0 }, svg);
  const dots = series.map(s => el("circle", { r: 4, fill: `var(${s.color})`, stroke: "var(--surface-1)", "stroke-width": 2, opacity: 0 }, svg));
  const tip = h("div", { class: "tooltip" }, wrap);
  const hit = el("rect", { x: m.l, y: m.t, width: W - m.l - m.r, height: H - m.t - m.b, fill: "transparent", tabindex: 0 }, svg);
  const allX = [...new Set(xs)].sort((a, b) => a - b);
  function show(xv) {
    const xi = allX.reduce((b, v) => Math.abs(v - xv) < Math.abs(b - xv) ? v : b, allX[0]);
    cross.setAttribute("x1", X(xi)); cross.setAttribute("x2", X(xi)); cross.setAttribute("opacity", 1);
    tip.replaceChildren(); h("div", { class: "t-head" }, tip, `${xLabel || "x"} ${xFmt(xi)}`);
    series.forEach((s, i) => {
      const p = s.points.reduce((b, q) => Math.abs(q[0] - xi) < Math.abs(b[0] - xi) ? q : b, s.points[0]);
      dots[i].setAttribute("cx", X(p[0])); dots[i].setAttribute("cy", Y(p[1])); dots[i].setAttribute("opacity", 1);
      const row = h("div", { class: "t-row" }, tip); const k = h("span", { class: "key" }, row); k.style.background = `var(${s.color})`;
      h("b", {}, row, yFmt(p[1]) + unit); h("span", {}, row, s.name);
    });
    const bb = wrap.getBoundingClientRect(), px = X(xi) / W * bb.width;
    tip.style.left = Math.min(px + 12, bb.width - tip.offsetWidth - 4) + "px"; tip.style.top = "8px"; tip.style.opacity = 1;
  }
  function hide() { cross.setAttribute("opacity", 0); dots.forEach(d => d.setAttribute("opacity", 0)); tip.style.opacity = 0; }
  hit.addEventListener("pointermove", e => { const r = svg.getBoundingClientRect(); show(x0 + ((e.clientX - r.left) / r.width * W - m.l) / (W - m.l - m.r) * (x1 - x0)); });
  hit.addEventListener("pointerleave", hide);
  let ki = 0;
  hit.addEventListener("focus", () => show(allX[ki]));
  hit.addEventListener("blur", hide);
  hit.addEventListener("keydown", e => { if (e.key === "ArrowRight") ki = Math.min(allX.length - 1, ki + 1); else if (e.key === "ArrowLeft") ki = Math.max(0, ki - 1); else return; e.preventDefault(); show(allX[ki]); });
  tableToggle(fig, [xLabel || "x", ...series.map(s => s.name + (unit ? ` (${unit.trim()})` : ""))],
    allX.map(xv => [xFmt(xv), ...series.map(s => { const p = s.points.find(q => q[0] === xv); return p ? yFmt(p[1]) : "–"; })]));
}

function tableToggle(fig, head, rows) {
  const btn = h("button", { class: "toggle", type: "button", "aria-expanded": "false" }, fig, "Show table");
  const box = h("div", { class: "tableview" }, fig);
  const t = h("table", {}, box); const tr = h("tr", {}, h("thead", {}, t));
  head.forEach(c => h("th", {}, tr, c));
  const tb = h("tbody", {}, t);
  rows.forEach(r => { const row = h("tr", {}, tb); r.forEach(c => h("td", {}, row, c)); });
  btn.addEventListener("click", () => { const o = box.classList.toggle("open"); btn.textContent = o ? "Hide table" : "Show table"; btn.setAttribute("aria-expanded", o); });
}

// Grouped bars for failure causes.
function barChart(container, { title, sub, groups, keys, names, colors, yMax = 100, unit = "%" }) {
  const fig = h("figure", { class: "card" }, container);
  const cap = h("figcaption", {}, fig, title); if (sub) h("span", { class: "sub" }, cap, sub);
  const lg = h("div", { class: "legend" }, fig);
  keys.forEach((k, i) => { const it = h("span", {}, lg); const s = h("span", { class: "key box" }, it); s.style.background = `var(${colors[i]})`; it.append(names[i]); });
  const wrap = h("div", { class: "chart" }, fig);
  const W = 520, H = 220, m = { l: 40, r: 10, t: 12, b: 36 };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": title }, wrap);
  const Y = v => H - m.b - v / yMax * (H - m.t - m.b);
  for (const t of niceTicks(0, yMax, 4)) {
    el("line", { x1: m.l, x2: W - m.r, y1: Y(t), y2: Y(t), stroke: "var(--grid)" }, svg);
    const tx = el("text", { x: m.l - 6, y: Y(t) + 4, "text-anchor": "end" }, svg); tx.textContent = t + unit;
  }
  el("line", { x1: m.l, x2: W - m.r, y1: Y(0), y2: Y(0), stroke: "var(--axis)" }, svg);
  const band = (W - m.l - m.r) / groups.length, bw = Math.min(18, (band - 16) / keys.length - 2);
  const tip = h("div", { class: "tooltip" }, wrap);
  groups.forEach((g, gi) => {
    const cx = m.l + band * (gi + 0.5);
    const tx = el("text", { x: cx, y: H - m.b + 16, "text-anchor": "middle" }, svg); tx.textContent = g.label;
    keys.forEach((k, ki) => {
      const v = g.values[ki], x = cx - (keys.length * (bw + 2)) / 2 + ki * (bw + 2);
      const y = Y(v), hgt = Y(0) - y;
      if (hgt > 0.5) {
        const r = Math.min(4, hgt, bw / 2);
        el("path", { d: `M${x},${Y(0)}V${y + r}Q${x},${y} ${x + r},${y}H${x + bw - r}Q${x + bw},${y} ${x + bw},${y + r}V${Y(0)}Z`, fill: `var(${colors[ki]})` }, svg);
      }
      const hit = el("rect", { x: x - 1, y: m.t, width: bw + 2, height: Y(0) - m.t, fill: "transparent", tabindex: 0 }, svg);
      const on = () => { tip.replaceChildren(); h("div", { class: "t-head" }, tip, g.label); const row = h("div", { class: "t-row" }, tip);
        const kk = h("span", { class: "key box" }, row); kk.style.background = `var(${colors[ki]})`; h("b", {}, row, fmt(v, 0) + unit); h("span", {}, row, names[ki]);
        const bb = wrap.getBoundingClientRect(); tip.style.left = Math.min((x + bw + 6) / W * bb.width, bb.width - tip.offsetWidth - 4) + "px"; tip.style.top = "8px"; tip.style.opacity = 1; };
      hit.addEventListener("pointerenter", on); hit.addEventListener("focus", on);
      const off = () => tip.style.opacity = 0; hit.addEventListener("pointerleave", off); hit.addEventListener("blur", off);
    });
  });
  tableToggle(fig, ["", ...names], groups.map(g => [g.label, ...g.values.map(v => fmt(v, 0) + unit)]));
}

// Top-view path plot.
function pathPlot(container, key) {
  const rec = DATA.recordings[key];
  const fig = h("figure", { class: "card" }, container);
  const cap = h("figcaption", {}, fig, NAMES[key]);
  const ok = rec.lanes.filter(l => l.success).length;
  h("span", { class: "sub" }, cap, `${ok} of ${rec.lanes.length} lanes reach 8 m at ${rec.meta.slope}° grade, roughness ×${rec.meta.roughness}`);
  const wrap = h("div", { class: "chart" }, fig);
  const W = 520, H = 210, m = { l: 40, r: 14, t: 10, b: 34 };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": `Top-view paths, ${NAMES[key]}` }, wrap);
  const X = v => m.l + (v + 0.5) / 9.0 * (W - m.l - m.r), Y = v => m.t + (1.6 - v) / 3.2 * (H - m.t - m.b);
  for (const y of [-1.2, 0, 1.2]) el("line", { x1: X(-0.5), x2: X(8.5), y1: Y(y), y2: Y(y), stroke: y === 0 ? "var(--grid)" : "var(--axis)" }, svg);
  el("line", { x1: X(8), x2: X(8), y1: Y(1.2), y2: Y(-1.2), stroke: "var(--good)", "stroke-width": 2 }, svg);
  for (const x of [0, 2, 4, 6, 8]) { const t = el("text", { x: X(x), y: H - m.b + 16, "text-anchor": "middle" }, svg); t.textContent = x + " m"; }
  for (const y of [-1.2, 0, 1.2]) { const t = el("text", { x: m.l - 6, y: Y(y) + 4, "text-anchor": "end" }, svg); t.textContent = (y > 0 ? "+" : "") + y; }
  const t1 = el("text", { x: (m.l + W) / 2, y: H - 4, "text-anchor": "middle", class: "axis-title" }, svg); t1.textContent = "uphill progress x";
  const t2 = el("text", { x: X(8) - 4, y: Y(1.2) - 3, "text-anchor": "end" }, svg); t2.textContent = "goal";
  rec.lanes.forEach(l => {
    const d = l.x.map((x, i) => `${i ? "L" : "M"}${X(x).toFixed(1)},${Y(l.y[i]).toFixed(1)}`).join("");
    el("path", { d, fill: "none", stroke: `var(${COLORS[key]})`, "stroke-width": 1.5, opacity: l.success ? 0.9 : 0.45, "stroke-linecap": "round" }, svg);
    const ex = l.x[l.x.length - 1], ey = l.y[l.y.length - 1];
    if (!l.success) {
      const s = 4; el("path", { d: `M${X(ex) - s},${Y(ey) - s}L${X(ex) + s},${Y(ey) + s}M${X(ex) - s},${Y(ey) + s}L${X(ex) + s},${Y(ey) - s}`, stroke: "var(--critical)", "stroke-width": 2, "stroke-linecap": "round" }, svg);
    }
  });
  const note = h("div", { class: "legend" }, fig);
  const a = h("span", {}, note); const k1 = h("span", { class: "key" }, a); k1.style.background = `var(${COLORS[key]})`; a.append("base path");
  const b = h("span", {}, note); b.append("✕ failure point");
  const c = h("span", {}, note); const k3 = h("span", { class: "key" }, c); k3.style.background = "var(--axis)"; c.append("lane edge ±1.2 m");
  tableToggle(fig, ["lane", "outcome", "end x (m)", "end y (m)", "time (s)"], rec.lanes.map((l, i) => [i, l.success ? "reached 8 m" : "failed", l.x[l.x.length - 1].toFixed(2), l.y[l.y.length - 1].toFixed(2), l.time.toFixed(1)]));
}

"""

RENDER_V1 = r"""function render() {
  const rows = DATA.sweep;
  document.getElementById("seed").textContent = DATA.seed;
  document.getElementById("lanes").textContent = DATA.lanes;
  document.getElementById("lanes2").textContent = DATA.lanes;
  document.getElementById("ci").textContent = (196 * Math.sqrt(0.25 / DATA.lanes)).toFixed(0);
  const roughs = [...new Set(rows.map(r => r.roughness))].sort((a, b) => a - b);
  const grades = [...new Set(rows.map(r => r.grade))].sort((a, b) => a - b);
  const pick = (p, g, r) => rows.find(x => x.policy === p && x.grade === g && x.roughness === r);

  // KPI row: hardest cell where the learned policy still mostly succeeds.
  const kpis = document.getElementById("kpis"); kpis.replaceChildren();
  const maxR = Math.max(...roughs);
  const solved = p => Math.max(-Infinity, ...grades.filter(g => (pick(p, g, maxR)?.success ?? 0) >= 0.8));
  const fmtG = g => isFinite(g) ? g + "°" : "none";
  const rec = DATA.recordings;
  const tiles = [
    ["Steepest grade with ≥80% success", `${fmtG(solved("learned"))} vs ${fmtG(solved("naive"))}`, `learned vs naive, roughness ×${maxR}`],
    ["Recorded lanes reaching 8 m", `${rec.learned.lanes.filter(l => l.success).length} / ${rec.learned.lanes.length} vs ${rec.naive.lanes.filter(l => l.success).length} / ${rec.naive.lanes.length}`, `videos and paths, ${rec.learned.meta.slope}°`],
    ["Training", `${DATA.updates.toLocaleString()} updates`, `${(DATA.transitions / 1e6).toFixed(0)}M transitions, ${(DATA.hours * 60).toFixed(0)} min`],
    ["Curriculum ends at", `${DATA.run.max_slope - 8}–${DATA.run.max_slope}°`, `roughness up to ×${DATA.run.max_roughness}`],
  ];
  for (const [label, value, sub] of tiles) { const t = h("div", { class: "kpi" }, kpis); h("div", { class: "label" }, t, label); h("div", { class: "value" }, t, value); h("div", { class: "sub" }, t, sub); }

  document.getElementById("naive-sub").textContent = `${rec.naive.lanes.filter(l => l.success).length} of ${rec.naive.lanes.length} recorded lanes reach 8 m at ${rec.naive.meta.slope}°, roughness ×${rec.naive.meta.roughness}.`;
  document.getElementById("learned-sub").textContent = `${rec.learned.lanes.filter(l => l.success).length} of ${rec.learned.lanes.length} recorded lanes reach 8 m on the same terrain.`;

  const paths = document.getElementById("paths"); paths.replaceChildren();
  pathPlot(paths, "naive"); pathPlot(paths, "learned");

  const vl = DATA.video_lanes, naiveFail = vl.filter(i => !rec.naive.lanes[i].success).length;
  document.getElementById("video-lanes").textContent = `The clips show lanes ${vl.join(", ")} of the ${rec.naive.lanes.length} recorded. They were chosen to show how the naive drive fails: it fails on ${naiveFail} of these 4, but on ${rec.naive.lanes.filter(l => !l.success).length} of all ${rec.naive.lanes.length}. The path plots below include every recorded lane.`;
  const tl = DATA.trace_lane, tr0 = document.getElementById("trace"); tr0.replaceChildren();
  document.getElementById("trace-lede").textContent = `Lane ${tl} from the videos (${rec.learned.meta.slope}° grade, roughness ×${rec.learned.meta.roughness}). The naive drive holds 4 rad/s and never steers, so ripples push it sideways until it leaves the lane. The learned policy keeps its wheels at the limit and steers back toward the centreline. The per-wheel commands are in the next section.`;
  const traceSeries = (field) => ["learned", "naive"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
    points: rec[p].trace.t.map((t, i) => [t, rec[p].trace[field][i]]) }));
  lineChart(tr0, { title: "Lateral offset", sub: "base y, lane edges at ±1.2 m", series: traceSeries("y"), xLabel: "time (s)", yMin: -1.3, yMax: 1.3, unit: " m", yFmt: v => fmt(v, 2), xFmt: v => fmt(v, 1), refLines: [] });
  lineChart(tr0, { title: "Steering command", sub: "front wheels, rear countersteer, ±0.35 rad limit", series: traceSeries("steer"), xLabel: "time (s)", yMin: -0.36, yMax: 0.36, unit: " rad", yFmt: v => fmt(v, 2), xFmt: v => fmt(v, 1) });

  // Per-wheel control: ablation, per-wheel traces, per-wheel statistics.
  const W = rec.learned.wheels, WN = rec.naive.wheels, short = ["FL", "ML", "RL", "FR", "MR", "RR"];
  const cellOf = (p, g, r) => pick(p, g, r);
  const hard = [[30, 1], [28, maxR], [30, maxR]].filter(([g, r]) => cellOf("steer_only", g, r));
  const abl = hard.map(([g, r]) => `${g}° ×${r}: ${["learned", "steer_only", "naive"].map(p => fmt(100 * cellOf(p, g, r).success, 0) + "%").join(" / ")}`).join("; ");
  document.getElementById("wheels-lede").textContent =
    `Mostly no. Each wheel has its own speed command, but the policy holds five of the six at the 4 rad/s limit almost all the time, because its raw outputs sit far past the saturation point. ` +
    `The one exception is the rear-left wheel, which drops below 3.5 rad/s in ${fmt(W.slow[2], 0)}% of steps (any other wheel: ${fmt(Math.max(W.slow[0], W.slow[1], W.slow[3], W.slow[4], W.slow[5]), 1)}%). ` +
    `It slows almost only while the policy steers right: its mean command is ${W.rear_left_in_turn} rad/s during right turns (steer < −0.1 rad, ${fmt(W.right_turn_share, 0)}% of steps) and ${W.rear_left_straight} rad/s otherwise. ` +
    `That does not help the turn. In a separate test on 64 lanes at 28° and roughness ×1.5, slowing the rear-left wheel to 3 rad/s for 2 s yawed the rover 0.043 rad to the left, and slowing the rear-right yawed it 0.055 rad to the right. ` +
    `With −0.2 rad of steering, adding the slow rear-left wheel cut the right yaw from 0.154 to 0.094 rad and the uphill progress from 1.01 to 0.94 m. ` +
    `It damps right turns at some cost in progress. It looks like a habit the policy picked up in one turning direction, not a traction strategy. ` +
    `Holding all six wheels at 4 rad/s while keeping the learned steering gives the same results within sampling noise (learned / wheels locked / naive, ${abl}). ` +
    `The gain over the naive drive comes from steering. Small multiples of all six wheels for one lane, per-wheel statistics over all recorded lanes, and a live per-wheel gauge in the top-right corner of each video show the same picture.`;
  const ab = document.getElementById("wheel-ablation"); ab.replaceChildren();
  for (const r of roughs) {
    const ser = ["learned", "steer_only", "naive"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
      points: grades.map(g => [g, 100 * (pick(p, g, r)?.success ?? NaN)]).filter(q => isFinite(q[1])) }));
    lineChart(ab, { title: `Per-wheel speed ablation, roughness ×${r}`, sub: `success on ${DATA.lanes} unseen lanes; locked wheels keep the learned steering`, series: ser, xLabel: "grade (°)", yMin: 0, yMax: 100, unit: "%", markers: true, yFmt: v => fmt(v, 0), height: 230, endLabels: false });
  }

  document.getElementById("wheel-trace-title").textContent = `Each wheel on lane ${tl}`;
  document.getElementById("wheel-trace-sub").textContent = "Commanded wheel speed for both controllers, and the learned policy's measured wheel speed. Panels are laid out like the rover seen from above, front at the top. The motors are torque-limited at 80 N·m, so a loaded rear wheel can lag its command.";
  const wt = document.getElementById("wheel-trace"); wt.replaceChildren();
  wt.style.gridTemplateColumns = "repeat(auto-fit, minmax(340px, 1fr))";
  for (const row of [0, 1, 2]) for (const side of [0, 1]) {
    const i = row + 3 * side;
    const series = [
      { key: "learned", name: "Learned command", color: COLORS.learned, points: rec.learned.trace.t.map((t, k) => [t, rec.learned.trace.wheel_cmd[i][k]]) },
      { key: "measured", name: "Learned measured", color: "--axis", points: rec.learned.trace.t.map((t, k) => [t, rec.learned.trace.wheel_speed[i][k]]) },
      { key: "naive", name: "Naive command", color: COLORS.naive, points: rec.naive.trace.t.map((t, k) => [t, rec.naive.trace.wheel_cmd[i][k]]) },
    ];
    lineChart(wt, { title: W.names[i][0].toUpperCase() + W.names[i].slice(1), series, xLabel: "time (s)", yMin: 0, yMax: 4.2, unit: " rad/s", yFmt: v => fmt(v, 1), xFmt: v => fmt(v, 0), height: 170, endLabels: false, legend: i === 0, compact: true });
  }

  const ws = document.getElementById("wheel-stats"); ws.replaceChildren();
  barChart(ws, { title: "Share of time below 3.5 rad/s", sub: `per wheel, all ${rec.learned.lanes.length} recorded lanes, after the 1 s spin-up`, keys: ["learned", "naive"],
    names: [NAMES.learned, NAMES.naive], colors: [COLORS.learned, COLORS.naive], yMax: Math.max(25, Math.ceil(Math.max(...W.slow, ...WN.slow) / 5) * 5),
    groups: short.map((n, i) => ({ label: n, values: [W.slow[i], WN.slow[i]] })) });
  const fig = h("figure", { class: "card" }, ws);
  const cap = h("figcaption", {}, fig, "Per-wheel averages");
  h("span", { class: "sub" }, cap, "Command and measured speed in rad/s, normal load in N, load-weighted scrub speed in m/s, and the share of steps where the motor lags its command by more than 0.2 rad/s (torque-limited)");
  const tbl = h("table", { style: "margin-top:10px" }, fig);
  const hr = h("tr", {}, h("thead", {}, tbl));
  ["wheel", "command", "speed", "load", "slip", "torque-limited", "naive speed", "naive limited"].forEach(c => h("th", {}, hr, c));
  const tb = h("tbody", {}, tbl);
  W.names.forEach((n, i) => {
    const r = h("tr", {}, tb);
    [n, W.cmd[i].toFixed(2), W.speed[i].toFixed(2), fmt(W.load[i], 0), W.slip[i].toFixed(2), fmt(W.limited[i], 0) + "%", WN.speed[i].toFixed(2), fmt(WN.limited[i], 0) + "%"].forEach(c => h("td", {}, r, c));
  });
  h("p", { class: "note", style: "margin:10px 0 0" }, fig, `The rear wheels carry about ${fmt((W.load[2] + W.load[5]) / (W.load[0] + W.load[3]), 1)}× the load of the front wheels on this grade. They are torque-limited much more often and spin slower than commanded for both controllers.`);

  const sweep = document.getElementById("sweep"); sweep.replaceChildren();
  const sweepTime = document.getElementById("sweep-time"); sweepTime.replaceChildren();
  for (const r of roughs) {
    const ser = ["learned", "naive"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
      points: grades.map(g => [g, 100 * (pick(p, g, r)?.success ?? NaN)]).filter(q => isFinite(q[1])) }));
    lineChart(sweep, { title: `Success rate, roughness ×${r}`, sub: `${DATA.lanes} unseen lanes per point`, series: ser, xLabel: "grade (°)", yMin: 0, yMax: 100, unit: "%", markers: true, yFmt: v => fmt(v, 0), height: 230 });
    const tser = ["learned", "naive"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
      points: grades.map(g => [g, pick(p, g, r)?.distance_m ?? NaN]).filter(q => isFinite(q[1])) }));
    lineChart(sweepTime, { title: `Mean uphill progress, roughness ×${r}`, sub: "metres before success, failure or timeout (goal 8 m)", series: tser, xLabel: "grade (°)", yMin: 0, yMax: 8.5, unit: " m", markers: true, height: 230, yFmt: v => fmt(v, 1) });
  }

  const causes = document.getElementById("causes"); causes.replaceChildren();
  for (const [cause, label] of [["lane", "Left the lane"], ["stall", "Stalled"]]) {
    barChart(causes, { title: `${label}, roughness ×${maxR}`, sub: `share of ${DATA.lanes} unseen lanes per grade`,
      keys: ["learned", "naive"], names: [NAMES.learned, NAMES.naive], colors: [COLORS.learned, COLORS.naive],
      groups: grades.map(g => ({ label: g + "°", values: ["learned", "naive"].map(p => 100 * (pick(p, g, maxR)?.["fail_" + cause] ?? 0)) })) });
  }

  const tr = document.getElementById("training"); tr.replaceChildren();
  const T = DATA.training;
  const one = (k, name) => [{ key: k, name, color: "--series-1", points: T[k] }];
  lineChart(tr, { title: "Training success", sub: "finished training episodes reaching 8 m", series: one("success", "success"), xLabel: "PPO update", yMin: 0, yMax: 100, unit: "%", yFmt: v => fmt(v, 0) });
  lineChart(tr, { title: "Curriculum grade", sub: "mean grade of finished training lanes", series: one("grade", "grade"), xLabel: "PPO update", yMin: 0, unit: "°" });
  lineChart(tr, { title: "Mean episode reward", series: one("reward", "reward"), xLabel: "PPO update", unit: "" });
  lineChart(tr, { title: "Time to finish", sub: "seconds per finished training episode", series: one("time", "time"), xLabel: "PPO update", yMin: 0, unit: " s" });
  lineChart(tr, { title: "Load-weighted slip", sub: "mean scrub speed per episode", series: one("slip", "slip"), xLabel: "PPO update", yMin: 0, unit: " m/s", yFmt: v => fmt(v, 2) });
  lineChart(tr, { title: "Lane exits during training", sub: "share of finished training episodes", series: one("lane", "lane exits"), xLabel: "PPO update", yMin: 0, unit: "%", yFmt: v => fmt(v, 0) });
  lineChart(tr, { title: "Policy action std", sub: "mean across 7 actions, clamped at 0.6", series: one("std", "std"), xLabel: "PPO update", yMin: 0, unit: "", yFmt: v => fmt(v, 2) });
  lineChart(tr, { title: "Value loss", series: one("value_loss", "value loss"), xLabel: "PPO update", yMin: 0, unit: "" });

  const R = DATA.run;
  document.getElementById("repro").textContent = [
    "source .build-rl/bin/activate",
    `python -m lunar_rl.train --num-envs ${R.num_envs} --iterations ${R.iterations} --start-speed ${R.start_speed} \\`,
    `    --max-slope ${R.max_slope} --max-roughness ${R.max_roughness} --curriculum-steps ${R.curriculum_steps} --run-dir ${R.run_dir}`,
    `cp ${R.run_dir}/model_${DATA.updates - 1}.pt ${DATA.checkpoint}`,
    `python -m lunar_rl.sweep --checkpoint ${DATA.checkpoint} --lanes ${DATA.lanes} --output lunar_rl/report/sweep.json  # naive, learned, steer_only`,
    `python -m lunar_rl.record --speed 4 --slope ${rec.naive.meta.slope} --roughness ${rec.naive.meta.roughness} --num-envs ${rec.naive.meta.lanes} --output lunar_rl/report/naive.npz`,
    `python -m lunar_rl.record --checkpoint ${DATA.checkpoint} --slope ${rec.learned.meta.slope} --roughness ${rec.learned.meta.roughness} --num-envs ${rec.learned.meta.lanes} --output lunar_rl/report/learned.npz`,
    `for p in naive learned; do MUJOCO_GL=egl python -m lunar_rl.render lunar_rl/report/$p.npz --lanes ${DATA.video_lanes.join(" ")} --output lunar_rl/report/$p.mp4 --poster lunar_rl/report/$p.png; done`,
    `python -m lunar_rl.report --run ${R.run_dir} --checkpoint ${DATA.checkpoint} --sweep lunar_rl/report/sweep.json \\`,
    `    --naive-video lunar_rl/report/naive.mp4 --learned-video lunar_rl/report/learned.mp4 \\`,
    `    --naive-recording lunar_rl/report/naive.npz --learned-recording lunar_rl/report/learned.npz \\`,
    `    --video-lanes ${DATA.video_lanes.join(" ")} --trace-lane ${DATA.trace_lane} --output lunar_rl/report/index.html`,
  ].join("\n");
}

"""

TAIL = r"""document.getElementById("theme").addEventListener("click", () => {
  const root = document.documentElement;
  const dark = root.dataset.theme ? root.dataset.theme === "dark" : matchMedia("(prefers-color-scheme: dark)").matches;
  root.dataset.theme = dark ? "light" : "dark";
});
document.getElementById("sync").addEventListener("click", () => {
  for (const v of document.querySelectorAll("video")) { v.currentTime = 0; v.play(); }
});
render();
</script>
</body>
</html>
"""

TEMPLATE = HEAD + BODY_V1 + MIDDLE + RENDER_V1 + TAIL

BODY_FAST = r"""<div class="toolbar"><button id="theme" type="button" aria-label="Toggle light or dark theme">Theme</button></div>
<header>
  <h1>Raising the wheel speed limit to __LIMIT__ rad/s</h1>
  <p>Second experiment on the same PROMISE lunar climb: PPO in Isaac Lab 3.1 with Newton 1.9 and MuJoCo Warp, on SCM
  lunar regolith at 1.62 m/s². The wheel speed limit rises from the URDF's 4 rad/s to __LIMIT__ rad/s. The
  4 rad/s² acceleration limit, 80 N·m torque limit, ±0.35 rad steering, terrain and scoring are unchanged. The policy
  is compared with two naive drives, every wheel at 4 rad/s and every wheel at __LIMIT__ rad/s, both steering straight.
  The <a href="__PREVIOUS__">4 rad/s report</a> is unchanged.</p>
</header>

<section class="card" style="margin-top:24px">
  <div class="hero" id="hero"></div>
  <div class="kpis" id="kpis"></div>
</section>

<h2>Videos on the same terrain</h2>
<p class="lede">Each clip replays the recorded Newton states of four lanes on the SCM surface. Ruts deepen as the
  wheels pass. Amber lines mark the lane edges and green marks the 8 m goal. All three controllers drive the same lanes
  on the same soil. The gauge at the top right of each tile is laid out like the rover seen from above. Each bar
  fills to the measured wheel speed on a 0–__LIMIT__ rad/s scale, and the white tick marks the command. A bar turns
  orange when its command drops below 87.5% of the limit. <span id="video-lanes"></span></p>
<div class="grid3" id="videos"></div>
<div class="toolbar" style="justify-content:flex-start;margin-top:10px"><button id="sync" type="button">Play all from start</button></div>

<h2>Paths taken by every recorded lane</h2>
<p class="lede">Top view of the base path for every lane in the recording.</p>
<div class="grid3" id="paths"></div>

<h2>Success across grades on unseen lanes</h2>
<p class="lede" id="sweep-lede"></p>
<div class="grid2" id="sweep"></div>
<div class="grid2" id="sweep-time" style="margin-top:16px"></div>

<h2>Does the policy use individual wheel speeds now?</h2>
<p class="lede" id="wheels-lede"></p>
<div id="wheel-paired" style="margin-bottom:16px"></div>
<div class="grid2" id="wheel-ablation"></div>
<h3 class="subhead" id="wheel-trace-title"></h3>
<p class="note" id="wheel-trace-sub" style="margin:0 0 10px"></p>
<div class="grid3" id="wheel-trace"></div>
<div class="grid2" id="wheel-stats" style="margin-top:16px"></div>

<h2>Why the failures happen</h2>
<p class="lede">The share of unseen lanes that end by leaving the lane or by stalling (5 s without 5 cm of new
  progress), at the roughest setting. A lane can count under more than one cause.</p>
<div class="grid2" id="causes"></div>

<h2>Compared with the 4 rad/s policy</h2>
<p class="lede" id="compare-lede"></p>
<div class="grid2" id="compare"></div>

<h2>Training logs</h2>
<p class="lede">__UPDATES__ PPO updates with __ENVS__ parallel lanes, __TRANSITIONS__ transitions in __HOURS__ on one
  RTX 3080 Ti. Curves show a 15-update trailing mean of the training episodes that finished in each update. The
  curriculum makes the training terrain harder over time, so success during training is not comparable with the
  fixed-grade sweep above.</p>
<div class="grid2" id="training"></div>

<h2>Method changes from the 4 rad/s run</h2>
<div class="card method">
<dl>
  <dt>Wheel speed</dt><dd>Action +1 commands __LIMIT__ rad/s, 0 commands 3/4 of the limit and −1 stops the wheel, the
    same curve as before scaled by limit ÷ 4. The acceleration limit stays at 4 rad/s², so spinning up to
    __LIMIT__ rad/s from rest takes __SPINUP__ s. Observations divide wheel speeds and commands by the limit.</dd>
  <dt>Torque</dt><dd>Unchanged at 80 N·m with a 400 N·m·s/rad velocity gain. MuJoCo Warp does not apply the URDF's
    joint velocity limit, so the drives track up to the raised command.</dd>
  <dt>Initial policy</dt><dd>The actor's mean starts at 6 rad/s straight, inside the range rather than at the limit.</dd>
  <dt>Saturation cost</dt><dd>Actions are no longer clipped before PPO sees them. The task clamps them to ±1 and
    subtracts 0.1 × the squared excess from the reward. In the 4 rad/s run the raw outputs drifted far past +1,
    where small changes no longer moved the wheel.</dd>
  <dt>Curriculum</dt><dd>Grade rises from 6–12° to __MINSLOPE__–__MAXSLOPE__° and bump amplitude from 20–30% to 65–100%
    of ×__MAXROUGH__ over 64,000 policy steps per lane (1,000 updates), then holds.</dd>
  <dt>Unchanged</dt><dd>Actor inputs (38) with heading and lane offset, privileged critic (51), reward weights,
    −20 failure penalty, PPO settings and the terrain and soil model.</dd>
</dl>
</div>

<h2>Reproduce</h2>
<pre id="repro"></pre>

<h2>Limits</h2>
<div class="card">
<ul class="caveats" id="limits">
  <li>__LIMIT__ rad/s is twice the URDF drive limit. A real PROMISE actuator, gearbox or thermal budget may not
    support it, and this model has no motor power, back-EMF or heating model, only the 80 N·m torque clamp.</li>
  <li>Faster wheels slip more. Load-weighted slip roughly doubles, which on real regolith means more excavation and
    sinkage than this SCM model, which smooths over grousers and omits berms and granular flow, can show.</li>
  <li>Heading and lane offset are noiseless. One training seed. Success fractions come from <span id="lanes2"></span>
    lanes per cell, so differences of a few points are within sampling noise (±<span id="ci"></span> points at 50%,
    95% CI).</li>
</ul>
</div>
<p class="note" style="margin-top:24px">Generated __GENERATED__ by <code>python -m lunar_rl.report --layout fast</code>.</p>
"""

RENDER_FAST = r"""function render() {
  const rows = DATA.sweep, prev = DATA.previous, rec = DATA.recordings, L = DATA.limit;
  NAMES.naive = "Naive 4 rad/s"; NAMES.naive_fast = `Naive ${L} rad/s`; NAMES.learned = `Learned, ${L} rad/s limit`;
  NAMES.steer_only = `Learned steering, wheels locked at ${L} rad/s`; NAMES.learned_4 = "Learned, 4 rad/s limit (previous report)";
  // Three validated hues (all-pairs safe) plus neutral grey for the previous-report reference.
  COLORS.learned = "--series-1"; COLORS.naive_fast = "--series-2"; COLORS.naive = "--series-3"; COLORS.steer_only = "--series-3";
  COLORS.learned_4 = "--text-secondary";
  // Equal-wheel ablation uses the neutral grey; it never shares a chart with the previous-report line.
  NAMES.mean_wheels = "Learned steering, equal wheels at the policy's mean speed"; COLORS.mean_wheels = "--text-secondary";
  document.getElementById("lanes2").textContent = DATA.lanes;
  document.getElementById("ci").textContent = (196 * Math.sqrt(0.25 / DATA.lanes)).toFixed(0);
  const roughs = [...new Set(rows.map(r => r.roughness))].sort((a, b) => a - b);
  const grades = [...new Set(rows.map(r => r.grade))].sort((a, b) => a - b);
  const pick = (p, g, r) => p === "learned_4" ? prev.find(x => x.policy === "learned" && x.grade === g && x.roughness === r)
                                              : rows.find(x => x.policy === p && x.grade === g && x.roughness === r);
  const maxR = Math.max(...roughs);
  const pct = v => v == null ? "–" : fmt(100 * v, 0) + "%";

  // Hero: the hardest cell where the learned policy beats both naive drives by the most.
  const cands = grades.flatMap(g => roughs.map(r => [g, r])).filter(([g, r]) => pick("learned", g, r));
  const gap = ([g, r]) => pick("learned", g, r).success - Math.max(pick("naive", g, r)?.success ?? 0, pick("naive_fast", g, r)?.success ?? 0);
  const [hg, hr] = cands.reduce((b, c) => (gap(c) > gap(b) + 1e-9 || (Math.abs(gap(c) - gap(b)) < 1e-9 && c[0] > b[0])) ? c : b, cands[0]);
  const hero = document.getElementById("hero"); hero.replaceChildren();
  for (const p of ["learned", "naive_fast", "naive"]) {
    const d = h("div", {}, hero); h("div", { class: "value" }, d, pct(pick(p, hg, hr)?.success));
    const l = h("div", { class: "label" }, d); const k = h("span", { class: "key" }, l); k.style.background = `var(${COLORS[p]})`; l.append(NAMES[p]);
  }
  h("div", { class: "note", style: "max-width:300px" }, hero, `Lanes reaching 8 m on unseen terrain at ${hg}° grade and roughness ×${hr}, the cell with the largest margin over the better naive drive. Deterministic actions, seed ${DATA.seed}, ${DATA.lanes} lanes, first episode per lane only.`);

  const kpis = document.getElementById("kpis"); kpis.replaceChildren();
  const solved = p => Math.max(-Infinity, ...grades.filter(g => (pick(p, g, maxR)?.success ?? 0) >= 0.8));
  const fmtG = g => isFinite(g) ? g + "°" : "none";
  const W = rec.learned.wheels;
  const tiles = [
    [`Steepest grade with ≥80% success, ×${maxR}`, `${fmtG(solved("learned"))} / ${fmtG(solved("naive_fast"))} / ${fmtG(solved("naive"))}`, `learned / naive ${L} / naive 4 rad/s`],
    [`Steps with a wheel below ${fmt(W.slow_at, 1)} rad/s`, `${fmt(W.slow_any, 0)}%`, `learned policy, 87.5% of the limit (4 rad/s policy: 17%)`],
    ["Training", `${DATA.updates.toLocaleString()} updates`, `${(DATA.transitions / 1e6).toFixed(0)}M transitions, ${(DATA.hours * 60).toFixed(0)} min`],
    ["Curriculum ends at", `${DATA.run.max_slope - 8}–${DATA.run.max_slope}°`, `roughness up to ×${DATA.run.max_roughness}`],
  ];
  for (const [label, value, sub] of tiles) { const t = h("div", { class: "kpi" }, kpis); h("div", { class: "label" }, t, label); h("div", { class: "value" }, t, value); h("div", { class: "sub" }, t, sub); }

  // Videos and paths for three controllers.
  const vids = document.getElementById("videos"); vids.replaceChildren();
  const keys = ["naive", "naive_fast", "learned"];
  for (const p of keys) {
    const c = h("div", { class: "card video-card" }, vids);
    const t = h("h3", {}, c); const k = h("span", { class: "key" }, t); k.style.background = `var(${COLORS[p]})`; t.append(NAMES[p]);
    h("p", {}, c, `${rec[p].lanes.filter(l => l.success).length} of ${rec[p].lanes.length} recorded lanes reach 8 m at ${rec[p].meta.slope}°, roughness ×${rec[p].meta.roughness}.`);
    h("video", { controls: "", loop: "", muted: "", playsinline: "", preload: "metadata", poster: VIDEOS[p].poster, src: VIDEOS[p].src }, c);
  }
  const vl = DATA.video_lanes;
  document.getElementById("video-lanes").textContent = `The clips show lanes ${vl.join(", ")} of the ${rec.learned.lanes.length} recorded, chosen to show how the naive drives fail. The path plots below include every recorded lane.`;
  const paths = document.getElementById("paths"); paths.replaceChildren();
  for (const p of keys) pathPlot(paths, p);

  document.getElementById("sweep-lede").textContent = `Each point is the fraction of ${DATA.lanes} fresh lanes that reach 8 m, scored once per lane. Training ended on a ${DATA.run.max_slope - 8}–${DATA.run.max_slope}° band. The grey line is the 4 rad/s policy from the previous report, scored on the same lanes.`;
  const sweep = document.getElementById("sweep"); sweep.replaceChildren();
  const sweepTime = document.getElementById("sweep-time"); sweepTime.replaceChildren();
  const sweepKeys = ["learned", "naive_fast", "naive", "learned_4"];
  for (const r of roughs) {
    const ser = sweepKeys.map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
      points: grades.map(g => [g, 100 * (pick(p, g, r)?.success ?? NaN)]).filter(q => isFinite(q[1])) })).filter(s => s.points.length);
    lineChart(sweep, { title: `Success rate, roughness ×${r}`, sub: `${DATA.lanes} unseen lanes per point`, series: ser, xLabel: "grade (°)", yMin: 0, yMax: 100, unit: "%", markers: true, yFmt: v => fmt(v, 0), height: 240, endLabels: false });
    const tser = ["learned", "naive_fast", "naive"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
      points: grades.map(g => [g, pick(p, g, r)?.elapsed_s ?? NaN]).filter(q => isFinite(q[1])) }));
    lineChart(sweepTime, { title: `Mean episode time, roughness ×${r}`, sub: "seconds to success, failure or the 30 s timeout", series: tser, xLabel: "grade (°)", yMin: 0, yMax: 30, unit: " s", markers: true, height: 230, endLabels: false, yFmt: v => fmt(v, 0) });
  }

  // Per-wheel control.
  const WN = rec.naive_fast.wheels, short = ["FL", "ML", "RL", "FR", "MR", "RR"];
  // Ablations: same lanes, learned steering kept. mean_wheels keeps the policy's average wheel speed but removes
  // differences between wheels; steer_only also fixes that speed at the limit.
  const ci = 1.96 * Math.sqrt(0.5 / DATA.lanes);
  const contested = grades.flatMap(g => roughs.map(r => [g, r])).filter(([g, r]) => pick("mean_wheels", g, r) && pick("learned", g, r).success > 0.05 && pick("learned", g, r).success < 0.995);
  const gaps = k => contested.map(([g, r]) => ({ g, r, d: pick("learned", g, r).success - pick(k, g, r).success }));
  const worst = k => gaps(k).reduce((b, c) => c.d > (b?.d ?? -Infinity) ? c : b, null);
  const wm = worst("mean_wheels"), ws0 = worst("steer_only");
  const P = DATA.paired || [];
  const alpha = 0.05 / Math.max(1, P.length);  // Bonferroni over the paired tests shown
  const cellName = x => `${x.grade}° ×${x.rough}`;
  const pts = x => fmt(100 * (x.learned - x.ablation), 1);
  const helps = k => P.filter(x => x.vs === k && x.p < alpha && x.learned > x.ablation);
  const flat = k => P.filter(x => x.vs === k && !(x.p < alpha));
  const hm = helps("mean_wheels"), hl = helps("steer_only");
  const describe = (list, what) => list.map(x => `${what} costs ${pts(x)} points at ${cellName(x)} (${x.learned_only} lanes climb only with the full policy, ${x.ablation_only} only with the ablation, exact McNemar p = ${x.p < 0.001 ? x.p.toFixed(4) : x.p.toFixed(3)})`).join("; ");
  const noEffect = (list, what) => list.length ? ` ${what} makes no measurable difference at ${list.map(cellName).join(" and ")} (p ≥ ${Math.min(...list.map(x => x.p)).toFixed(2)}).` : "";
  const nLanes = P.length ? P[0].lanes : DATA.lanes, nSeeds = P.length ? P[0].seeds.length : 1;
  const answer = (hm.length || hl.length) ? "A little." : "Not measurably.";
  document.getElementById("wheels-lede").textContent =
    `${answer} Unlike the 4 rad/s policy, which held five wheels at the limit, this one keeps a wheel below ${fmt(W.slow_at, 1)} rad/s in ${fmt(W.slow_any, 0)}% of steps. ` +
    `The fastest and slowest wheel differ by ${W.spread.toFixed(2)} rad/s on average, and left minus right tracks the steering. ` +
    `Two ablations keep the learned steering. "Equal wheels" gives all six the policy's own mean speed at every step, which removes only the differences between wheels. "Locked at ${L}" also removes the slowing. ` +
    (hm.length ? `Equal wheels cost ${hm.map(x => `${pts(x)} points at ${cellName(x)}`).join(", ")}. ` : "Equal wheels cost nothing measurable. ") +
    (hl.length ? `Locking at ${L} rad/s costs ${hl.map(x => `${pts(x)} points at ${cellName(x)}`).join(", ")}. ` : "") +
    `Each effect shows up on one terrain and not the other, and wheel commands barely follow each wheel's own slip or load (correlations near 0.1). This is not per-wheel traction control. Most of the gain over the naive drives comes from steering and the higher wheel speed.`;
  if (P.length) {
    const box = document.getElementById("wheel-paired"); box.replaceChildren();
    const fig = h("figure", { class: "card" }, box);
    const cap = h("figcaption", {}, fig, "Paired test on the same lanes");
    h("span", { class: "sub" }, cap, `${nLanes} lanes per cell from ${nSeeds} seeds. Exact McNemar test on lanes that only one controller climbs. Bold rows pass a Bonferroni threshold of p < ${alpha.toFixed(4)} over ${P.length} tests.`);
    const t = h("table", { style: "margin-top:10px" }, fig);
    const hr0 = h("tr", {}, h("thead", {}, t));
    ["terrain", "ablation", "full policy", "ablation", "difference", "only full climbs", "only ablation climbs", "p"].forEach(c => h("th", {}, hr0, c));
    const tb0 = h("tbody", {}, t);
    for (const x of P) {
      const r = h("tr", {}, tb0);
      if (x.p < alpha) r.style.fontWeight = "600";
      [cellName(x), x.vs === "mean_wheels" ? "equal wheels" : `locked at ${L}`, pct(x.learned), pct(x.ablation), `${pts(x)} pts`, x.learned_only, x.ablation_only, x.p < 0.001 ? x.p.toFixed(4) : x.p.toFixed(3)].forEach(c => h("td", {}, r, c));
    }
    h("p", { class: "note", style: "margin:10px 0 0" }, fig, "The 128-lane sweep in the charts cannot resolve differences this small. GPU soil forces are summed with atomic adds, so a rerun can flip a few marginal lanes, and pooling seeds averages that out.");
  }
  const ab = document.getElementById("wheel-ablation"); ab.replaceChildren();
  for (const r of roughs) {
    const ser = ["learned", "mean_wheels", "steer_only", "naive_fast"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
      points: grades.map(g => [g, 100 * (pick(p, g, r)?.success ?? NaN)]).filter(q => isFinite(q[1])) })).filter(x => x.points.length);
    lineChart(ab, { title: `Per-wheel speed ablation, roughness ×${r}`, sub: `success on ${DATA.lanes} unseen lanes; both ablations keep the learned steering`, series: ser, xLabel: "grade (°)", yMin: 0, yMax: 100, unit: "%", markers: true, yFmt: v => fmt(v, 0), height: 240, endLabels: false });
  }
  const tl = DATA.trace_lane;
  document.getElementById("wheel-trace-title").textContent = `Each wheel on lane ${tl}`;
  document.getElementById("wheel-trace-sub").textContent = `Commanded and measured wheel speed for the learned policy, and the command of the ${L} rad/s naive drive, on ${rec.learned.meta.slope}° grade and roughness ×${rec.learned.meta.roughness}. Panels are laid out like the rover seen from above, front at the top. The 80 N·m torque limit lets a heavily loaded wheel lag its command.`;
  const wt = document.getElementById("wheel-trace"); wt.replaceChildren();
  wt.style.gridTemplateColumns = "repeat(auto-fit, minmax(340px, 1fr))";
  for (const row of [0, 1, 2]) for (const side of [0, 1]) {
    const i = row + 3 * side;
    const series = [
      { key: "learned", name: "Learned command", color: COLORS.learned, points: rec.learned.trace.t.map((t, k) => [t, rec.learned.trace.wheel_cmd[i][k]]) },
      { key: "measured", name: "Learned measured", color: "--axis", points: rec.learned.trace.t.map((t, k) => [t, rec.learned.trace.wheel_speed[i][k]]) },
      { key: "naive_fast", name: `Naive ${L} command`, color: COLORS.naive_fast, points: rec.naive_fast.trace.t.map((t, k) => [t, rec.naive_fast.trace.wheel_cmd[i][k]]) },
    ];
    lineChart(wt, { title: W.names[i][0].toUpperCase() + W.names[i].slice(1), series, xLabel: "time (s)", yMin: 0, yMax: L * 1.05, unit: " rad/s", yFmt: v => fmt(v, 1), xFmt: v => fmt(v, 0), height: 170, endLabels: false, legend: i === 0, compact: true });
  }
  const ws = document.getElementById("wheel-stats"); ws.replaceChildren();
  const binLabels = W.hist_edges.slice(0, -1).map((e, k) => `${fmt(e, 1)}–${fmt(W.hist_edges[k + 1], 1)}`);
  const tot = W.hist.reduce((a, b) => a + b, 0), totN = WN.hist.reduce((a, b) => a + b, 0);
  barChart(ws, { title: "Distribution of wheel speed commands", sub: `all six wheels, all ${rec.learned.lanes.length} recorded lanes, after the ${W.settle_s} s spin-up (rad/s)`, keys: ["learned", "naive_fast"],
    names: [NAMES.learned, NAMES.naive_fast], colors: [COLORS.learned, COLORS.naive_fast], yMax: 100,
    groups: binLabels.map((lab, k) => ({ label: k % 2 ? "" : lab.split("–")[0], values: [100 * W.hist[k] / tot, 100 * WN.hist[k] / totN] })) });
  barChart(ws, { title: `Share of time below ${fmt(W.slow_at, 1)} rad/s`, sub: `per wheel, all ${rec.learned.lanes.length} recorded lanes`, keys: ["learned", "naive_fast"],
    names: [NAMES.learned, NAMES.naive_fast], colors: [COLORS.learned, COLORS.naive_fast], yMax: Math.max(25, Math.ceil(Math.max(...W.slow, ...WN.slow) / 5) * 5),
    groups: short.map((n, i) => ({ label: n, values: [W.slow[i], WN.slow[i]] })) });
  const fig = h("figure", { class: "card", style: "grid-column: 1 / -1" }, ws);
  const cap = h("figcaption", {}, fig, "Per-wheel averages");
  h("span", { class: "sub" }, cap, "Command and measured speed in rad/s, normal load in N, load-weighted scrub speed in m/s, and the share of steps where the motor lags its command by more than 0.2 rad/s (torque-limited)");
  const tbl = h("table", { style: "margin-top:10px" }, fig);
  const hr2 = h("tr", {}, h("thead", {}, tbl));
  ["wheel", "command", "speed", "load", "slip", "torque-limited", `naive ${L} speed`, `naive ${L} limited`].forEach(c => h("th", {}, hr2, c));
  const tb = h("tbody", {}, tbl);
  W.names.forEach((n, i) => {
    const r = h("tr", {}, tb);
    [n, W.cmd[i].toFixed(2), W.speed[i].toFixed(2), fmt(W.load[i], 0), W.slip[i].toFixed(2), fmt(W.limited[i], 0) + "%", WN.speed[i].toFixed(2), fmt(WN.limited[i], 0) + "%"].forEach(c => h("td", {}, r, c));
  });

  const causes = document.getElementById("causes"); causes.replaceChildren();
  for (const [cause, label] of [["lane", "Left the lane"], ["stall", "Stalled"]]) {
    barChart(causes, { title: `${label}, roughness ×${maxR}`, sub: `share of ${DATA.lanes} unseen lanes per grade`,
      keys: ["learned", "naive_fast", "naive"], names: [NAMES.learned, NAMES.naive_fast, NAMES.naive], colors: [COLORS.learned, COLORS.naive_fast, COLORS.naive],
      groups: grades.map(g => ({ label: g + "°", values: ["learned", "naive_fast", "naive"].map(p => 100 * (pick(p, g, maxR)?.["fail_" + cause] ?? 0)) })) });
  }

  // Comparison with the 4 rad/s policy on cells both swept.
  const shared = grades.flatMap(g => roughs.map(r => [g, r])).filter(([g, r]) => pick("learned_4", g, r));
  const cmp = document.getElementById("compare"); cmp.replaceChildren();
  const better = shared.filter(([g, r]) => pick("learned", g, r).success - pick("learned_4", g, r).success > ci).map(([g, r]) => `${g}° ×${r}`);
  const worse = shared.filter(([g, r]) => pick("learned_4", g, r).success - pick("learned", g, r).success > ci).map(([g, r]) => `${g}° ×${r}`);
  document.getElementById("compare-lede").textContent = `On the ${shared.length} grade and roughness cells both reports scored, the ${L} rad/s policy is clearly better on ${better.length ? better.join(", ") : "none"} and clearly worse on ${worse.length ? worse.join(", ") : "none"}. Gaps under ${fmt(100 * ci, 0)} points count as noise. Climbs are faster because the wheels turn faster.`;
  for (const [metric, title, unit, yMax, scale] of [["success", "Success rate", "%", 100, 100], ["elapsed_s", "Mean episode time", " s", 30, 1]]) {
    for (const r of roughs) {
      const ser = ["learned", "learned_4"].map(p => ({ key: p, name: NAMES[p], color: COLORS[p],
        points: grades.map(g => [g, scale * (pick(p, g, r)?.[metric] ?? NaN)]).filter(q => isFinite(q[1])) }));
      if (metric === "success") lineChart(cmp, { title: `${title}, roughness ×${r}`, sub: "both learned policies on the same unseen lanes", series: ser, xLabel: "grade (°)", yMin: 0, yMax, unit, markers: true, height: 220, endLabels: false, yFmt: v => fmt(v, 0) });
    }
  }
  const tableFig = h("figure", { class: "card", style: "grid-column: 1 / -1" }, cmp);
  h("figcaption", {}, tableFig, "All cells, both reports");
  const t2 = h("table", { style: "margin-top:8px" }, tableFig);
  const th2 = h("tr", {}, h("thead", {}, t2));
  ["grade", "roughness", `learned ${L}`, "learned 4", `naive ${L}`, "naive 4", `time learned ${L}`, "time learned 4"].forEach(c => h("th", {}, th2, c));
  const tb2 = h("tbody", {}, t2);
  for (const r of roughs) for (const g of grades) {
    const row = h("tr", {}, tb2);
    [g + "°", "×" + r, pct(pick("learned", g, r)?.success), pct(pick("learned_4", g, r)?.success), pct(pick("naive_fast", g, r)?.success), pct(pick("naive", g, r)?.success),
     (pick("learned", g, r)?.elapsed_s ?? NaN).toFixed(1) + " s", pick("learned_4", g, r) ? pick("learned_4", g, r).elapsed_s.toFixed(1) + " s" : "–"].forEach(c => h("td", {}, row, c));
  }

  const tr = document.getElementById("training"); tr.replaceChildren();
  const T = DATA.training;
  const one = (k, name) => [{ key: k, name, color: "--series-1", points: T[k] }];
  lineChart(tr, { title: "Training success", sub: "finished training episodes reaching 8 m", series: one("success", "success"), xLabel: "PPO update", yMin: 0, yMax: 100, unit: "%", yFmt: v => fmt(v, 0) });
  lineChart(tr, { title: "Curriculum grade", sub: "mean grade of finished training lanes", series: one("grade", "grade"), xLabel: "PPO update", yMin: 0, unit: "°" });
  lineChart(tr, { title: "Mean episode reward", series: one("reward", "reward"), xLabel: "PPO update", unit: "" });
  lineChart(tr, { title: "Time to finish", sub: "seconds per finished training episode", series: one("time", "time"), xLabel: "PPO update", yMin: 0, unit: " s" });
  lineChart(tr, { title: "Load-weighted slip", sub: "mean scrub speed per episode", series: one("slip", "slip"), xLabel: "PPO update", yMin: 0, unit: " m/s", yFmt: v => fmt(v, 2) });
  lineChart(tr, { title: "Lane exits during training", sub: "share of finished training episodes", series: one("lane", "lane exits"), xLabel: "PPO update", yMin: 0, unit: "%", yFmt: v => fmt(v, 0) });
  lineChart(tr, { title: "Policy action std", sub: "mean across 7 actions, clamped at 0.6", series: one("std", "std"), xLabel: "PPO update", yMin: 0, unit: "", yFmt: v => fmt(v, 2) });
  lineChart(tr, { title: "Value loss", series: one("value_loss", "value loss"), xLabel: "PPO update", yMin: 0, unit: "" });

  const R = DATA.run, vlj = DATA.video_lanes.join(" "), out = DATA.out_dir;
  document.getElementById("repro").textContent = [
    "source .build-rl/bin/activate",
    `python -m lunar_rl.train --num-envs ${R.num_envs} --iterations ${R.iterations} --max-wheel-speed ${L} --start-speed ${R.start_speed} \\`,
    `    --saturation-cost ${R.saturation_cost} --max-slope ${R.max_slope} --max-roughness ${R.max_roughness} --curriculum-steps ${R.curriculum_steps} --run-dir ${R.run_dir}`,
    `cp ${R.run_dir}/model_${DATA.updates - 1}.pt ${DATA.checkpoint}; cp ${R.run_dir}/arguments.json ${out}/arguments.json`,
    `python -m lunar_rl.sweep --checkpoint ${DATA.checkpoint} --lanes ${DATA.lanes} --policies naive naive_fast learned steer_only \\`,
    `    --naive-fast ${L} --lock-speed ${L} --output ${out}/sweep.json`,
    `python -m lunar_rl.sweep --checkpoint ${DATA.checkpoint} --lanes ${DATA.lanes} --policies mean_wheels --output /tmp/mean_wheels.json  # merged into sweep.json`,
    `python -m lunar_rl.paired --checkpoint ${DATA.checkpoint} --cells ${P.map(x => x.grade + ":" + x.rough).filter((v, i, a) => a.indexOf(v) === i).join(" ")} --output ${out}/paired.json`,
    `python -m lunar_rl.record --speed 4 --slope ${rec.naive.meta.slope} --roughness ${rec.naive.meta.roughness} --num-envs ${rec.naive.meta.lanes} --output ${out}/naive.npz`,
    `python -m lunar_rl.record --speed ${L} --max-wheel-speed ${L} --slope ${rec.naive.meta.slope} --roughness ${rec.naive.meta.roughness} --num-envs ${rec.naive.meta.lanes} --output ${out}/naive_fast.npz`,
    `python -m lunar_rl.record --checkpoint ${DATA.checkpoint} --slope ${rec.learned.meta.slope} --roughness ${rec.learned.meta.roughness} --num-envs ${rec.learned.meta.lanes} --output ${out}/learned.npz`,
    `for p in naive naive_fast learned; do MUJOCO_GL=egl python -m lunar_rl.render ${out}/$p.npz --lanes ${vlj} --output ${out}/$p.mp4 --poster ${out}/$p.png; done`,
    `python -m lunar_rl.report --layout fast --run ${R.run_dir} --checkpoint ${DATA.checkpoint} --sweep ${out}/sweep.json \\`,
    `    --previous-sweep lunar_rl/report/sweep.json --paired ${out}/paired.json --naive-video ${out}/naive.mp4 --fast-naive-video ${out}/naive_fast.mp4 \\`,
    `    --learned-video ${out}/learned.mp4 --naive-recording ${out}/naive.npz --fast-naive-recording ${out}/naive_fast.npz \\`,
    `    --learned-recording ${out}/learned.npz --video-lanes ${vlj} --trace-lane ${DATA.trace_lane} --output ${out}/index.html`,
  ].join("\n");
}

"""

TAIL_FAST = TAIL.replace("""document.getElementById("sync").addEventListener("click", () => {""",
                          """document.getElementById("sync").addEventListener("click", () => {""")
FAST_TEMPLATE = (HEAD + BODY_FAST + MIDDLE.replace("<script>\nconst DATA = __DATA__;",
                 "<script>\nconst DATA = __DATA__;\nconst VIDEOS = __VIDEOS__;") + RENDER_FAST + TAIL_FAST)


if __name__ == "__main__":
    main()
