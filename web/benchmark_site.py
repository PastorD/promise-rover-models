"""Measure the live MuJoCo UI and both camera renders at fixed simulation times."""
import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import shutil
from statistics import median
from threading import Thread

from playwright.sync_api import sync_playwright


class QuietHandler(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


# Control only the app's animation clock. Keep requestAnimationFrame available
# for Chromium and Three.js. This works on a baseline build with no test hooks.
CLOCK = """() => {
  const request = window.requestAnimationFrame.bind(window);
  window.requestAnimationFrame = callback => {
    if (callback.name !== 'frame') return request(callback);
    window.drawFrame = callback;
    return 0;
  };
}"""

REPLAY = """async ({frames, course, lidar, cpu}) => {
  const $ = id => document.getElementById(id);
  const {step} = await import(document.querySelector('script[type=module]').src);
  const canvas = $('scene'), gl = canvas.getContext('webgl2');
  if (Boolean(gl) === cpu || !$('camera-on').checked) throw Error('Wrong renderer or missing camera');
  if (course === 'loose') $('soil').value = 'loose';
  $('lidar').checked = lidar;
  $('restart').click();
  const pixel = new Uint8Array(4);
  function paint() {
    // At timestamp zero no wall time is added to the scripted physics steps.
    window.drawFrame(0);
    if (!$('loading').hidden) throw Error($('loading').textContent);
    // Include completion of GPU work, not just command submission.
    if (gl) gl.readPixels(0,0,1,1,gl.RGBA,gl.UNSIGNED_BYTE,pixel);
    else canvas.getContext('2d').getImageData(0,0,1,1);
  }
  paint();
  $('run').click();
  step(1);
  paint();
  const timings = [];
  for (let i=0; i<frames; i++) {
    const t0 = performance.now();
    step(.1);
    const t1 = performance.now();
    paint();
    const t2 = performance.now();
    timings.push([t1-t0, t2-t1, t2-t0]);
  }
  $('run').click();
  const hash = async canvas => {
    const bytes = new TextEncoder().encode(canvas.toDataURL());
    const digest = new Uint8Array(await crypto.subtle.digest('SHA-256',bytes));
    return Array.from(digest.slice(0,8),n=>n.toString(16).padStart(2,'0')).join('');
  };
  const images = await Promise.all([hash(canvas),hash($('camera-image'))]);
  const state = ['clock','position','roll','soil-stats','returns'].map(id=>$(id).textContent);
  return {timings, images, state};
}"""


def measure(browser, folder, course, args):
    handler = partial(QuietHandler, directory=folder)
    with ThreadingHTTPServer(('127.0.0.1', 0), handler) as server:
        Thread(target=server.serve_forever, daemon=True).start()
        page = browser.new_page(viewport={'width': 1024, 'height': 720})
        try:
            page.add_init_script('(' + CLOCK + ')()')
            world = 'playground' if course == 'loose' else course
            page.goto(f'http://127.0.0.1:{server.server_port}/?view=mujoco&course={world}')
            page.wait_for_function("() => !!window.drawFrame", polling=100, timeout=90000)
            return page.evaluate(REPLAY, dict(frames=args.frames, course=course,
                                              lidar=args.lidar, cpu=args.renderer == 'canvas'))
        finally:
            page.close()
            server.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path)
    parser.add_argument('--renderer', choices=['canvas', 'webgl', 'swiftshader'], default='webgl')
    parser.add_argument('--frames', type=int, default=8)
    parser.add_argument('--runs', type=int, default=3)
    parser.add_argument('--lidar', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('courses', nargs='*', default=['moon', 'loose'])
    args = parser.parse_args()
    if min(args.runs, args.frames) < 1:
        parser.error('Use positive frame and run counts')
    flags = {'canvas': ['--disable-webgl'], 'webgl': [],
             'swiftshader': ['--enable-unsafe-swiftshader', '--use-angle=swiftshader']}
    folders = [Path('.build-pages')]
    if args.baseline:
        folders.insert(0, args.baseline)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path=os.getenv('CHROME') or shutil.which('google-chrome'),
                                     args=flags[args.renderer])
        print(browser.version, args.renderer, 'lidar', args.lidar, 'median ms per 100 ms of motion')
        for course in args.courses:
            if course not in ('moon', 'loose', 'playground', 'ramp', 'bridge'):
                parser.error('Unknown course '+course)
            samples = {folder: [] for folder in folders}
            reference = None
            for run in range(args.runs):
                for folder in folders[::-1] if run % 2 else folders:
                    result = measure(browser, folder, course, args)
                    timings = result.pop('timings')
                    if reference is None:
                        reference = result
                    assert result == reference, (course, folder, reference, result)
                    samples[folder].append([median(column) for column in zip(*timings)])
            for folder, rows in samples.items():
                step, draw, total = map(median, zip(*rows))
                print(f'{course} {folder} step {step:.1f} | draw {draw:.1f} | total {total:.1f}',
                      *reference['images'], flush=True)
        browser.close()


if __name__ == '__main__':
    main()
