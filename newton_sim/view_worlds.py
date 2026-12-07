"""Watch many PROMISE rovers drive on rigid ground, batched as independent worlds in one model.

This is the ``benchmark_parallel.py`` "worlds" setup with a viewer attached: no
regolith and no sensors. Every rover drives forward at 0.10 m/s under lunar
gravity. All worlds share the origin in the physics, and the viewer spreads
them out on a grid with ``set_world_offsets``.

Examples:
    uv run view_worlds.py                         # 512 rovers, interactive OpenGL viewer
    uv run view_worlds.py --worlds 64 --spacing 4
"""

from __future__ import annotations

import time

import numpy as np
import warp as wp

import newton
import newton.examples
from bench_scenes import FRAME_DT, RigidScene


class Example:
    def __init__(self, viewer, args):
        self.viewer = viewer
        self.args = args
        self.scene = RigidScene(worlds=args.worlds, graph=not args.no_graph)
        self.model = self.scene.model
        self.sim_time = 0.0
        self.frames = 0
        self._report_wall = None

        self.viewer.set_model(self.model)
        # Space rovers apart in the view only; the physics keeps every world at the origin.
        # The viewer centers the grid on the origin, so aim the camera at that center.
        self.viewer.set_world_offsets((args.spacing, args.spacing, 0.0))
        side = max(np.sqrt(args.worlds) * args.spacing, 4.0)
        self.viewer.set_camera(wp.vec3(-0.9 * side, -0.9 * side, 0.7 * side), pitch=-30.0, yaw=45.0)

    def step(self):
        self.scene.step()
        self.sim_time += FRAME_DT
        self.frames += 1
        if self.frames % 100 == 0:
            now = time.perf_counter()
            # Rolling over the last 100 frames, so first-frame setup (shader and mesh upload) is excluded.
            rtf = "" if self._report_wall is None else f"  RTF incl. rendering={100 * FRAME_DT / (now - self._report_wall):.2f}"
            self._report_wall = now
            x = self.scene.base_x()
            print(
                f"t={self.sim_time:6.2f} s  {self.args.worlds} rovers  base x mean={x.mean():.3f} m (spread {np.ptp(x):.2e}){rtf}",
                flush=True,
            )

    def render(self):
        self.viewer.begin_frame(self.sim_time)
        self.viewer.log_state(self.scene.state)
        self.viewer.end_frame()

    def test_final(self):
        x = self.scene.base_x()
        assert np.isfinite(self.scene.state.body_q.numpy()).all(), "non-finite rover state"
        assert x.min() > 0.05 * self.sim_time, f"rovers did not drive forward (min x {x.min():.3f} m)"

    @staticmethod
    def create_parser():
        parser = newton.examples.create_parser()
        parser.add_argument("--worlds", type=int, default=512, help="Number of independent rovers.")
        parser.add_argument("--spacing", type=float, default=3.5, help="Grid spacing between rovers in the view [m].")
        parser.add_argument("--no-graph", action="store_true", help="Step without CUDA-graph capture (slower).")
        return parser


def main():
    parser = Example.create_parser()
    viewer, args = newton.examples.init(parser)
    newton.examples.run(Example(viewer, args), args)


if __name__ == "__main__":
    main()
