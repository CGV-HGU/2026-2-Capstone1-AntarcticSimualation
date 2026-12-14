"""Pure-Python invariants for the production floating-origin coordinate model."""
from __future__ import annotations

import math
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from global_local_frame import GlobalLocalFrame


class GlobalLocalFrameTests(unittest.TestCase):
    def make_frame(self) -> GlobalLocalFrame:
        # x0015_y0005 lower-left corner in a map whose first tile is x0001_y0001.
        return GlobalLocalFrame(1, 1, 1000.0, 14000.0, 4000.0)

    def assert_xy_close(self, first, second) -> None:
        self.assertTrue(all(math.isclose(a, b, rel_tol=0.0, abs_tol=1e-12) for a, b in zip(first, second)))

    def test_named_tile_round_trip(self) -> None:
        frame = self.make_frame()
        global_xy = frame.tile_to_global(15, 5, 400.3, 204.6)
        self.assert_xy_close(global_xy, (14400.3, 4204.6))
        tile_x, tile_y, intra_x, intra_y = frame.global_to_tile(*global_xy)
        self.assertEqual((tile_x, tile_y), (15, 5))
        self.assert_xy_close((intra_x, intra_y), (400.3, 204.6))

    def test_start_tile_is_local_frame(self) -> None:
        frame = self.make_frame()
        self.assert_xy_close(frame.tile_local_origin(15, 5), (0.0, 0.0))
        self.assert_xy_close(frame.global_to_local(14400.3, 4204.6), (400.3, 204.6))
        self.assert_xy_close(frame.tile_local_origin(16, 5), (1000.0, 0.0))

    def test_positive_boundary_belongs_to_next_tile(self) -> None:
        frame = self.make_frame()
        tile_x, tile_y, intra_x, intra_y = frame.global_to_tile(15000.0, 4000.0)
        self.assertEqual((tile_x, tile_y), (16, 5))
        self.assert_xy_close((intra_x, intra_y), (0.0, 0.0))

    def test_rebase_preserves_global_position_exactly(self) -> None:
        frame = self.make_frame()
        local_before = (800.0, -800.0)
        global_before = frame.local_to_global(*local_before)
        delta = frame.rebase_delta_for_local(*local_before)
        self.assertEqual(delta, (500.0, -500.0))
        frame.commit_rebase(*delta)
        local_after = (local_before[0] - delta[0], local_before[1] - delta[1])
        self.assert_xy_close(frame.local_to_global(*local_after), global_before)


if __name__ == "__main__":
    unittest.main()
