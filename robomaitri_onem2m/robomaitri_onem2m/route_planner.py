"""Path-length estimates on the saved occupancy map (no ROS needed).

The cooperation logic must compare "how far is robot X from rack B" using real
travel distance, not straight-line distance: in aisles, a rack one shelf away
can be 10 m away by path. Nav2 can plan paths too, but calling it is
asynchronous and per-robot; this small A* on a coarse copy of the same map is
synchronous, cheap (a few ms), and identical for every robot.
"""
import heapq
import math
import os

import numpy as np
import yaml


def _read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    # Parse header: magic, width, height, maxval (comments allowed)
    tokens, idx = [], 0
    while len(tokens) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            while data[idx:idx + 1] not in (b'\n', b''):
                idx += 1
            continue
        start = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        tokens.append(data[start:idx])
    idx += 1  # single whitespace after maxval
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic != b'P5' or maxval > 255:
        raise ValueError(f'{path}: only 8-bit binary PGM (P5) is supported')
    return np.frombuffer(data, dtype=np.uint8, count=w * h, offset=idx).reshape(h, w)


class RoutePlanner:
    def __init__(self, map_yaml, robot_radius=0.3, cell=0.1):
        with open(map_yaml) as f:
            meta = yaml.safe_load(f)
        img_path = meta['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(map_yaml), img_path)
        img = _read_pgm(img_path).astype(np.float32)
        if meta.get('negate', 0):
            img = 255.0 - img
        occ_prob = (255.0 - img) / 255.0
        # Only clearly free pixels are drivable. Unknown (205 -> p=0.196) must count as blocked,
        # so use a stricter threshold than map_server's free_thresh.
        free_fine = occ_prob < min(float(meta.get('free_thresh', 0.25)), 0.15)

        self.res_fine = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.h_fine = free_fine.shape[0]

        # Coarse grid: a coarse cell is free only if every fine cell inside is free
        k = max(1, int(round(cell / self.res_fine)))
        self.k = k
        self.cell = k * self.res_fine
        H = free_fine.shape[0] // k * k
        W = free_fine.shape[1] // k * k
        # rows of the image go top->bottom; keep that, convert in world<->cell
        blocks = free_fine[free_fine.shape[0] - H:, :W]  # keep bottom-aligned with origin
        free = blocks.reshape(H // k, k, W // k, k).all(axis=(1, 3))

        # Inflate obstacles by the robot radius
        r = int(math.ceil(robot_radius / self.cell))
        blocked = ~free
        infl = blocked.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy > r * r:
                    continue
                infl |= np.roll(np.roll(blocked, dy, axis=0), dx, axis=1)
        self.free = ~infl
        self.rows, self.cols = self.free.shape
        self._cache = {}

    # --- coordinate conversion (row 0 = top of image) ---
    def to_cell(self, x, y):
        col = int((x - self.ox) / self.cell)
        row_from_bottom = int((y - self.oy) / self.cell)
        return self.rows - 1 - row_from_bottom, col

    def to_world(self, rc):
        r, c = rc
        return (self.ox + (c + 0.5) * self.cell,
                self.oy + (self.rows - 1 - r + 0.5) * self.cell)

    def _nearest_free(self, rc, max_r=10):
        r0, c0 = rc
        if 0 <= r0 < self.rows and 0 <= c0 < self.cols and self.free[r0, c0]:
            return rc
        best = None
        for rad in range(1, max_r + 1):
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    r, c = r0 + dr, c0 + dc
                    if 0 <= r < self.rows and 0 <= c < self.cols and self.free[r, c]:
                        d = dr * dr + dc * dc
                        if best is None or d < best[0]:
                            best = (d, (r, c))
            if best:
                return best[1]
        return None

    def is_free(self, x, y):
        r, c = self.to_cell(x, y)
        return 0 <= r < self.rows and 0 <= c < self.cols and bool(self.free[r, c])

    def path_length(self, a, b):
        """Shortest drivable distance in metres between (x, y) points; inf if unreachable."""
        s = self._nearest_free(self.to_cell(*a))
        g = self._nearest_free(self.to_cell(*b))
        if s is None or g is None:
            return math.inf
        key = (s, g) if s <= g else (g, s)
        if key in self._cache:
            return self._cache[key]
        d = self._astar(s, g) * self.cell
        self._cache[key] = d
        return d

    def _astar(self, s, g):
        if s == g:
            return 0.0
        SQ2 = math.sqrt(2)
        moves = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1),
                 (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2)]

        def h(n):
            dr, dc = abs(n[0] - g[0]), abs(n[1] - g[1])
            return (dr + dc) + (SQ2 - 2) * min(dr, dc)

        dist = {s: 0.0}
        openq = [(h(s), 0.0, s)]
        free = self.free
        while openq:
            _, d, n = heapq.heappop(openq)
            if n == g:
                return d
            if d > dist.get(n, math.inf):
                continue
            for dr, dc, w in moves:
                r, c = n[0] + dr, n[1] + dc
                if not (0 <= r < self.rows and 0 <= c < self.cols) or not free[r, c]:
                    continue
                if dr and dc and not (free[n[0] + dr, n[1]] and free[n[0], n[1] + dc]):
                    continue  # no corner cutting
                nd = d + w
                if nd < dist.get((r, c), math.inf):
                    dist[(r, c)] = nd
                    heapq.heappush(openq, (nd + h((r, c)), nd, (r, c)))
        return math.inf

    def route_length(self, start, points):
        """Length of start -> points[0] -> points[1] -> ..."""
        total, cur = 0.0, start
        for p in points:
            total += self.path_length(cur, p)
            cur = p
        return total
