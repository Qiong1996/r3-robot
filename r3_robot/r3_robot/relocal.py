"""Do tim vi tri xe tren ban do da luu (khong can ROS, de chay thu duoc).

Y tuong: xe quay 1 vong, gom cac diem quet (trong khung odom). Thu moi vi tri trong o trong
cua ban do x moi goc, cham diem xem cac diem quet roi trung tuong/vat cu bao nhieu.
"""
import math

import numpy as np

try:
    import cv2
except ImportError:  # cv2 co tren Pi (cv_bridge); may thu khong co thi dung cach cham
    cv2 = None


class RefMap:
    def __init__(self, data, width, height, res, ox, oy, sigma=0.08, robot_radius=0.12):
        g = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.g, self.w, self.h, self.res, self.ox, self.oy = g, width, height, res, ox, oy
        occ = g >= 65
        if cv2 is not None:
            dist = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * res
        else:
            dist = slow_distance(occ) * res
        self.dist = dist
        # bang diem: 1 khi diem quet nam dung tren vat can, giam dan theo khoang cach
        score = np.exp(-(dist ** 2) / (2 * sigma ** 2))
        # diem quet roi vao vung DA BIET la trong (xa vat can) = mau thuan -> tru diem
        score[(g >= 0) & (g < 25) & (dist > 0.25)] = -0.5
        self.score = score.astype(np.float32)
        self.score_pad = np.pad(self.score, 1)          # o ngoai ban do = 0
        free = (g >= 0) & (g < 25) & (dist >= robot_radius)
        self.free = free

    @classmethod
    def from_npz(cls, path):
        z = np.load(path)
        return cls(z['data'], int(z['width']), int(z['height']), float(z['res']), float(z['ox']), float(z['oy']))

    def score_points(self, pts):
        """pts: (N,2) toa do ban do (m) -> diem trung binh 0..1"""
        if len(pts) == 0:
            return 0.0
        ix = np.floor((pts[:, 0] - self.ox) / self.res).astype(np.int64) + 1
        iy = np.floor((pts[:, 1] - self.oy) / self.res).astype(np.int64) + 1
        ix = np.clip(ix, 0, self.w + 1)
        iy = np.clip(iy, 0, self.h + 1)
        return float(self.score_pad[iy, ix].mean())

    def _scores(self, cand, q):
        """cand (M,2) chi so o (float), q (N,2) do lech o -> diem (M,)"""
        ix = np.floor(cand[:, None, 0] + q[None, :, 0]).astype(np.int64) + 1
        iy = np.floor(cand[:, None, 1] + q[None, :, 1]).astype(np.int64) + 1
        np.clip(ix, 0, self.w + 1, out=ix)
        np.clip(iy, 0, self.h + 1, out=iy)
        return self.score_pad[iy, ix].mean(axis=1)

    def search(self, pts_odom, robot_odom, step=0.10, ang_step_deg=5, max_pts=200, rng=None):
        """Tim (x, y, yaw_offset) sao cho map_pt = R(yaw_offset)(p - robot_odom) + (x, y).

        Tra ve dict: best (x, y, th, score), second (diem tot nhat cach best > 0.5 m), n_pts.
        """
        rng = rng or np.random.default_rng(0)
        P = np.asarray(pts_odom, dtype=np.float64) - np.asarray(robot_odom[:2])
        if len(P) > max_pts:
            P = P[rng.choice(len(P), max_pts, replace=False)]
        stride = max(1, int(round(step / self.res)))
        ys, xs = np.nonzero(self.free[::stride, ::stride])
        cand = np.stack([xs * stride + 0.5, ys * stride + 0.5], axis=1).astype(np.float64)
        if len(cand) == 0 or len(P) < 10:
            return None
        results = []          # (score, cx_cell, cy_cell, th)
        chunk = max(1, 400000 // len(P))
        for th in np.deg2rad(np.arange(0, 360, ang_step_deg)):
            c, s = math.cos(th), math.sin(th)
            q = np.stack([c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]], axis=1) / self.res
            sc = np.concatenate([self._scores(cand[i:i + chunk], q) for i in range(0, len(cand), chunk)])
            top = np.argpartition(-sc, min(5, len(sc) - 1))[:5]
            for i in top:
                results.append((float(sc[i]), cand[i, 0], cand[i, 1], th))
        results.sort(key=lambda r: -r[0])
        best = results[0]
        # tinh chinh quanh diem tot nhat
        bs, bx, by, bth = best
        for dth in np.deg2rad(np.arange(-6, 6.1, 1.0)):
            th = bth + dth
            c, s = math.cos(th), math.sin(th)
            q = np.stack([c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]], axis=1) / self.res
            g = np.arange(-stride, stride + 0.01, 0.5)
            gx, gy = np.meshgrid(bx + g, by + g)
            cc = np.stack([gx.ravel(), gy.ravel()], axis=1)
            sc = self._scores(cc, q)
            i = int(np.argmax(sc))
            if sc[i] > bs:
                bs, bx2, by2, bth2 = float(sc[i]), cc[i, 0], cc[i, 1], th
                best = (bs, bx2, by2, bth2)
        bs, bx, by, bth = best
        second = 0.0
        for r in results[1:]:
            if math.hypot(r[1] - bx, r[2] - by) * self.res > 0.5:
                second = r[0]
                break
        to_m = lambda cx, cy: (self.ox + cx * self.res, self.oy + cy * self.res)  # noqa: E731
        x, y = to_m(bx, by)
        return {'x': x, 'y': y, 'th': math.atan2(math.sin(bth), math.cos(bth)),
                'score': bs, 'second': second, 'n_pts': len(P)}


def slow_distance(occ):
    """Khoang cach (o) toi vat can gan nhat, khong can OpenCV (cham, chi dung khi thu)."""
    from collections import deque
    h, w = occ.shape
    d = np.full((h, w), np.inf)
    q = deque()
    for y, x in zip(*np.nonzero(occ)):
        d[y, x] = 0
        q.append((y, x))
    while q:
        y, x = q.popleft()
        for dy, dx, c in ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                          (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)):
            yy, xx = y + dy, x + dx
            if 0 <= yy < h and 0 <= xx < w and d[y, x] + c < d[yy, xx]:
                d[yy, xx] = d[y, x] + c
                q.append((yy, xx))
    d[np.isinf(d)] = 1e3
    return d.astype(np.float32)
