from typing import List, Tuple, Optional
import numpy as np


def get_bbox_center(bbox: Tuple[int,int,int,int]) -> Tuple[float,float]:
    x,y,w,h = bbox
    return (x + 0.5*w, y + 0.5*h)

def match_bboxes_y_axis(left: List[dict], right: List[dict], 
                        max_dy: int = 45) -> List[Tuple[dict, dict]]:
    """
    Match left and right bounding boxes by minimizing |yL - yR|.
    Returns a list of (L,R) pairs sorted by increasing 'cost'.
    Compatible with the keyword-less version: the node can pass max_dy as a 3rd argument.
    """
    if not left or not right:
        return []

    # Prepare mutable lists of candidates
    R = right.copy()
    pairs = []
    for L in sorted(left, key=lambda d: d.get("score", 0.0), reverse=True):
        xcL, ycL = get_bbox_center(L["bbox"])
        # Select the closest R in y
        best, best_cost = None, 1e9
        best_idx = -1
        for i, RR in enumerate(R):
            xcR, ycR = get_bbox_center(RR["bbox"])
            dy = abs(ycL - ycR)
            if dy < best_cost:
                best_cost, best, best_idx = dy, RR, i
        if best is None:
            continue
        if best_cost <= max_dy:
            pairs.append((L, best))

            R.pop(best_idx)

    # Sort by increasing cost (dy) for consistency
    pairs.sort(key=lambda lr: abs(get_bbox_center(lr[0]["bbox"])[1] - get_bbox_center(lr[1]["bbox"])[1]))
    return pairs

def triangulate(bbox_left: Tuple[int,int,int,int], bbox_right: Tuple[int,int,int,int], fx: float, 
                baseline_mm: float, cx: float, cy: float) -> Optional[Tuple[float, float, float]]:
    """
    Triangulation from bbox centers, output frame: 'stereo_center_optical_frame'
    Assumptions: rectified images, fy ~ fx.
    d = uL - uR (the sign depends on which camera is on the left, but we use |d|).
    """
    uL, vL = get_bbox_center(bbox_left)
    uR, vR = get_bbox_center(bbox_right)

    d = (uL - uR)
    ad = abs(d)
    if ad < 0.5:   # too small, unstable / mismatch
        return None

    Z_mm = (fx * baseline_mm) / ad
    u_bar = 0.5 * (uL + uR)
    v_bar = 0.5 * (vL + vR)
    X_mm = (u_bar - cx) * Z_mm / fx
    Y_mm = (v_bar - cy) * Z_mm / fx
    return (float(X_mm), float(Y_mm), float(Z_mm))


class TargetFilter:
    def __init__(self, n=10, std_thresh=0.02):
        """
        Filter for unstable targets.
        Accumulates N samples (X, Z), computes mean and standard deviation
        of the distance. If std < threshold, accepts the batch and returns
        (mean_x, mean_z). Otherwise, discards and waits for a new batch.
        """
        self.n = n
        self.std_thresh = std_thresh
        self._batch = []
        self.batch_ready = False

    def add_sample(self, x, z):
        """
        Adds a new sample (x, z).
        Returns:
            None if there are not enough samples yet
            (mean_x, mean_z, std_r, accepted) otherwise
        """
        self._batch.append((x, z))

        if len(self._batch) < self.n:
            return None  # wait for more samples

        # Compute mean and standard deviation of the distance
        xs = np.array([p[0] for p in self._batch], dtype=float)
        zs = np.array([p[1] for p in self._batch], dtype=float)
        rs = np.sqrt(xs**2 + zs**2)

        std_r = float(np.std(rs))
        mean_x = float(np.mean(xs))
        mean_z = float(np.mean(zs))
        
        # Discard unstable batch
        if std_r >= self.std_thresh:
            self._batch.clear()
            return mean_x, mean_z, std_r, False

        # Batch accepted
        self._batch.clear()
        self.batch_ready = True
        return mean_x, mean_z, std_r, True