"""Online (adaptive) conformal calibration used by DUPE-Sim's perception.

Both pieces use the quantile-tracking form of adaptive conformal inference (Gibbs & Candes 2021;
Angelopoulos, Candes & Tibshirani 2023, "Conformal PID control"):

    q <- q + eta * (err - alpha),   err = 1 if the new score exceeded q, else 0

After each covered score q shrinks by eta*alpha; after each miss it grows by eta*(1 - alpha). So the
long-run miss rate is alpha whatever the score distribution, and it drifts as conditions change (rain,
slip). No ground truth is needed: the score compares an earlier prediction with what the
same system observes later.

AgentConformal: per-track radius q_h (m) for each prediction horizon h. Score = distance between
the constant-velocity prediction made h seconds ago and the track's position now. New tracks
start from the pooled (all-track) quantile, so a fresh track is neither blind nor frozen.
This covers prediction vs the tracker's own later estimate. The tracker's error vs the truth is
invisible online; object_tracker adds its offline (split-conformal) 97.5 % quantile from
calib_tracker.py, and runs this part at alpha = 0.025, so the union bound gives >= 95 %.

MapConformal: one scale c for the elevation map. Score = |innovation| / (1.96 sqrt(var + r)) for
map cells that are re-observed (seen at least min_age s earlier). If the map and measurement
variances were right, 95 % of scores would fall under c = 1. Pose drift makes re-observed cells
disagree with the new scan, which pushes c up. The implied map sigma is
sqrt(c^2 (var + r_ref) - r_ref) (at least the raw sigma), where r_ref is the typical measurement
variance.
"""
import math

import numpy as np

HORIZONS = (0.1, 0.5, 1.0, 1.5, 2.0, 2.5)          # s; the planner interpolates between them


class _Quantile:
    def __init__(self, q0, eta, alpha, lo=0.0, hi=float("inf")):
        self.q, self.eta, self.alpha, self.lo, self.hi = q0, eta, alpha, lo, hi
        self.n = 0
        self.miss = 0

    def update(self, score):
        err = 1.0 if score > self.q else 0.0
        self.q = min(self.hi, max(self.lo, self.q + self.eta * (err - self.alpha)))
        self.n += 1
        self.miss += int(err)


class AgentConformal:
    """Calibrated constant-velocity prediction radii, per track and horizon."""

    def __init__(self, alpha=0.05, eta=0.5, q0=0.5, horizons=HORIZONS, max_tracks_age=5.0):
        self.alpha, self.eta, self.h = alpha, eta, tuple(horizons)
        # pooled quantiles (all tracks): initial value for new tracks
        self.pool = [_Quantile(q0 * max(h, 0.2), eta, alpha) for h in self.h]
        self.own = {}           # track id -> list of _Quantile
        self.pending = []       # (t_target, track id, horizon index, px, py)
        self.last_seen = {}
        self.max_age = max_tracks_age

    def step(self, t, tracks):
        """tracks: iterable of (id, x, y, vx, vy) estimated at time t (map frame).
        Scores matured predictions, then makes new ones. Returns {id: radii per horizon}."""
        now = {int(i): (x, y) for i, x, y, _, _ in tracks}
        keep = []
        for tt, tid, k, px, py in self.pending:
            if tt > t + 0.05:
                keep.append((tt, tid, k, px, py))
                continue
            if tid in now and tt >= t - 0.15:          # matured now (scans at ~10 Hz)
                x, y = now[tid]
                s = math.hypot(x - px, y - py)
                self.own[tid][k].update(s)
                self.pool[k].update(s)
            # else: the track was lost or the scan came late, so drop it unscored
        self.pending = keep
        out = {}
        for i, x, y, vx, vy in tracks:
            i = int(i)
            if i not in self.own:
                self.own[i] = [_Quantile(p.q, self.eta, self.alpha) for p in self.pool]
            self.last_seen[i] = t
            for k, h in enumerate(self.h):
                self.pending.append((t + h, i, k, x + vx * h, y + vy * h))
            out[i] = [q.q for q in self.own[i]]
        for i in [i for i, ts in self.last_seen.items() if t - ts > self.max_age]:
            self.own.pop(i, None)
            self.last_seen.pop(i, None)
        return out

    def coverage(self):
        """Empirical miss rate per horizon over all tracks so far (online, vs own tracking)."""
        return [p.miss / p.n if p.n else float("nan") for p in self.pool]


def cov_radius(P, h, q_accel=0.0, chi2=5.991):
    """95 % radius (m) of the constant-velocity prediction h s ahead from the 4x4 KF covariance
    P (x, y, vx, vy). With q_accel > 0 the white-acceleration process noise is added too."""
    Ppp, Ppv, Pvv = P[:2, :2], P[:2, 2:], P[2:, 2:]
    S = Ppp + h * (Ppv + Ppv.T) + h * h * Pvv
    if q_accel > 0:
        S = S + q_accel * (h ** 4 / 4.0) * np.eye(2)
    lam = 0.5 * (S[0, 0] + S[1, 1]) + math.sqrt(0.25 * (S[0, 0] - S[1, 1]) ** 2 + S[0, 1] ** 2)
    return math.sqrt(chi2 * max(lam, 0.0))


class MapConformal:
    """One online scale for the elevation map's sigma, from normalised innovations."""

    def __init__(self, alpha=0.05, eta=0.05, c0=1.0, c_max=50.0):
        self.alpha = alpha
        self.eta = eta
        self.logc = math.log(c0)
        self.c_max = c_max
        self.r_ref = None
        self.n_scores = 0

    @property
    def c(self):
        return math.exp(self.logc)

    def update(self, d, var, vm):
        """d: innovations (zbar - mu) of re-observed cells; var: their map variances; vm: the
        measurement variances of the means. One step per scan, on the batch's miss fraction."""
        if len(d) < 30:
            return
        s = np.abs(d) / (1.96 * np.sqrt(var + vm))
        frac = float(np.mean(s > self.c))
        # multiplicative step: the scale can span orders of magnitude
        self.logc = min(math.log(self.c_max), max(0.0, self.logc + self.eta * (frac - self.alpha)
                                                  / self.alpha))
        r = float(np.median(vm))
        self.r_ref = r if self.r_ref is None else 0.9 * self.r_ref + 0.1 * r
        self.n_scores += len(d)

    def sigma(self, var):
        """Calibrated map sigma for map variances var."""
        if self.r_ref is None:
            return np.sqrt(var)
        c2 = self.c ** 2
        return np.sqrt(np.maximum(var, c2 * (var + self.r_ref) - self.r_ref))
