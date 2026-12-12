"""Motion plans for the driver's streamed moves: position and speed per joint as functions of time.

MinJerkPlan:  one move from a to b, all joints starting and finishing together (move_to and corrections).
SplinePlan:   a path through timed waypoints (FollowJointTrajectory). Each segment is a quintic when the
              waypoints carry velocities and accelerations, a cubic Hermite when they carry velocities, and
              otherwise a cubic Hermite with velocities estimated from the neighbouring segments (zero where
              the path changes direction, and at both ends) so it doesn't overshoot the waypoints.
              With start=, a small difference between the first waypoint and where the arm really is fades out
              smoothly (minimum-jerk) over the whole path, instead of being crammed into the first segment.
"""


def minjerk(s):
    """Minimum-jerk position profile, 0..1 for s in 0..1: zero speed and acceleration at both ends."""
    return s * s * s * (10 - 15 * s + 6 * s * s)


def minjerk_rate(s):
    """d minjerk / ds."""
    return 30 * s * s * (1 - s) * (1 - s)


class MinJerkPlan:
    def __init__(self, a, b, T):
        self.a, self.b, self.T = dict(a), dict(b), float(T)
        self.joints = list(b)
        self.goal = dict(b)

    def _s(self, t):
        return min(1.0, max(0.0, t / self.T))

    def pos(self, n, t):
        return self.a[n] + (self.b[n] - self.a[n]) * minjerk(self._s(t))

    def vel(self, n, t):
        u = self._s(t)
        return (self.b[n] - self.a[n]) / self.T * 30 * u * u * (1 - u) * (1 - u)

    def peak_speed(self, n):
        return 1.875 * abs(self.b[n] - self.a[n]) / self.T


def _poly(c, h):
    """Evaluate position and velocity of a polynomial with coefficients c (ascending) at h."""
    p = v = 0.0
    for i in reversed(range(len(c))):
        p = p * h + c[i]
    for i in reversed(range(1, len(c))):
        v = v * h + i * c[i]
    return p, v


def _quintic(p0, v0, a0, p1, v1, a1, h):
    d = p1 - p0
    return [p0, v0, a0 / 2,
            (20 * d - (8 * v1 + 12 * v0) * h - (3 * a0 - a1) * h * h) / (2 * h ** 3),
            (-30 * d + (14 * v1 + 16 * v0) * h + (3 * a0 - 2 * a1) * h * h) / (2 * h ** 4),
            (12 * d - 6 * (v1 + v0) * h - (a0 - a1) * h * h) / (2 * h ** 5)]


def _cubic(p0, v0, p1, v1, h):
    d = p1 - p0
    return [p0, v0, (3 * d / h - 2 * v0 - v1) / h, (-2 * d / h + v0 + v1) / (h * h)]


class SplinePlan:
    def __init__(self, times, positions, velocities=None, accelerations=None, start=None):
        """times: increasing list starting at 0. positions: list of {joint: pos}, one per time.
        velocities / accelerations: same shape, or None. start: {joint: pos} where the arm really is; the
        difference from the first waypoint is faded out over the path, so the plan starts there."""
        if len(times) < 2 or times[0] != 0.0 or any(b <= a for a, b in zip(times, times[1:])):
            raise ValueError('need at least two waypoints with strictly increasing times, the first at 0')
        self.times = list(times)
        self.T = self.times[-1]
        self.joints = list(positions[0])
        self.goal = dict(positions[-1])
        self.offset = {n: (start[n] - positions[0][n]) if start else 0.0 for n in self.joints}
        n_pts = len(times)
        if velocities is None:
            velocities = [{} for _ in range(n_pts)]
            for n in self.joints:
                for i in range(n_pts):
                    if i == 0 or i == n_pts - 1:
                        velocities[i][n] = 0.0
                        continue
                    s0 = (positions[i][n] - positions[i - 1][n]) / (times[i] - times[i - 1])
                    s1 = (positions[i + 1][n] - positions[i][n]) / (times[i + 1] - times[i])
                    velocities[i][n] = 0.0 if s0 * s1 <= 0 else (s0 + s1) / 2
        self.coef = []   # per segment: {joint: coefficients}
        for i in range(n_pts - 1):
            h = times[i + 1] - times[i]
            seg = {}
            for n in self.joints:
                p0, p1 = positions[i][n], positions[i + 1][n]
                v0, v1 = velocities[i][n], velocities[i + 1][n]
                if accelerations is not None:
                    seg[n] = _quintic(p0, v0, accelerations[i][n], p1, v1, accelerations[i + 1][n], h)
                else:
                    seg[n] = _cubic(p0, v0, p1, v1, h)
            self.coef.append(seg)

    def _seg(self, t):
        if t <= 0:
            return 0, 0.0
        if t >= self.T:
            return len(self.coef) - 1, self.times[-1] - self.times[-2]
        lo, hi = 0, len(self.times) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.times[mid] <= t:
                lo = mid
            else:
                hi = mid
        return lo, t - self.times[lo]

    def pos(self, n, t):
        i, h = self._seg(t)
        s = min(max(t / self.T, 0.0), 1.0)
        return _poly(self.coef[i][n], h)[0] + self.offset[n] * (1 - minjerk(s))

    def vel(self, n, t):
        if t >= self.T:
            return 0.0
        if t <= 0:
            return _poly(self.coef[0][n], 0.0)[1]
        i, h = self._seg(t)
        return _poly(self.coef[i][n], h)[1] - self.offset[n] * minjerk_rate(t / self.T) / self.T

    def peak_speed(self, n, step=0.01):
        k, best = 0, 0.0
        while k * step <= self.T:
            best = max(best, abs(self.vel(n, k * step)))
            k += 1
        return best
