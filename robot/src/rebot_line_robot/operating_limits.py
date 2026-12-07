"""Installation joint travel limits, independent of URDF geometry."""

import numpy as np


class OperatingLimits:
    def __init__(self, arm):
        self.names = tuple(arm['joint_names'])
        self.lower = np.full(len(self.names), -np.inf)
        self.upper = np.full(len(self.names), np.inf)
        configured = arm.get('operating_joint_limits_deg', {})
        if not isinstance(configured, dict) or set(configured) - set(self.names):
            raise ValueError('operating joint limits require configured arm joint names')
        margin = arm.get('operating_joint_margin_deg', 1.0)
        if isinstance(margin, bool) or not np.isfinite(margin) or not 0 < margin <= 5:
            raise ValueError('operating joint planning margin must be in (0, 5] degrees')
        self.margin = np.deg2rad(margin)
        for name, bounds in configured.items():
            b = np.asarray(bounds, dtype=float)
            if b.shape != (2,) or not np.isfinite(b).all() or b[1] - b[0] <= 2 * margin:
                raise ValueError(f'invalid operating limits for {name}')
            i = self.names.index(name)
            self.lower[i], self.upper[i] = np.deg2rad(b)

    def check(self, q, *, planned=False):
        q = np.asarray(q, dtype=float)
        if q.shape != self.lower.shape or not np.isfinite(q).all():
            raise ValueError('operating limits require a finite arm joint vector')
        margin = self.margin if planned else 0.
        outside = np.flatnonzero((q < self.lower + margin) | (q > self.upper - margin))
        if len(outside):
            i = outside[0]
            raise ValueError(f'{self.names[i]} operating limit exceeded: {np.rad2deg(q[i]):.3f} degrees')

    def apply_to_model(self, model):
        """Narrow only position limits; kinematic placements remain untouched."""
        for i, name in enumerate(self.names):
            j = model.getJointId(name)
            if not 0 < j < model.njoints or model.joints[j].nq != 1:
                raise ValueError(f'operating limit joint missing from model: {name}')
            index = model.joints[j].idx_q
            lo = max(model.lowerPositionLimit[index], self.lower[i] + self.margin)
            hi = min(model.upperPositionLimit[index], self.upper[i] - self.margin)
            if hi <= lo:
                raise ValueError(f'operating limits exclude URDF travel: {name}')
            model.lowerPositionLimit[index], model.upperPositionLimit[index] = lo, hi


def apply_operating_limits(model, arm):
    OperatingLimits(arm).apply_to_model(model)
