"""Known task payload gravity. No mass identification or device access."""

import numpy as np


def validate_payload(config):
    settings = config.get("payload")
    if settings is None:
        return
    if config.get("placement", {}).get("mode") != "on_top":
        raise ValueError("payload commissioning currently requires on_top placement")
    mass = settings.get("mass_kg", float("nan"))
    uncertainty = settings.get("mass_uncertainty_kg", float("nan"))
    if not np.isfinite([mass, uncertainty]).all() or not (0 < mass <= mass + uncertainty <= .5):
        raise ValueError("payload mass plus uncertainty must be within (0, 0.5] kg")
    if not isinstance(settings.get("source"), str) or not settings["source"].strip():
        raise ValueError("payload requires the current task mass source")


class PayloadGravity:
    def __init__(self, model, wrist_frame, mass_kg, center_tcp_m):
        self.model, self.data = model, model.createData()
        self.frame = model.getFrameId(wrist_frame)
        self.mass = float(mass_kg)
        self.center = np.asarray(center_tcp_m, dtype=float)
        if (self.frame >= model.nframes or self.center.shape != (3,) or
                not np.isfinite(self.center).all() or np.linalg.norm(self.center) > .30 or
                not np.isfinite(self.mass) or not 0 < self.mass <= .5):
            raise ValueError("invalid bounded wrist payload")

    def __call__(self, q):
        import pinocchio as pin
        q = np.asarray(q, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("payload requires six finite joint positions")
        full = pin.neutral(self.model); full[:6] = q
        jac = pin.computeFrameJacobian(self.model, self.data, full, self.frame,
                                      pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, :6]
        pin.framesForwardKinematics(self.model, self.data, full)
        offset = self.data.oMf[self.frame].rotation @ self.center
        # Point velocity = frame translation + angular velocity cross offset.
        linear = jac[:3] + np.cross(jac[3:].T, offset).T
        return -self.mass * linear.T @ self.model.gravity.linear

    def combine(self, base_torque, q, fraction=1.0):
        if not np.isfinite(fraction) or not 0 <= fraction <= 1:
            raise ValueError("invalid payload activation fraction")
        torque = np.asarray(base_torque) + fraction * self(q)
        if (torque.shape != (6,) or not np.isfinite(torque).all() or
                np.any(np.abs(torque) > self.model.effortLimit[:6])):
            raise ValueError("combined payload gravity exceeds URDF effort limits")
        return torque


def check_payload_path(model, wrist_frame, payload, legs):
    """Check full uncertain mass against effort limits before executing any leg."""
    import pinocchio as pin
    worst = PayloadGravity(model, wrist_frame,
        payload["mass_kg"] + payload["mass_uncertainty_kg"], payload["center_tcp_m"])
    data = model.createData(); maximum = np.zeros(6)
    for name in ("lift", "transfer", "lower"):
        for q in legs[name].path.points:
            full = pin.neutral(model); full[:6] = q
            base = pin.computeGeneralizedGravity(model, data, full)[:6]
            try:
                total = worst.combine(base, q)
            except ValueError as exc:
                return {"status": "payload_effort_limit", "stage": name, "cause": str(exc)}
            maximum = np.maximum(maximum, np.abs(total))
    return {"status": "passed", "maximum_abs_gravity_nm": maximum.tolist(),
            "effort_limit_nm": model.effortLimit[:6].tolist(),
            "checked_mass_kg": worst.mass}
