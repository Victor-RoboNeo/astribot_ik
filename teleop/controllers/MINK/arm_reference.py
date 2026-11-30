"""Keep a continuous arm position reference within the feedback's reach."""
import numpy as np

ARM_REFERENCE_HORIZON_S = 0.2
ARM_REFERENCE_MAX_LEAD_RAD = 0.12
ARM_REFERENCE_LAG_MARGIN_RAD = 0.02


class ArmReferenceLimit:
    """Bound the position lead in the same QP that limits command velocity."""

    def __init__(self, mink, nv, qids, dofs, velocity_limits, *, enforced=True):
        self.enforced = enforced
        self.qids = qids
        self.constraint = mink.Constraint
        self.max_lead_rad = np.minimum(ARM_REFERENCE_MAX_LEAD_RAD,
                                       ARM_REFERENCE_HORIZON_S * np.asarray(velocity_limits))
        axes = np.eye(nv)[dofs]
        self.projection = np.vstack((axes, -axes))
        self.measured = None

    def update(self, qpos):
        self.measured = qpos[self.qids].copy()

    def compute_qp_inequalities(self, configuration, dt):
        if not self.enforced:
            return self.constraint()
        # Mink bounds joint displacement, not velocity, in the QP. If feedback
        # has moved outside the corridor, keep a zero step feasible and only
        # allow the old command to stay put or move back toward the corridor.
        lead = configuration.q[self.qids] - self.measured
        h = np.maximum(0., np.r_[self.max_lead_rad - lead, self.max_lead_rad + lead])
        return self.constraint(G=self.projection, h=h)
