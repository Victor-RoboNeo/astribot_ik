"""Extension point for the candidate velocity in each Astribot IK step."""
from dataclasses import dataclass
from importlib import import_module
from typing import TYPE_CHECKING, Literal, Protocol

import numpy as np

if TYPE_CHECKING:
    from mujoco import MjModel


@dataclass(frozen=True)
class IKRequest:
    """Robot state and QP for a tracking or braking step.

    qpos/qvel use MuJoCo's model order. P/c/G/h/A/b describe a QP in the
    generalized displacement x = velocity * dt: minimize x' P x / 2 + c' x
    subject to G x <= h and A x = b. The hard constraints also apply if the
    backend uses a different objective. All arrays are private working copies;
    use model read-only.
    """

    model: "MjModel"
    qpos: np.ndarray
    qvel: np.ndarray
    dt: float
    phase: Literal["track", "brake"]
    targets: np.ndarray | None  # requested world poses, L/R rows, xyz + xyzw
    hand_enabled: tuple[bool, bool]
    P: np.ndarray
    c: np.ndarray
    G: np.ndarray | None
    h: np.ndarray | None
    A: np.ndarray | None
    b: np.ndarray | None

    def __post_init__(self):
        for name in ("qpos", "qvel", "targets", "P", "c", "G", "h", "A", "b"):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(self, name, np.array(value, dtype=float, copy=True))


class IKBackend(Protocol):
    def solve(self, request: IKRequest) -> np.ndarray | None:
        """Return a length-nv velocity in model order, or None if infeasible."""
        ...


class IKInfeasible(RuntimeError):
    """The selected backend did not produce an admissible candidate."""


def add_ik_backend_argument(parser):
    parser.add_argument("--ik-backend", default="mink", metavar="mink|MODULE:FACTORY",
                        help="IK solver: built-in Mink/DAQP or an importable backend factory")


def load_ik_backend(selector: str) -> IKBackend | None:
    """Load one backend per robot. None selects the existing Mink/DAQP solve."""
    if selector == "mink":
        return None
    module, sep, factory_name = selector.partition(":")
    if not sep or not module or not factory_name.isidentifier():
        raise ValueError("--ik-backend must be 'mink' or 'module:factory'")
    try:
        factory = getattr(import_module(module), factory_name)
    except (ImportError, AttributeError) as exc:
        raise ValueError(f"cannot load IK backend {selector!r}: {exc}") from exc
    if not callable(factory):
        raise ValueError(f"IK backend factory {selector!r} is not callable")
    backend = factory()
    if not callable(getattr(backend, "solve", None)):
        raise ValueError(f"IK backend {selector!r} must provide solve(request)")
    return backend


def checked_velocity(candidate, request: IKRequest, *, problem, frozen, selector: str) -> np.ndarray:
    """Check custom candidates before integration or the nonlinear balance check."""
    if candidate is None:
        raise IKInfeasible(f"IK backend {selector!r} found no {request.phase} solution")
    try:
        velocity = np.asarray(candidate, dtype=float)
    except (TypeError, ValueError) as exc:
        raise IKInfeasible(f"IK backend {selector!r} did not return numeric velocities") from exc
    if velocity.shape != (request.model.nv,) or not np.isfinite(velocity).all():
        raise IKInfeasible(f"IK backend {selector!r} must return {request.model.nv} finite velocities")
    shift = request.dt * velocity
    if np.max(np.abs(velocity[frozen]), initial=0.) > 1e-8:
        raise IKInfeasible(f"IK backend {selector!r} moved a frozen DOF")
    # The solver can reuse request arrays as workspace. Always check the originals.
    if problem.G is not None and np.max(problem.G @ shift - problem.h, initial=0.) > 1e-7:
        raise IKInfeasible(f"IK backend {selector!r} violated an IK inequality")
    if problem.A is not None and np.max(np.abs(problem.A @ shift - problem.b), initial=0.) > 1e-7:
        raise IKInfeasible(f"IK backend {selector!r} violated an IK equality")
    return velocity.copy()
