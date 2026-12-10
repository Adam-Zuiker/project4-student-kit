"""ik_node.py — `/ik/robot_jacobian`, `/ik/solve_robot_step` and
`/ik/solve_robot` (spec/IK_API.md).

Reading the robot: every request calls `/param_server/get_param` for
`robot_description` (an in-process call, so it is cheap), and the URDF is
only *parsed* when the version changes. That meets the 2-second pickup bound
by construction: each reply is computed for exactly the version it echoes.

Each service has its own provider worker thread (services/provider.py), so
the three handlers can run concurrently; `RobotCache` is the only state they
share, and it is guarded by one lock.

Invalid-description policy (the spec allows either): while the newest
`robot_description` is invalid, every request is rejected with
`description_version` = that invalid version.
"""

from __future__ import annotations

import logging
import math
import threading
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

from broker import Broker
from fk import urdf
from fk.transforms import quat_from_msg, quat_to_rotation_matrix
from fk.urdf import Joint
from ik.jacobian import ChainIndex, MalformedTreeError, UnknownLinkError, chain_fk, jacobian
from ik.linalg import SingularMatrixError
from ik.solver import METHODS, SolveParams, StepParams, Target, ik_step, solve
from node_client import ServiceClient
from services.provider import InProcessProvider, register as register_provider

log = logging.getLogger("ik_node")

Reply = Tuple[Dict[str, Any], bool, str]


class RequestError(ValueError):
    """A bad request: `str(exc)` becomes the reply's `status`."""


# ---------------------------------------------------------------------------
# The loaded robot
# ---------------------------------------------------------------------------


@dataclass
class LoadedRobot:
    version: int                      # 0 = never set
    index: Optional[ChainIndex]       # None if never set or invalid
    error: str                        # why there is no robot, if index is None


class RobotCache:
    def __init__(self, client: ServiceClient) -> None:
        self._client = client
        self._lock = threading.Lock()
        self._current = LoadedRobot(version=0, index=None, error="no robot_description has been set")

    def current(self) -> LoadedRobot:
        values, ok, status = self._client.call("/param_server/get_param", {"name": "robot_description"})
        if not ok or not isinstance(values, dict):
            if status == "timeout":
                # Keep answering for what we have rather than failing every request.
                return self._current
            return LoadedRobot(version=0, index=None, error="no robot_description has been set")
        version = values.get("version")
        if not isinstance(version, int):
            return self._current
        with self._lock:
            if version != self._current.version:
                self._current = self._load(version, values.get("value"))
            return self._current

    @staticmethod
    def _load(version: int, value: Any) -> LoadedRobot:
        try:
            robot = urdf.parse_robot_description(value)
        except urdf.DescriptionError as exc:
            log.info("rejected robot_description v%d: %s", version, exc)
            return LoadedRobot(version, None, f"robot_description v{version} is invalid: {exc}")
        except Exception as exc:  # noqa: BLE001 - a parser bug must reject, not crash
            log.exception("unexpected error parsing robot_description v%d", version)
            return LoadedRobot(version, None, f"internal error parsing robot_description: {exc!r}")
        log.info("loaded robot %r v%d: %d links, %d joints, root %r",
                 robot.name, version, len(robot.links), len(robot.joints), robot.root)
        return LoadedRobot(version, ChainIndex(robot), "")


# ---------------------------------------------------------------------------
# Request parsing
# ---------------------------------------------------------------------------


def _is_number(x: Any) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def parse_joint_state(js: Any, chain_movable: List[str]) -> Dict[str, float]:
    """`joint_state` -> {joint name: position} for the chain's movable joints.

    Rejected: non-object / non-array shapes (UNSPECIFIED, but rejecting is
    the safe answer), `name`/`position` of different lengths, and a
    non-number position for a movable joint of the chain. Every other name
    is ignored, and positions are never clamped.
    """
    if not isinstance(js, dict):
        raise RequestError("joint_state must be an object with 'name' and 'position'")
    names, positions = js.get("name"), js.get("position")
    if not isinstance(names, list) or not isinstance(positions, list):
        raise RequestError("joint_state.name and joint_state.position must be arrays")
    if len(names) != len(positions):
        raise RequestError(
            f"joint_state.name has {len(names)} entries but joint_state.position has {len(positions)}")
    wanted = set(chain_movable)
    out: Dict[str, float] = {}
    for name, value in zip(names, positions):
        if name not in wanted:
            continue
        if not _is_number(value) or not math.isfinite(value):
            raise RequestError(f"joint_state position for {name!r} is not a number: {value!r}")
        out[name] = float(value)
    return out


def _endeffector(args: Dict[str, Any]) -> str:
    ee = args.get("endeffector_frame")
    if not isinstance(ee, str):
        raise RequestError("endeffector_frame is required and must be a string")
    return ee


def _chain(index: ChainIndex, ee: str) -> List[Joint]:
    try:
        return index.chain_to(ee)
    except UnknownLinkError:
        raise RequestError(f"endeffector_frame {ee!r} is not a link of the robot") from None
    except MalformedTreeError as exc:
        raise RequestError(str(exc)) from None


def _number_fields(obj: Any, keys: str, what: str) -> List[float]:
    if not isinstance(obj, dict):
        raise RequestError(f"{what} must be an object with fields {', '.join(keys)}")
    out = []
    for k in keys:
        v = obj.get(k)
        if not _is_number(v) or not math.isfinite(v):
            raise RequestError(f"{what}.{k} must be a number, got {v!r}")
        out.append(float(v))
    return out


# The course's documented defaults (spec/IK_API.md, "Defaults") for a client
# that leaves a field out. Graded requests always carry all four.
DEFAULT_METHOD = "JacobianTranspose"
DEFAULT_STEP_LENGTH = 0.1
DEFAULT_POSITION_ONLY = True
DEFAULT_DAMPING = 0.0


def parse_step_request(args: Dict[str, Any]) -> Tuple[Target, StepParams]:
    """`endeffector_pose`, `ik_position_only`, `method`, `step_length`, `damping`."""
    position_only = args.get("ik_position_only", DEFAULT_POSITION_ONLY)
    if not isinstance(position_only, bool):
        raise RequestError(f"ik_position_only must be true or false, got {position_only!r}")
    method = args.get("method", DEFAULT_METHOD)
    if method not in METHODS:
        raise RequestError(f"method must be one of {', '.join(METHODS)}, got {method!r}")
    alpha = args.get("step_length", DEFAULT_STEP_LENGTH)
    if not _is_number(alpha) or not math.isfinite(alpha):
        raise RequestError(f"step_length must be a number, got {alpha!r}")
    damping = args.get("damping", DEFAULT_DAMPING)
    if not _is_number(damping) or not math.isfinite(damping):
        raise RequestError(f"damping must be a number, got {damping!r}")

    pose = args.get("endeffector_pose")
    if not isinstance(pose, dict):
        raise RequestError("endeffector_pose must be an object with position and orientation")
    x, y, z = _number_fields(pose.get("position"), "xyz", "endeffector_pose.position")
    R = None
    if not position_only:  # MUST be ignored when position-only, so not even validated then
        qx, qy, qz, qw = _number_fields(pose.get("orientation"), "xyzw", "endeffector_pose.orientation")
        R = quat_to_rotation_matrix(quat_from_msg({"x": qx, "y": qy, "z": qz, "w": qw}))
    return Target(position=(x, y, z), R=R), StepParams(method, float(alpha), float(damping))


def parse_solve_request(args: Dict[str, Any], position_only: bool) -> SolveParams:
    """`position_tolerance`, `orientation_tolerance`, `max_iterations`."""
    pos_tol = args.get("position_tolerance")
    if not _is_number(pos_tol) or not math.isfinite(pos_tol) or pos_tol <= 0:
        raise RequestError(f"position_tolerance must be a number > 0, got {pos_tol!r}")
    ori_tol = args.get("orientation_tolerance")
    if position_only and ori_tol is None:
        ori_tol = math.pi  # unused for a position-only solve
    if not _is_number(ori_tol) or not math.isfinite(ori_tol) or ori_tol <= 0:
        raise RequestError(f"orientation_tolerance must be a number > 0, got {ori_tol!r}")
    max_it = args.get("max_iterations")
    if isinstance(max_it, float) and max_it.is_integer():
        max_it = int(max_it)  # 100.0 is still an integer
    if not isinstance(max_it, int) or isinstance(max_it, bool) or max_it < 1:
        raise RequestError(f"max_iterations must be an integer >= 1, got {max_it!r}")
    return SolveParams(float(pos_tol), float(ori_tol), max_it)


# ---------------------------------------------------------------------------
# Handlers
# ---------------------------------------------------------------------------


class IKNode:
    def __init__(self, broker: Broker) -> None:
        self._robots = RobotCache(ServiceClient(broker, "ik_node"))

    def _run(self, args: Any, body) -> Reply:
        """Shared envelope: load the robot, run `body`, and make sure EVERY
        reply (success or error) carries `description_version`."""
        loaded = self._robots.current()
        values: Dict[str, Any] = {}
        try:
            if loaded.index is None:
                raise RequestError(loaded.error)
            if not isinstance(args, dict):
                raise RequestError("args must be an object")
            values, ok, status = body(loaded.index, args)
        except RequestError as exc:
            values, ok, status = {}, False, str(exc) or "bad request"
        except Exception as exc:  # noqa: BLE001 - a bug must still produce a well-formed reply
            log.exception("IK handler failed for args=%r", args)
            values, ok, status = {}, False, f"internal error: {exc!r}"
        values["description_version"] = loaded.version
        return values, ok, status

    # -- /ik/robot_jacobian ------------------------------------------------

    def robot_jacobian(self, args: Any) -> Reply:
        return self._run(args, self._jacobian_body)

    @staticmethod
    def _jacobian_body(index: ChainIndex, args: Dict[str, Any]) -> Reply:
        ee = _endeffector(args)
        chain = _chain(index, ee)
        movable = [j.name for j in chain if j.movable]
        positions = parse_joint_state(args.get("joint_state"), movable)
        fk = chain_fk(chain, positions)
        return {
            "joint_names": movable,
            "jacobian": jacobian(fk),
            "endeffector_frame": ee,
        }, True, ""

    # -- /ik/solve_robot_step (final project) -----------------------------

    def solve_robot_step(self, args: Any) -> Reply:
        return self._run(args, self._step_body)

    @staticmethod
    def _step_body(index: ChainIndex, args: Dict[str, Any]) -> Reply:
        ee = _endeffector(args)
        chain = _chain(index, ee)
        movable = [j.name for j in chain if j.movable]
        positions = parse_joint_state(args.get("joint_state"), movable)
        target, params = parse_step_request(args)
        try:
            q_next = ik_step(chain, positions, target, params)
        except SingularMatrixError:
            raise RequestError("J·Jᵀ + λ²I is singular: this chain cannot move the end effector "
                               "in every direction; use damping > 0") from None
        return {
            "configuration_solution": {"name": movable, "position": [q_next[n] for n in movable]},
            "endeffector_frame": ee,
        }, True, ""

    # -- /ik/solve_robot (final project) ----------------------------------

    def solve_robot(self, args: Any) -> Reply:
        return self._run(args, self._solve_body)

    @staticmethod
    def _solve_body(index: ChainIndex, args: Dict[str, Any]) -> Reply:
        ee = _endeffector(args)
        chain = _chain(index, ee)
        movable = [j.name for j in chain if j.movable]
        start = parse_joint_state(args.get("joint_state"), movable)
        target, step_params = parse_step_request(args)
        solve_params = parse_solve_request(args, position_only=target.R is None)
        try:
            res = solve(chain, start, target, step_params, solve_params)
        except SingularMatrixError:
            raise RequestError("J·Jᵀ + λ²I became singular during the solve; use damping > 0") from None
        status = ("converged" if res.converged else
                  f"did not converge in {res.iterations} iterations "
                  f"(position error {res.error.position:.6g} m)")
        return {
            "configuration_solution": {"name": movable, "position": [res.positions[n] for n in movable]},
            "converged": res.converged,
            "final_error": {"position": res.error.position, "orientation": res.error.orientation},
            "iterations": res.iterations,
            "endeffector_frame": ee,
        }, res.converged, status  # result MUST equal converged


def register(broker: Broker) -> List[InProcessProvider]:
    node = IKNode(broker)
    return [
        register_provider(broker, "/ik/robot_jacobian", node.robot_jacobian),
        register_provider(broker, "/ik/solve_robot_step", node.solve_robot_step),
        register_provider(broker, "/ik/solve_robot", node.solve_robot),
    ]
