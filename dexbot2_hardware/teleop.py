"""Fixed-base dual-arm velocity QP and the Dexbot-2 collision model."""

from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import combinations, product
import json
import math
import multiprocessing
from pathlib import Path
import time
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, minimize


class SelfCollision(ValueError):
    def __init__(self, contacts):
        self.contacts = contacts
        super().__init__('DEXBOT2_SELF_COLLISION:' + '/'.join(next(iter(contacts))))


class CollisionCheckTimeout(TimeoutError):
    pass


class TeleopPathBlocked(ValueError):
    pass


class TeleopGeometry:
    def __init__(self, urdf, collision_model, link_pairs=None):
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.data = self.model.createData()
        self.joints = {name: self.model.joints[i].idx_q for i, name in enumerate(self.model.names) if i}
        collision_model = Path(collision_model)
        self.geometry = pin.buildGeomFromUrdf(self.model, str(collision_model), pin.GeometryType.COLLISION,
                                              package_dirs=[str(collision_model.parent.parent.parent)])
        objects = self.geometry.geometryObjects
        links = [self.model.frames[obj.parentFrame].name for obj in objects]
        if not links:
            raise ValueError('DEXBOT2_COLLISION_MODEL_EMPTY')
        for obj, link in zip(objects, links):
            mesh = obj.geometry
            if (link in ('left_hand', 'right_hand') and Path(obj.meshPath).stem.endswith('_hull')
                    and hasattr(mesh, 'buildConvexRepresentation')):
                # Each committed palm or finger mesh is already a convex hull.
                mesh.buildConvexRepresentation(False)
                obj.geometry = mesh.convex
        if link_pairs is None:
            # Use the same non-adjacent body-pair rule as the Bindu CAD checker.
            parents = {j.find('child').get('link'): j.find('parent').get('link')
                       for j in ET.parse(collision_model).getroot().findall('joint')}
            chains = {}
            for link in set(links):
                chain = [link]
                while chain[-1] in parents:
                    chain.append(parents[chain[-1]])
                chains[link] = {name: i for i, name in enumerate(chain)}
            pairs = [(a, b) for a, b in combinations(range(len(links)), 2)
                     if objects[a].parentJoint != objects[b].parentJoint
                     and min(chains[links[a]][n] + chains[links[b]][n]
                             for n in chains[links[a]].keys() & chains[links[b]].keys()) > 2]
        else:
            indices = {name: [i for i, link in enumerate(links) if link == name] for name in links}
            pairs = [pair for a, b in link_pairs for pair in product(indices[a], indices[b])]
        if not pairs:
            raise ValueError('DEXBOT2_COLLISION_PAIRS_EMPTY')
        self.links = {name: self.model.getFrameId(name) for name in set(links)}
        self.pairs = [(a, b, (links[a], links[b])) for a, b in pairs]
        for a, b, _ in self.pairs:
            self.geometry.addCollisionPair(pin.CollisionPair(a, b))
        self.geometry_data = pin.GeometryData(self.geometry)
        self.contact_data = pin.GeometryData(self.geometry)
        for request in self.contact_data.collisionRequests:
            request.enable_contact = True
            request.num_max_contacts = 100
        self._contacts = lru_cache(maxsize=256)(self._compute_contacts)

    def vector(self, positions):
        q = np.array([positions[name] for name in self.joints], dtype=float)
        if not np.isfinite(q).all():
            raise ValueError('DEXBOT2_TELEOP_FEEDBACK_NONFINITE')
        # Pinocchio enumerates only scalar revolute joints in this model.
        if tuple(self.joints.values()) != tuple(range(len(q))):
            raise ValueError('DEXBOT2_TELEOP_MODEL_LAYOUT')
        return q

    def place(self, q):
        self.pin.computeJointJacobians(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        self.pin.updateGeometryPlacements(self.model, self.data, self.geometry, self.geometry_data)

    def contacts(self, q, depths=True):
        return self._contacts(q.tobytes(), depths)

    def _compute_contacts(self, values, depths):
        data = self.contact_data if depths else self.geometry_data
        q = np.frombuffer(values, dtype=float)
        self.pin.computeCollisions(self.model, self.data, self.geometry, data, q, False)
        contacts = {}
        for (_, _, names), result in zip(self.pairs, data.collisionResults):
            if result.isCollision():
                depth = (max((abs(c.penetration_depth) for c in result.getContacts()), default=math.inf)
                         if depths else 0.)
                contacts[names] = max(depth, contacts.get(names, 0.))
        return contacts

    def point_jacobian(self, frame, point):
        jac = self.pin.getFrameJacobian(self.model, self.data, frame, self.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        return jac[:3] + np.cross(jac[3:].T, point - self.data.oMf[frame].translation).T

    def clearance_gradients(self, active, activation):
        gradients = []
        hazard = math.inf
        for i, (_, _, (left, right)) in enumerate(self.pairs):
            result = self.pin.computeDistance(self.geometry, self.geometry_data, i)
            distance = float(result.min_distance)
            if not math.isfinite(distance):
                raise ValueError('DEXBOT2_CLEARANCE_DISTANCE')
            hazard = min(hazard, distance)
            if not 1e-8 < distance < activation:
                continue
            a, b = np.asarray(result.getNearestPoint1()), np.asarray(result.getNearestPoint2())
            delta = b - a
            length = np.linalg.norm(delta)
            if length <= 1e-8:
                continue
            normal = delta / length
            gradient = normal @ (self.point_jacobian(self.links[right], b) - self.point_jacobian(self.links[left], a))
            gradients.append((distance, -gradient[active]))
        return gradients, hazard

    def clearance(self, active, activation, minimum):
        gradients, hazard = self.clearance_gradients(active, activation)
        rows = [min(1., (activation - distance) / (activation - minimum)) * row
                for distance, row in gradients]
        return rows, hazard


def velocity_bounds(config, lower, upper, speed, measured, reference, active, dt):
    """Taper outward velocity using both measured and commanded positions."""
    if (np.any(measured < lower - 1e-8) or np.any(measured > upper + 1e-8)
            or np.any(reference < lower - 1e-8) or np.any(reference > upper + 1e-8)):
        raise ValueError('DEXBOT2_TELEOP_JOINT_LIMIT')
    lower_gap = np.minimum(measured, reference) - lower
    upper_gap = upper - np.maximum(measured, reference)
    slope = np.minimum(config['damper_gain'], speed / config['limit_avoidance_margin'])
    inset = config['posture_reference_margin_rad']
    low = np.maximum.reduce((-speed, np.minimum(0., (lower - reference) / dt),
                             -slope * np.maximum(0., lower_gap),
                             -config['damper_gain'] * np.maximum(0., lower_gap - inset)))
    high = np.minimum.reduce((speed, np.maximum(0., (upper - reference) / dt),
                              slope * np.maximum(0., upper_gap),
                              config['damper_gain'] * np.maximum(0., upper_gap - inset)))
    low[~active] = high[~active] = 0.
    return low, high, lower_gap, upper_gap


def solve_velocity(jacobian, twist, posture, bounds, penalty_rows, damping, posture_weight, *,
                   clearance_limits=None, posture_nullspace_damping=0.):
    """Bounded convex least squares with squared, one-sided velocity costs."""
    identity = np.eye(len(posture))
    posture_cost = posture_weight * identity
    if posture_nullspace_damping and posture_weight:
        _, singular_values, right = np.linalg.svd(jacobian, full_matrices=False)
        fractions = singular_values ** 2 / (singular_values ** 2 + posture_nullspace_damping ** 2)
        nullspace = identity - (right.T * fractions) @ right
        posture_cost = posture_weight * (nullspace.T @ nullspace)
    hessian = jacobian.T @ jacobian + damping * identity + posture_cost
    linear = -jacobian.T @ twist - posture_cost @ posture
    low, high = np.asarray(bounds).T
    velocity = np.clip(np.zeros(len(posture)), low, high)
    lipschitz = np.linalg.norm(hessian, ord=np.inf) + np.sum(penalty_rows ** 2)

    def objective(velocity):
        quadratic = hessian @ velocity
        rates = penalty_rows @ velocity
        approach = np.maximum(0., rates)
        loss = .5 * (velocity @ quadratic + approach @ approach) + linear @ velocity
        return loss, quadratic + linear + penalty_rows.T @ approach, rates > 0.

    for _ in range(24):
        loss, gradient, approaching = objective(velocity)
        projected = np.clip(velocity - gradient, low, high) - velocity
        if np.max(np.abs(projected)) < 1e-7:
            break
        free = ((velocity > low + 1e-10) | (gradient < 0.)) & (
                (velocity < high - 1e-10) | (gradient > 0.)) & (high > low)
        direction = np.zeros_like(velocity)
        rows = penalty_rows[approaching][:, free]
        direction[free] = np.linalg.solve(hessian[np.ix_(free, free)] + rows.T @ rows, -gradient[free])
        for scale in (1., .5, .25, .125):
            candidate = np.clip(velocity + scale * direction, low, high)
            decrease = gradient @ (candidate - velocity)
            if decrease < 0. and objective(candidate)[0] <= loss + .0001 * decrease:
                velocity = candidate
                break
        else:
            velocity = np.clip(velocity - gradient / lipschitz, low, high)
    if not np.isfinite(velocity).all():
        raise ValueError('DEXBOT2_TELEOP_QP_NONFINITE')
    if clearance_limits is not None:
        rows, limits = clearance_limits
        if np.any(rows @ velocity > limits + 1e-9):
            fallback = limit_clearance_speed(velocity, low, high, rows, limits)
            with warnings.catch_warnings():
                warnings.filterwarnings('ignore', message='Values in x were outside bounds during a minimize step',
                                        category=RuntimeWarning, module=r'scipy\.optimize\._optimize')
                result = minimize(lambda v: objective(v)[:2], fallback, jac=True, method='SLSQP',
                                  bounds=Bounds(low, high), constraints=[LinearConstraint(rows, -np.inf, limits)],
                                  options={'maxiter': 16, 'ftol': 1e-8})
            candidate = np.clip(result.x, low, high)
            if (np.isfinite(candidate).all() and np.all(rows @ candidate <= limits + 1e-9)
                    and objective(candidate)[0] <= objective(fallback)[0]):
                return candidate
            return fallback
    return velocity


def limit_clearance_speed(rate, low, high, rows, limits):
    """Limit closing speed while preserving motion tangent to the clearance surface."""
    for row, limit in zip(rows, limits):
        excess = row @ rate - limit
        if excess > 1e-9:
            rate = np.clip(rate - (excess / (row @ row)) * row, low, high)

    # A projection or joint clamp can interfere with a previous pair.
    closing = rows @ rate
    over_limit = closing > limits + 1e-9
    if np.any(over_limit):
        rate = rate * np.min(limits[over_limit] / closing[over_limit])
    return rate


class TeleopSolver:
    def __init__(self, urdf, config, profile):
        self.config = config
        self.geometry = TeleopGeometry(urdf, Path(urdf).parent / config['clearance_urdf'], config['clearance_pairs'])
        cad_pairs = config.get('cad_clearance_pairs')
        self.cad_clearance = (TeleopGeometry(urdf, Path(urdf).parent / config['collision_urdf'], cad_pairs)
                              if cad_pairs else None)
        cad_weight = config.get('cad_clearance_weight', config['clearance_weight'])
        if not math.isfinite(cad_weight) or cad_weight < 0.:
            raise ValueError('DEXBOT2_TELEOP_CAD_CLEARANCE_WEIGHT')
        self.cad_scale = math.sqrt(cad_weight)
        self.cad_clearance_target = config.get('cad_clearance_target_m', config['clearance_target_m'])
        if not 0. < self.cad_clearance_target < config['clearance_activation_m']:
            raise ValueError('DEXBOT2_TELEOP_CAD_CLEARANCE_TARGET')
        self.names = tuple(n for group in config['resource_groups'] for n in profile.groups[group])
        self.indices = np.array([self.geometry.joints[n] for n in self.names])
        self.side_active = np.array([name in profile.groups['left_arm'] for name in self.names])
        self.frames = [self.geometry.model.getFrameId(config[s + '_frame']) for s in ('left', 'right')]
        self.lower, self.upper = np.array([profile.limits[n] for n in self.names]).T
        self.speed = np.array([min(profile.max_speed, profile.speed(n)) for n in self.names])
        position_weight = config.get('position_task_weight', 1.)
        if not math.isfinite(position_weight) or position_weight <= 0.:
            raise ValueError('DEXBOT2_TELEOP_POSITION_TASK_WEIGHT')
        self.task_scale = np.array([math.sqrt(position_weight)] * 3 + [1.] * 3)
        self.posture_nullspace_damping = config.get('posture_nullspace_damping', 0.)
        if not math.isfinite(self.posture_nullspace_damping) or self.posture_nullspace_damping < 0.:
            raise ValueError('DEXBOT2_TELEOP_POSTURE_NULLSPACE_DAMPING')

    def solve(self, feedback, reference, targets, mask, dt, posture):
        geometry = self.geometry
        pin = geometry.pin
        indices = self.indices
        config = self.config
        measured = geometry.vector(feedback)
        q = geometry.vector({**feedback, **reference})
        geometry.place(q)
        active = np.where(self.side_active, bool(mask & 1), bool(mask & 2))
        ref = q[indices]
        low, high, lower_gap, upper_gap = velocity_bounds(
            config, self.lower, self.upper, self.speed, measured[indices], ref, active, dt)
        poses = np.array([geometry.data.oMf[frame].homogeneous.copy() for frame in self.frames])
        if targets is None or not mask:
            return ref, poses, {}, False

        rows, task = [], []
        for i, frame in enumerate(self.frames):
            if mask & (1 << i):
                actual = geometry.data.oMf[frame]
                error = pin.log6(actual.actInv(pin.SE3(targets[i][:3, :3], targets[i][:3, 3]))).vector
                twist = config['tool_gain'] * error
                for section, key in ((slice(0, 3), 'max_linear_speed'), (slice(3, 6), 'max_angular_speed')):
                    norm = np.linalg.norm(twist[section])
                    twist[section] *= min(1., config[key] / max(norm, 1e-12))
                jac = pin.getFrameJacobian(geometry.model, geometry.data, frame, pin.ReferenceFrame.LOCAL)
                rows.append(self.task_scale[:, None] * jac[:, indices])
                task.append(self.task_scale * twist)
        jacobian, twist = np.vstack(rows), np.concatenate(task)
        gap, weight = config['limit_avoidance_margin'], math.sqrt(config['limit_avoidance_weight'])
        diagonal = np.eye(len(ref))
        penalties = [weight * np.clip(1. - upper_gap / gap, 0., 1.)[:, None] * diagonal,
                     -weight * np.clip(1. - lower_gap / gap, 0., 1.)[:, None] * diagonal]
        geometry.place(measured)
        measured_endpoints = np.array([geometry.data.oMf[frame].translation.copy() for frame in self.frames])
        activation, minimum = config['clearance_activation_m'], config['clearance_target_m']
        clearance_rows, distance = geometry.clearance(indices, activation, minimum)
        if clearance_rows:
            penalties.append(math.sqrt(config['clearance_weight']) * np.asarray(clearance_rows))
        cad_gradients = []
        clearance_limits = None
        if self.cad_clearance is not None:
            self.cad_clearance.place(measured)
            cad_gradients, cad_distance = self.cad_clearance.clearance_gradients(indices, activation)
            distance = min(distance, cad_distance)
            if cad_gradients:
                cad_range = activation - self.cad_clearance_target
                cad_rows = [min(1., (activation - pair_distance) / cad_range) * row
                            for pair_distance, row in cad_gradients]
                penalties.append(self.cad_scale * np.asarray(cad_rows))
                distances, closing_rows = zip(*cad_gradients)
                limits = config['damper_gain'] * np.maximum(0., np.asarray(distances) - self.cad_clearance_target)
                clearance_limits = (np.asarray(closing_rows), limits)
        nominal = config['posture_gain'] * (np.array([posture[n] for n in self.names]) - ref)
        rate = solve_velocity(jacobian, twist, nominal, np.column_stack((low, high)), np.vstack(penalties),
                              config['regularization'], config['posture_weight'], clearance_limits=clearance_limits,
                              posture_nullspace_damping=self.posture_nullspace_damping)
        magnitude = np.linalg.norm(twist)
        progress = float((jacobian @ rate) @ twist / max(magnitude ** 2, 1e-12))
        limited = magnitude > .02 and progress < .10
        diagnostic = dict(nearest_clearance_m=distance, clearance_pairs=len(clearance_rows) + len(cad_gradients),
                          task_progress=progress, measured_endpoints=measured_endpoints)
        return ref + dt * rate, poses, diagnostic, limited


class TeleopCollisionGuard:
    def __init__(self, urdf, config, profile):
        self.geometry = TeleopGeometry(urdf, Path(urdf).parent / config['collision_urdf'])
        self.names = tuple(n for group in config['resource_groups'] for n in profile.groups[group])
        self.indices = [self.geometry.joints[n] for n in self.names]
        self.config = config
        self.profile = profile
        self.latest_clear = None

    def _check(self, q, deadline, recovery):
        if time.monotonic() >= deadline:
            raise CollisionCheckTimeout('DEXBOT2_COLLISION_CHECK_TIMEOUT')
        contacts = self.geometry.contacts(q, depths=recovery is not None)
        if time.monotonic() >= deadline:
            raise CollisionCheckTimeout('DEXBOT2_COLLISION_CHECK_TIMEOUT')
        if recovery is not None:
            recovery.observe(dict(zip(self.names, q[self.indices])), contacts)
        elif contacts:
            raise SelfCollision(contacts)

    def _path(self, measured, reference, target, preview, deadline, recovery=None):
        step = (self.config['collision_recovery']['joint_sample_step_rad'] if recovery else
                self.config['collision_joint_step_rad'])
        q = measured.copy()
        start = measured[self.indices]
        goal = np.array([target[n] for n in self.names])
        if recovery is None:
            # Reject an invalid endpoint before spending the budget on a long curve.
            q[self.indices] = goal
            self._check(q, deadline, None)
        segment, switch = preview(target) if preview else (None, 0.)
        switch = max(segment.start, switch) if segment else switch
        initial = np.asarray(segment.sample(switch).q) if segment else np.array([reference[n] for n in self.names])
        count = max(1, math.ceil(np.max(np.abs(initial - start)) / step))
        for part in range(1, count + 1):
            q[self.indices] = start + part / count * (initial - start)
            self._check(q, deadline, recovery)
        if segment is None:
            count = max(1, math.ceil(np.max(np.abs(goal - initial)) / step))
            points = (initial + i / count * (goal - initial) for i in range(1, count + 1))
        else:
            points = self._segment_points(segment, switch, step)
        for point in points:
            q[self.indices] = point
            self._check(q, deadline, recovery)

    @staticmethod
    def _segment_points(segment, switch, step):
        for start, duration, source_duration, _, controls in segment.describe():
            begin, end = max(start, switch), start + duration
            if begin >= end:
                continue
            # The derivative is a Bernstein curve, bounded by its control points.
            speed = max((len(axis) - 1) * np.max(np.abs(np.diff(axis))) / (source_duration or duration)
                        for axis in controls)
            count = max(1, math.ceil((end - begin) * speed / step))
            for i in range(1, count + 1):
                yield segment.sample(begin + i / count * (end - begin)).q

    def admit(self, feedback, reference, target, preview, deadline):
        measured = self.geometry.vector(feedback)
        self._check(measured, deadline, None)
        self.latest_clear = {n: feedback[n] for n in self.names}
        reason = ''
        for scale in (1., .5, .25, .125, .0625, .03125, 0.):
            candidate = {n: reference[n] + scale * (target[n] - reference[n]) for n in self.names}
            try:
                self._path(measured, reference, candidate, preview, deadline)
            except SelfCollision as exc:
                reason = reason or str(exc)
            else:
                return candidate, scale, reason
        return None, 0., reason

    def recover(self, feedback, reference, preview, deadline):
        from bindu_kinematics.tool_geometry import InitialSelfCollisionRecovery

        if self.latest_clear is None:
            raise ValueError('DEXBOT2_RECOVERY_NO_CLEAR_REFERENCE')
        config = self.config['collision_recovery']
        policy = InitialSelfCollisionRecovery(config)
        measured = self.geometry.vector(feedback)
        self._check(measured, deadline, policy)
        contacts = dict(policy.initial_contacts)
        delta = {n: self.latest_clear[n] - feedback[n] for n in self.names}
        distance = max(abs(d) for d in delta.values())
        fraction = min(1., config['max_exit_joint_travel_rad'] / max(distance, 1e-12))
        target = {n: feedback[n] + fraction * delta[n] for n in self.names}
        self._path(measured, reference, target, preview, deadline, policy)
        policy.report()
        return target, contacts


def _init_solver(urdf, config, profile):
    global _solver
    _solver = TeleopSolver(urdf, config, profile)


def _solve(*args):
    return _solver.solve(*args)


def _warmup(feedback, reference, period):
    _, poses, _, _ = _solver.solve(feedback, reference, None, 0, period, reference)
    poses[:, 0, 3] += .001
    _solver.solve(feedback, reference, poses, 3, period, reference)


class Dexbot2BimanualTeleop:
    def __init__(self, robot, *, simulation=False):
        from bindu_teleoperation.independent_session import IndependentArmsSession

        self.config = json.loads(robot.tool_config.read_text())
        positive = ('clearance_activation_m', 'limit_avoidance_margin', 'damper_gain',
                    'regularization', 'collision_joint_step_rad')
        nonnegative = ('clearance_target_m', 'clearance_weight', 'limit_avoidance_weight',
                       'posture_reference_margin_rad', 'posture_weight')
        if (any(not math.isfinite(self.config[key]) or self.config[key] <= 0. for key in positive)
                or any(not math.isfinite(self.config[key]) or self.config[key] < 0. for key in nonnegative)
                or self.config['clearance_target_m'] >= self.config['clearance_activation_m']):
            raise ValueError('DEXBOT2_TELEOP_PENALTY_CONFIG')
        self.profile = robot.profile
        self.simulation = simulation
        self.guard = TeleopCollisionGuard(robot.urdf, self.config, robot.profile)
        self.posture_reference = self.config.get('posture_reference', {})
        if (not isinstance(self.posture_reference, dict) or
                self.posture_reference.keys() - set(self.guard.names) or
                any(type(value) not in (float, int) or
                    not self.profile.limits[name][0] <= value <= self.profile.limits[name][1]
                    for name, value in self.posture_reference.items())):
            raise ValueError('DEXBOT2_TELEOP_POSTURE_REFERENCE')
        self.session_type = IndependentArmsSession
        self.worker = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'),
                                          initializer=_init_solver, initargs=(robot.urdf, self.config, robot.profile))
        self.frames = {}
        self.future = None
        self.warm = False
        self.collision_latched = False
        self.reset()

    def reset(self, now=0.):
        self.session = self.session_type(self.config, 0, now)
        self.status = {}
        self.posture = None
        self.last_measured = None
        self.limited_since = None
        # A running numerical request remains owned by its old session.

    def _fresh(self, now, feedback):
        return (feedback is not None and feedback.positions is not None
                and 0 <= now - feedback.stamp <= self.config['feedback_max_age']
                and all(side in self.frames and
                        0 <= now - self.frames[side].stamp <= self.config['input_max_age']
                        for side in ('left', 'right')))

    def ready(self, now, feedback):
        if not self._fresh(now, feedback):
            return False
        if self.warm:
            return True
        if self.future is None:
            reference = {n: feedback.positions[n] for n in self.guard.names}
            self.future = self.worker.submit(_warmup, feedback.positions, reference, self.profile.control_period)
        elif self.future.done():
            self.future.result()
            self.future = None
            self.warm = True
        return self.warm

    def tick(self, execution, feedback, now, monotonic_now):
        if not self._fresh(now, feedback):
            raise ValueError('DEXBOT2_TELEOP_INPUT_OR_FEEDBACK_STALE')
        left, right = (self.frames[side] for side in ('left', 'right'))
        if left.seq != right.seq or min(left.stamp, right.stamp) <= self.session.selected_at:
            return  # The receiver publishes both sides sequentially.
        self.session.ingest(left, right, now)
        if self.posture is None:
            self.posture = {**execution.reference, **self.posture_reference}
        if self.future is not None and self.future.done():
            future, self.future = self.future, None
            values, poses, diagnostic, limited = future.result()
            identity, generation, epoch, reference, stamp, request_expiry = self.request
            expiry = min(request_expiry, left.stamp + self.config['input_max_age'],
                         right.stamp + self.config['input_max_age'])
            if (identity == self.session.identity and generation == self.session.grasp_generation
                    and epoch == execution.active_epoch and now < expiry):
                if self.session.mode == 'follow' and self.session.target is None:
                    self.session.capture(poses)
                target = dict(zip(self.guard.names, map(float, values)))
                deadline = min(monotonic_now + expiry - now, monotonic_now + self.profile.control_period)
                candidate, scale, reason = self.guard.admit(
                    feedback.positions, reference, target, execution.preview_teleop(now),
                    deadline)
                if candidate is None or (scale == 0. and reason and not self.simulation):
                    raise TeleopPathBlocked('DEXBOT2_TELEOP_COLLISION_BLOCKED:' + reason)
                if execution.submit_teleop(epoch, candidate, stamp, expiry, now, time.monotonic(),
                                           reuse_observation=self.simulation):
                    self._report(diagnostic, limited, scale, reason, now if self.simulation else stamp)
        stamp = max(left.stamp, right.stamp)
        tracking = self.simulation and self.session.mode == 'follow'
        if self.future is None and (stamp > execution.last_observed or
                                    (tracking and stamp == execution.last_observed)):
            reference = dict(execution.reference)
            expiry = stamp + self.config['command_max_age']
            if self.simulation:
                expiry = min(expiry, min(left.stamp, right.stamp) + self.config['input_max_age'])
            self.request = (self.session.identity, self.session.grasp_generation, execution.active_epoch,
                            reference, stamp, expiry)
            self.future = self.worker.submit(_solve, dict(feedback.positions), reference, self.session.target,
                                             self.session.active_mask, self.profile.control_period, self.posture)

    def close(self):
        self.worker.shutdown(wait=False, cancel_futures=True)

    def _report(self, diagnostic, limited, scale, reason, stamp):
        positions = diagnostic.pop('measured_endpoints', None)
        speed = None
        if positions is not None and self.last_measured is not None:
            previous_stamp, previous = self.last_measured
            delta = self.session.target[:, :3, 3] - previous
            distance = np.linalg.norm(delta, axis=1)
            active = np.array([bool(self.session.active_mask & 1), bool(self.session.active_mask & 2)])
            moving = active & (distance > .01)
            if np.any(moving) and stamp > previous_stamp:
                rates = np.sum((positions - previous) * delta, axis=1) / np.maximum(distance, 1e-8)
                speed = float(np.min(rates[moving]) / (stamp - previous_stamp))
        self.last_measured = (stamp, positions) if positions is not None else None
        if limited and speed is not None and speed < .005:
            self.limited_since = stamp if self.limited_since is None else self.limited_since
        else:
            self.limited_since = None
        self.status = dict(diagnostic, geometry_scale=scale, reason=reason, measured_progress_m_s=speed,
                           motion_limited=scale < 1. or (self.limited_since is not None
                                                        and stamp - self.limited_since >= .25))
