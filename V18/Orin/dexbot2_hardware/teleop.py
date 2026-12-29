"""Fixed-base dual-arm velocity QP and the Dexbot-2 collision model."""

from concurrent.futures import ProcessPoolExecutor
from copy import copy
from dataclasses import dataclass, replace
from functools import lru_cache
from itertools import combinations, product
import json
import math
import multiprocessing
from pathlib import Path
import time
from . import timing_trace
from .timing_trace import mark
from .position_loop import close_position_loop
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import Bounds, LinearConstraint, minimize


class SelfCollision(ValueError):
    def __init__(self, contacts):
        self.contacts = contacts
        super().__init__('DEXBOT2_SELF_COLLISION:' + '/'.join(next(iter(contacts))))


class CollisionCheckTimeout(TimeoutError):
    pass


class HomeBlocked(ValueError):
    """Only raised after the guard has approved a zero-step alternative."""


class TeleopPathBlocked(ValueError):
    pass


class TeleopGeometry:
    def __init__(self, urdf, collision_model, link_pairs=None):
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.data = self.model.createData()
        self.joints = {name: self.model.joints[i].idx_q for i, name in enumerate(self.model.names) if i}
        # Pinocchio enumerates only scalar revolute joints in this model.
        if tuple(self.joints.values()) != tuple(range(self.model.nq)):
            raise ValueError('DEXBOT2_TELEOP_MODEL_LAYOUT')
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
        self._aabb = None
        self._guard_work = None
        self._contacts = lru_cache(maxsize=256)(self._compute_contacts)

    def enable_aabb_pruning(self, *, cad_pairs=None, exact_gap=0.):
        """Cull only geometries whose conservative world bounds are separated."""
        # QP: use the configured link pairs for full CAD distances. Other
        # pairs still contribute constraints via enclosing convex hulls.
        # When a hull reaches the target gap, resolve it on the actual mesh.
        self._cad_exact = None
        self._exact_gap = exact_gap + 1.e-5
        if cad_pairs is not None:
            priority = {frozenset(pair) for pair in cad_pairs}
            links = [frozenset(pair) for _, _, pair in self.pairs]
            if not priority <= set(links):
                raise ValueError('DEXBOT2_CAD_CLEARANCE_PAIR')
            self._cad_exact = frozenset(i for i,pair in enumerate(links) if pair in priority)
        try:
            if not callable(getattr(self.pin, 'computeCollision', None)):
                return
            bounds = []
            for obj in self.geometry.geometryObjects:
                obj.geometry.computeLocalAABB()
                box = obj.geometry.aabb_local
                bounds.append((np.array(box.min_, copy=True), np.array(box.max_, copy=True)))
            margins = np.array([r.security_margin for r in self.geometry_data.collisionRequests])
        except (AttributeError, NotImplementedError):
            return  # Older bindings retain the full exact check.
        lower, upper = np.asarray(bounds).transpose(1, 0, 2)
        if not (np.isfinite(lower).all() and np.isfinite(upper).all()
                and (lower <= upper).all() and np.isfinite(margins).all()):
            return
        left, right = np.array([(a, b) for a, b, _ in self.pairs]).T
        # Include configured collision margins and a numerical tolerance.
        padding = np.maximum(0., margins)[:, None] + 1e-8
        self._pair_padding = padding[:, 0].tolist()
        self._radii = np.linalg.norm(np.maximum(abs(lower),abs(upper)),axis=1)
        self._aabb = ((lower + upper) * .5, (upper - lower) * .5, left, right, padding)

        # One outer convex hull per CAD mesh, same joints and placements.
        # Keep the original mesh and all contact data separate.
        self.outer = self.pin.GeometryModel(self.geometry)
        for obj in self.outer.geometryObjects:
            mesh = obj.geometry
            if hasattr(mesh, 'buildConvexHull'):
                mesh.buildConvexHull(True, 'Qt')
                obj.geometry = mesh.convex
        self.outer_data = self.pin.GeometryData(self.outer)
        # Bound the motion of every point of each rigid geometry. At a revolute
        # joint its lever arm is at most the sum of downstream offsets plus
        # the local mesh radius. Unsupported kinematics use per-pose AABBs.
        self._window = None
        self._reach = self._motion_bounds()
        self._pair_cache = {}
        self._shin_tests = {}
        self._shin_vertices = {}
        for i, (a, b, links) in enumerate(self.pairs):
            if (links[0] == 'xiaotui_Link' and links[1] in ('right_hand', 'left_hand')
                    and margins[i] == 0.):
                self._prepare_shin_test(i, self.geometry.geometryObjects, a, b)
        self.dependent = None
        if self._reach is not None:
            # A common ancestor moves both objects by the same rigid transform.
            # Its rotation cancels from relative distance and boolean contact.
            a, b = self._reach[left], self._reach[right]
            self._relative_reach = np.where((a > 0) & (b > 0), 0., a+b)
            # The cylinder and two end spheres of an arm link move together.
            # Group by relative joint chain, not by geometry primitive. The
            # largest lever for each axis bounds every pair in the group.
            self.dependent = self._relative_reach > 0
            axes, inverse = np.unique(self.dependent, axis=0, return_inverse=True)
            self._group = inverse.ravel()
            self._group_reach = np.zeros(axes.shape)
            np.maximum.at(self._group_reach, self._group, self._relative_reach)
            self._dependencies = [np.flatnonzero(row) for row in axes]

    def _prepare_shin_test(self, i, objects, a, b):
        # A point of a shin triangle strictly inside the convex hand is a
        # positive collision proof only. Never use it to certify clearance.
        from scipy.spatial import ConvexHull, QhullError
        shin, hand = objects[a].geometry, objects[b].geometry
        if not (Path(objects[b].meshPath).stem.endswith('_hull') and
                callable(getattr(hand, 'points', None)) and hasattr(hand, 'num_points') and
                hasattr(shin, 'num_tris') and callable(getattr(shin, 'tri_indices', None))
                and callable(getattr(shin, 'vertices', None))):
            return
        try:
            planes = ConvexHull(hand.points()).equations
            vertices = np.array(shin.vertices(), copy=True)
            if vertices.ndim == 2 and vertices.shape[1] == 3 and np.isfinite(planes).all():
                self._shin_tests[i] = (shin, vertices, planes[:,:3].copy(), -planes[:,3]-1.e-6)
        except (AttributeError, TypeError, ValueError, QhullError):
            return  # Unsupported model/binding: retain the exact mesh path.

    def _shin_hit(self, i, data):
        shin, vertices, normals, bounds = self._shin_tests[i]
        a, b, _ = self.pairs[i]
        pose = data.oMg[b].inverse() * data.oMg[a]
        witness = self._shin_vertices.get(i)
        if witness is not None and np.all(normals @ (pose.rotation @ witness + pose.translation) < bounds):
            return True
        hit = self.pin.computeCollision(self.geometry, data, i)
        if hit:
            for c in data.collisionResults[i].getContacts():
                if not 0 <= getattr(c, 'b1', -1) < shin.num_tris:
                    continue
                tri = shin.tri_indices(c.b1)
                for j in range(3):
                    vertex = vertices[tri[j]]
                    if np.all(normals @ (pose.rotation @ vertex + pose.translation) < bounds):
                        self._shin_vertices[i] = vertex
                        return True
        return hit

    def _motion_bounds(self):
        model = self.model
        revolute = {'JointModelRX','JointModelRY','JointModelRZ','JointModelRevoluteUnaligned'}
        if any(model.joints[i].shortname() not in revolute for i in range(1,model.njoints)):
            return None
        reach = np.zeros((len(self._radii), model.nq))
        for k, obj in enumerate(self.geometry.geometryObjects):
            radius = self._radii[k] + np.linalg.norm(obj.placement.translation)
            j = obj.parentJoint
            while j:
                reach[k,model.joints[j].idx_q] = radius
                radius += np.linalg.norm(model.jointPlacements[j].translation)
                j = model.parents[j]
        return reach if np.isfinite(reach).all() else None

    def _candidates(self, q):
        if self._reach is None:
            self.pin.updateGeometryPlacements(self.model, self.data, self.geometry, self.geometry_data, q)
            return self._nearby(0.), True
        # Subtract a bound on relative travel at every new pose, including
        # reversals and jumps between different branches of a proposed path.
        # Unresolved pairs remain in the exact detector at EVERY sample.
        placed = self._window is None
        if not placed:
            last, remaining, exact = self._window
            # Share motion, not clearance. A near sphere on a link must not
            # force distance queries for all its other component pairs.
            travel = self._group_reach @ np.abs(q-last)
            remaining = remaining - travel[self._group]
            ids = (~(remaining > 0.)).nonzero()[0]
            if not ids.size:
                self._window = q.copy(), remaining, exact
                return exact, False
            # Rebuilding boxes is cheaper for large jumps. Cost cutoff only.
            placed = ids.size > 32
        if placed:
            self.pin.updateGeometryPlacements(self.model, self.data, self.geometry, self.geometry_data, q)
            remaining = self._box_gaps()
            ids = (~(remaining > 0.)).nonzero()[0].tolist()
            active = set()
        else:
            ids = ids.tolist()
            active = set(exact).difference(ids)
        if ids:
            if self._guard_work is not None:
                self._guard_work['hull_queries'] += len(ids)
            if placed:
                self.pin.updateGeometryPlacements(self.model, self.data, self.outer, self.outer_data)
            else:
                self.pin.updateGeometryPlacements(self.model, self.data, self.outer, self.outer_data, q)
            query, outer, data = self.pin.computeDistance, self.outer, self.outer_data
            padding = self._pair_padding
            for i in ids:
                distance = query(outer, data, i).min_distance
                gap = distance - padding[i] - 1.e-5
                if not math.isfinite(gap) or gap <= 0.:
                    active.add(i)
                    gap = .01  # Refresh classification after 1 cm, never skip the exact test.
                remaining[i] = gap
        exact = tuple(sorted(active))
        self._window = q.copy(), remaining, exact
        return exact, placed

    def _box_gaps(self):
        if self._guard_work is not None:
            self._guard_work['box_scans'] += 1
        centers, extents, left, right, padding = self._aabb
        data = self.geometry_data
        # Indexed access avoids copying the entire placement vector on each
        # iteration in some Pinocchio Python bindings.
        poses = data.oMg
        transforms = np.array([poses[i].homogeneous for i in range(len(poses))])
        rotations, translations = transforms[:, :3, :3], transforms[:, :3, 3]
        world_centers = np.einsum('nij,nj->ni', rotations, centers) + translations
        world_extents = np.einsum('nij,nj->ni', np.abs(rotations), extents)
        # The indices are nonnegative positions in the geometry array.
        gap = np.abs(world_centers.take(left, axis=0) - world_centers.take(right, axis=0))
        span = world_extents.take(left, axis=0) + world_extents.take(right, axis=0) + padding
        delta = gap - span
        gaps = np.maximum(np.maximum(delta[:,0], delta[:,1]), delta[:,2])
        gaps[~np.isfinite(gaps)] = 0.
        return gaps

    def _nearby(self, margin):
        if self._aabb is None:
            return range(len(self.pairs))
        return np.flatnonzero(self._box_gaps() <= margin).tolist()

    def _aabb_contacts(self, q):
        data = self.geometry_data
        candidates, placed = self._candidates(q)
        if self._guard_work is not None:
            self._guard_work['uncached_poses'] += 1
            self._guard_work['narrow_candidates'] += len(candidates)
        hits = {}
        for i in candidates:
            key = q.take(self._dependencies[self._group[i]]).tobytes() if self._reach is not None else None
            prev = self._pair_cache.get(i)
            if key is not None and prev is not None and key == prev[0]:
                hit = prev[1]
            else:
                if not placed:
                    self.pin.updateGeometryPlacements(self.model, self.data, self.geometry, data, q)
                    placed = True
                hit = (self._shin_hit(i, data) if i in self._shin_tests else
                       self.pin.computeCollision(self.geometry, data, i))
                self._pair_cache[i] = key,hit
            if hit:
                hits[self.pairs[i][2]] = 0.
        return hits

    def vector(self, positions):
        q = np.array([positions[name] for name in self.joints], dtype=float)
        if not np.isfinite(q).all():
            raise ValueError('DEXBOT2_TELEOP_FEEDBACK_NONFINITE')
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
        if not depths and self._aabb is not None:
            return self._aabb_contacts(q)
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

    def closing_row(self, active, pair, normal, a, b):
        # Positive means approaching. Include the passive knee linkage.
        left, right = pair
        row = normal @ (self.point_jacobian(self.links[left], a) -
                        self.point_jacobian(self.links[right], b))
        if 'datui_joint' in self.joints and self.joints['datui_joint'] in active:
            row[self.joints['datui_joint']] -= .5 * row[self.joints['xiaotui_joint']]
        return row[active]

    def contact_rows(self, active, indices):
        # Call after place(). Use the same world normal convention as distance queries.
        data = self.contact_data
        self.pin.updateGeometryPlacements(self.model, self.data, self.geometry, data)
        found = set()
        rows = []
        for i in indices:
            if not self.pin.computeCollision(self.geometry, data, i):
                continue
            pair = self.pairs[i][2]
            contacts = data.collisionResults[i].getContacts()
            if len(contacts) == 0:
                raise TeleopPathBlocked('DEXBOT2_CONTACT_DATA_MISSING')
            found.add(pair)
            normals = np.asarray([c.normal for c in contacts])
            points = np.asarray([c.pos for c in contacts])
            if (not np.isfinite(normals).all() or not np.isfinite(points).all()
                    or not np.all(np.any(normals, axis=1))):
                raise TeleopPathBlocked('DEXBOT2_CONTACT_DATA_INVALID')
            left,right = (self.pin.getFrameJacobian(self.model,self.data,self.links[link],
                           self.pin.ReferenceFrame.WORLD) for link in pair)
            block = np.hstack((normals,np.cross(points,normals))) @ (left-right)
            if 'datui_joint' in self.joints and self.joints['datui_joint'] in active:
                block[:,self.joints['datui_joint']] -= .5 * block[:,self.joints['xiaotui_joint']]
            rows.extend(block[:,active])
        return rows, found

    def clearance_gradients(self, active, activation, *, contact=False, moving=None):
        gradients = []
        touching = []
        hazard = math.inf
        # Pinocchio WORLD twists are at the world origin. At x the normal
        # velocity is n.v + (x cross n).omega. Reuse each link's twist.
        jac = {}
        if self._aabb is not None:
            self.pin.updateGeometryPlacements(self.model, self.data, self.outer, self.outer_data)
        for i in self._nearby(activation):
            left,right = self.pairs[i][2]
            if moving is not None and not moving[i]:
                continue
            if self._guard_work is not None:
                self._guard_work['clearance_queries'] += 1
            if self._aabb is None or (moving is None and (self._cad_exact is None or i in self._cad_exact)):
                result = self.pin.computeDistance(self.geometry, self.geometry_data, i)
            else:
                result = self.pin.computeDistance(self.outer, self.outer_data, i)
                if result.min_distance <= self._exact_gap or not math.isfinite(result.min_distance):
                    result = self.pin.computeDistance(self.geometry, self.geometry_data, i)
            distance = float(result.min_distance)
            if not math.isfinite(distance):
                raise ValueError('DEXBOT2_CLEARANCE_DISTANCE')
            hazard = min(hazard, distance)
            if contact and distance <= 1e-8:
                touching.append(i)
            if not 1e-8 < distance < activation:
                continue
            a,b = np.asarray(result.getNearestPoint1()),np.asarray(result.getNearestPoint2())
            delta = b-a
            length = np.linalg.norm(delta)
            if length <= 1e-8:
                continue
            for link in (left,right):
                if link not in jac:
                    jac[link] = self.pin.getFrameJacobian(self.model,self.data,self.links[link],self.pin.ReferenceFrame.WORLD)
            x,y,z = a
            u,v,w = delta/length
            # b-a is parallel to n, so both lever arms give the same cross product.
            row = np.array([u,v,w,y*w-z*v,z*u-x*w,x*v-y*u]) @ (jac[left]-jac[right])
            if 'datui_joint' in self.joints and self.joints['datui_joint'] in active:
                row[self.joints['datui_joint']] -= .5*row[self.joints['xiaotui_joint']]
            gradients.append((distance,row[active]))
        if touching:
            rows, _ = self.contact_rows(active, touching)
            gradients.extend((0., row) for row in rows if np.any(row))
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


def limit_clearance_speed(rate, low, high, rows, limits, *, tol=1e-9):
    """Limit closing speed while preserving motion tangent to the clearance surface."""
    for row, limit in zip(rows, limits):
        excess = row @ rate - limit
        if excess > tol:
            # Bound-active columns cannot absorb the correction. Remove
            # them before projecting the remaining normal component.
            for _ in range(len(rate)):
                free = ((row > 0.) & (rate > low)) | ((row < 0.) & (rate < high))
                normal = np.where(free, row, 0.)
                norm2 = normal @ normal
                if not norm2:
                    break
                rate = np.clip(rate - (excess / norm2) * normal, low, high)
                excess = row @ rate - limit
                if excess <= tol:
                    break
    # Multiple contacts may conflict. Only hold axes still closing a
    # violated contact, leaving unrelated motion and zero inputs intact.
    for _ in range(len(rate)):
        bad = (rows @ rate) > limits + tol
        if not np.any(bad):
            break
        keep = ~np.any(rows[bad] * rate > 0., axis=0)
        rate = np.where(keep, rate, 0.)
    return rate


def arm_limits(profile, names, config):
    lower, upper = np.array([profile.limits[n] for n in names]).T
    if config.get('body_controls', False):
        # S600 ipc_configure_limits intersects its URDF with the +/-120 degree envelope.
        cap = math.radians(120)
        for i, n in enumerate(names):
            if n.startswith(('left_joint', 'right_joint')):
                sign = 1 if n.startswith('left_') else -1
                bounds = {2: (-.2, 3.), 4: (-.7, 2.)}.get(int(n[-1]), (-cap, cap))
                a, b = sorted(sign * u for u in bounds)
                lower[i] = max(lower[i], -cap, a)
                upper[i] = min(upper[i], cap, b)
    return lower, upper


class TeleopSolver:
    def __init__(self, urdf, config, profile):
        self.config = config
        self.geometry = TeleopGeometry(urdf, Path(urdf).parent / config['clearance_urdf'], config['clearance_pairs'])
        cad_pairs = config.get('cad_clearance_pairs')
        self.cad_clearance = (TeleopGeometry(urdf, Path(urdf).parent / config['collision_urdf'])
                              if cad_pairs else None)
        cad_weight = config.get('cad_clearance_weight', config['clearance_weight'])
        if not math.isfinite(cad_weight) or cad_weight < 0.:
            raise ValueError('DEXBOT2_TELEOP_CAD_CLEARANCE_WEIGHT')
        self.cad_scale = math.sqrt(cad_weight)
        self.cad_clearance_target = config.get('cad_clearance_target_m', config['clearance_target_m'])
        if not 0. < self.cad_clearance_target < config['clearance_activation_m']:
            raise ValueError('DEXBOT2_TELEOP_CAD_CLEARANCE_TARGET')
        if self.cad_clearance is not None:
            self.cad_clearance.enable_aabb_pruning(cad_pairs=cad_pairs, exact_gap=self.cad_clearance_target)
        self.names = tuple(n for group in config['resource_groups'] for n in profile.groups[group])
        self.indices = np.array([self.geometry.joints[n] for n in self.names])
        self.side_active = np.array([name in profile.groups['left_arm'] for name in self.names])
        self.frames = [self.geometry.model.getFrameId(config[s + '_frame']) for s in ('left', 'right')]
        self.lower, self.upper = arm_limits(profile, self.names, config)
        self.speed = np.array([min(profile.max_speed, profile.speed(n)) for n in self.names])
        position_weight = config.get('position_task_weight', 1.)
        if not math.isfinite(position_weight) or position_weight <= 0.:
            raise ValueError('DEXBOT2_TELEOP_POSITION_TASK_WEIGHT')
        self.task_scale = np.array([math.sqrt(position_weight)] * 3 + [1.] * 3)
        self.posture_nullspace_damping = config.get('posture_nullspace_damping', 0.)
        if not math.isfinite(self.posture_nullspace_damping) or self.posture_nullspace_damping < 0.:
            raise ValueError('DEXBOT2_TELEOP_POSTURE_NULLSPACE_DAMPING')

    def solve(self, feedback, reference, targets, mask, dt, posture, regularizer=0.):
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
            cad_gradients, cad_distance = self.cad_clearance.clearance_gradients(indices, activation, contact=True)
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
        if not 0. <= regularizer <= 1.:
            raise ValueError('DEXBOT2_INVALID_SMOOTHING')
        # Isotropic velocity cost reduces redundant joint travel. No velocity
        # history, so a release or recapture cannot inherit a momentum term.
        rate = solve_velocity(jacobian, twist, nominal, np.column_stack((low, high)), np.vstack(penalties),
                              config['regularization'] + regularizer, config['posture_weight'],
                              clearance_limits=clearance_limits,
                              posture_nullspace_damping=self.posture_nullspace_damping)
        magnitude = np.linalg.norm(twist)
        progress = float((jacobian @ rate) @ twist / max(magnitude ** 2, 1e-12))
        limited = magnitude > .02 and progress < .10
        diagnostic = dict(nearest_clearance_m=distance, clearance_pairs=len(clearance_rows) + len(cad_gradients),
                          task_progress=progress, measured_endpoints=measured_endpoints)
        return ref + dt * rate, poses, diagnostic, limited


class TeleopCollisionGuard:
    shin_pairs = {('xiaotui_Link', side+'_hand'): side for side in ('left', 'right')}
    right_lift = {'right_joint2': -1., 'right_joint1': .4}

    def __init__(self, urdf, config, profile):
        self.geometry = TeleopGeometry(urdf, Path(urdf).parent / config['collision_urdf'])
        self.geometry.enable_aabb_pruning()
        self.contact_indices = {}
        for i, (_, _, pair) in enumerate(self.geometry.pairs):
            self.contact_indices.setdefault(pair, []).append(i)
        self.names = tuple(n for group in config['resource_groups'] for n in profile.groups[group])
        self.indices = [self.geometry.joints[n] for n in self.names]
        self.config = config
        self.profile = profile
        # Only a hand against the shin leaves the opposite arm independent.
        self.contact_arms = {
            frozenset(pair): (frozenset(profile.groups['right_arm' if side == 'left' else 'left_arm']),
                              profile.groups[side+'_arm'])
            for pair, side in self.shin_pairs.items()
        }
        self.latest_clear = None
        self.reset_escape()

    def reset_escape(self):
        self.live_pairs = None


    def _check(self, q, deadline, recovery, clear=None):
        if 'datui_joint' in self.names:
            q[self.geometry.joints['xiaotui_joint']] = -.5*q[self.geometry.joints['datui_joint']]
        # Per-admission memo of exact full vectors only. Never cache contact,
        # depth or recovery decisions. Always enforce the final time bound.
        if clear is not None:
            key = q.tobytes()
            if key in clear:
                return
        live = isinstance(deadline, StreamProgress)
        if live:
            # Bound a long scan without giving every point its own timer.
            if clear is None or len(clear) % 16 == 0:
                deadline.check(time.monotonic())
        elif time.monotonic() >= deadline:
            raise CollisionCheckTimeout('DEXBOT2_COLLISION_CHECK_TIMEOUT')
        contacts = self.geometry.contacts(q, depths=recovery is not None and not recovery.stream)
        if not live and time.monotonic() >= deadline:
            raise CollisionCheckTimeout('DEXBOT2_COLLISION_CHECK_TIMEOUT')
        if recovery is not None:
            recovery.observe(dict(zip(self.names, q[self.indices])), contacts)
        elif contacts:
            raise SelfCollision(contacts)
        elif clear is not None:
            clear.add(key)

    def _path(self, measured, reference, target, preview, deadline, recovery=None, *, clear=None,
              lagging=None, midpoint=False, point_reference=None):
        step = (self.config['collision_recovery']['joint_sample_step_rad'] if recovery else
                self.config['collision_joint_step_rad'])
        indices = np.asarray(self.indices)
        q = measured.copy()
        start = measured[indices]
        goal = np.array([target[n] for n in self.names])
        if recovery is None:
            # Reject an invalid endpoint before spending the budget on a long curve.
            q[indices] = goal
            self._check(q, deadline, None, clear)
        segment, switch = preview(target) if preview else (None, 0.)
        switch = max(segment.start, switch) if segment else switch
        initial = np.asarray(segment.sample(switch).q) if segment else np.array([reference[n] for n in self.names])
        delta = initial - start
        count = max(1, math.ceil(np.abs(delta).max() / step))
        if midpoint and segment is not None:
            count += count % 2
        for part in range(1, count + 1):
            q[indices] = start + part / count * delta
            # On the measured-to-RT chord only, a lagging RT pair may appear
            # once. Once seen, the usual no-reentry rule applies again.
            if lagging:
                recovery.contacts = recovery.contacts | dict.fromkeys(lagging, 0.)
            self._check(q, deadline, recovery, clear)
            if lagging:
                lagging.difference_update(recovery.contacts)
        if segment is not None:
            points = self._segment_points(segment, switch, step)
        else:
            points = self._line_points(initial, goal, step, midpoint)
        for point in points:
            q[indices] = point
            self._check(q, deadline, recovery, clear)

        if point_reference is not None and not (reference == target == point_reference):
            # One candidate, one sampling step. A spline never certifies a
            # straight chord. Only merge identical straight starts, and keep
            # recovery's ordered contact observations completely separate.
            checked = {goal.tobytes()}
            if segment is None:
                checked.add(initial.tobytes())
            if np.array_equal(initial, goal):
                checked.add(start.tobytes())
            for source in (reference, point_reference):
                origin = np.array([source[n] for n in self.names], dtype=float)
                q[indices] = origin
                self._check(q, deadline, None, clear)
                key = origin.tobytes()
                if key in checked:
                    continue
                checked.add(key)
                for point in self._line_points(origin, goal, step, False):
                    q[indices] = point
                    self._check(q, deadline, None, clear)

    @staticmethod
    def _line_points(start, goal, step, midpoint):
        delta = goal - start
        count = max(1, math.ceil(np.abs(delta).max() / step))
        if midpoint:
            count += count % 2
        for i in range(1, count + 1):
            yield start + i / count * delta

    @staticmethod
    def _segment_points(segment, switch, step):
        for start, duration, source_duration, _, controls in segment.describe():
            begin, end = max(start, switch), start + duration
            if begin >= end:
                continue
            # The derivative is a Bernstein curve, bounded by its control points.
            # Merge only equal-degree axes; preserve the exact speed and sampling bound.
            degree = len(controls[0]) - 1
            # Pinned RT segments have constant Bernstein controls. Equal
            # endpoints alone cannot prove that a spline stays at rest.
            if all(isinstance(axis, tuple) and axis.count(axis[0]) == len(axis) for axis in controls):
                speed = 0.
            elif all(len(axis) == degree + 1 for axis in controls):
                speed = degree * np.max(np.abs(np.diff(controls, axis=1))) / (source_duration or duration)
            else:
                speed = max((len(axis) - 1) * np.max(np.abs(np.diff(axis))) / (source_duration or duration)
                            for axis in controls)
            count = max(1, math.ceil((end - begin) * speed / step))
            for i in range(1, count + 1):
                yield segment.sample(begin + i / count * (end - begin)).q

    def _normal_limits(self, measured, reference, dt, actual=(), anchor=None, ref=(), target=None):
        """Each relative normal constrains only the closing part of the step."""
        if not math.isfinite(dt) or dt < 0:
            raise ValueError('DEXBOT2_INVALID_RETREAT_TARGET')
        geom = self.geometry
        geom.place(measured)
        # A step projected inside its original coordinate box cannot recruit
        # stationary joints. Unaffected pairs still undergo all path tests.
        moving = None
        if target is not None and getattr(geom, 'dependent', None) is not None:
            axes = [j for j,n in zip(self.indices,self.names) if target[n] != reference[n]]
            if self.geometry.joints.get('datui_joint') in axes:
                axes.append(geom.joints['xiaotui_joint'])
            moving = np.any(geom.dependent[:,axes], axis=1)
        nearby, _ = geom.clearance_gradients(self.indices,self.config['clearance_activation_m'], moving=moving)
        lead = np.array([reference[n] for n in self.names])-measured[self.indices]
        gain = min(1.,self.config['damper_gain']*dt)
        gap = self.config.get('cad_clearance_target_m',self.config['clearance_target_m'])
        bounds = [(row, gain*max(0., distance-gap-max(0.,row @ lead)))
                  for distance,row in nearby]
        for pose,pairs in ((measured,actual),(anchor,ref)):
            if not pairs:
                continue
            if pose is not measured:
                geom.place(pose)
            if moving is not None:
                pairs = [pair for pair in pairs if any(moving[i] for i in self.contact_indices[pair])]
                if not pairs:
                    continue
            indices = (i for pair in pairs for i in self.contact_indices[pair])
            rows, found = geom.contact_rows(self.indices,indices)
            if found != set(pairs):
                raise TeleopPathBlocked('DEXBOT2_CONTACT_DATA_MISSING')
            bounds.extend((row,0.) for row in rows)
        if not bounds:
            return None
        rows, limits = map(np.asarray, zip(*bounds))
        if not np.isfinite(rows).all() or not np.isfinite(limits).all():
            raise TeleopPathBlocked('DEXBOT2_CONTACT_DATA_INVALID')
        return rows, limits

    def _limit_step(self, origin, target, constraints):
        if constraints is None:
            return target, 1.
        rows, limits = constraints
        step = np.array([target[n]-origin[n] for n in self.names])
        if not np.isfinite(step).all():
            raise ValueError('DEXBOT2_INVALID_RETREAT_TARGET')
        if np.all(rows @ step <= limits + 1.e-12):
            return target, 1.
        # Project within the requested orthant. No new, reversed or enlarged motion.
        low, high = np.minimum(step,0.), np.maximum(step,0.)
        allowed = limit_clearance_speed(step,low,high,rows,limits,tol=1.e-12)
        if not np.isfinite(allowed).all() or np.any(rows @ allowed > limits + 1.e-12):
            return dict(origin), 0.
        scale = float(np.linalg.norm(allowed)/np.linalg.norm(step))
        return {n:origin[n]+d for n,d in zip(self.names,allowed)}, scale

    def _contact_path(self, feedback, reference, target, preview, deadline, retreat, collision, lift, assist_speed):
        """Constrain current contacts. Only compare samples along the path being checked."""
        from bindu_kinematics.tool_geometry import InitialSelfCollisionRecovery
        rt, requested, dt = retreat
        actual = set(collision.contacts) if collision else set()
        if collision is None:
            collision = TeleopPathBlocked('DEXBOT2_TELEOP_COLLISION_BLOCKED:handover')
        cfg = self.config['collision_recovery']
        measured = self.geometry.vector(feedback)
        if not rt or any(not math.isfinite(rt.get(n,math.nan)) for n in self.names):
            raise collision
        hold = {n:rt[n] for n in self.names}
        if any(not self.profile.limits[n][0]<=hold[n]<=self.profile.limits[n][1] for n in self.names):
            raise collision
        # Use the same measured-to-RT path at takeover and during teleoperation.
        anchor = measured.copy()
        anchor[self.indices] = [hold[n] for n in self.names]
        if 'datui_joint' in self.names:
            j, k = self.geometry.joints['xiaotui_joint'], self.geometry.joints['datui_joint']
            measured[j], anchor[j] = -.5*measured[k], -.5*anchor[k]
        # Snapshot for reporting and handover, never a cross-frame allowlist.
        ref = self.geometry.contacts(anchor, depths=False).keys()
        live = {('feedback', pair) for pair in actual} | {('rt', pair) for pair in ref}
        try:
            policy = InitialSelfCollisionRecovery(cfg, stream=True)
            self._check(measured,deadline,policy)
            if set(policy.initial_contacts) != actual:
                raise collision
            test = copy(policy)
            # A reference-only pair at takeover has no prior history.
            lagging = ref - actual if self.live_pairs is not None else None
            self._path(measured,hold,hold,preview.pinned,deadline,policy,lagging=lagging)
        except ValueError as exc:
            if isinstance(exc,SelfCollision):raise
            raise collision from exc
        self.live_pairs = live
        pending = actual | set(ref)
        if not pending:
            return None
        reason = 'DEXBOT2_RETREAT_ONLY:' + '/'.join(next(iter(pending)))
        if lift and pending <= self.shin_pairs.keys():
            # Only move hands still touching in BOTH current poses. An arm
            # that cleared while the solve ran must keep its exact RT hold.
            reference = hold
            target = {n: q for pair in actual & ref for n, q in lift.get(pair, {}).items()}
            requested = target.keys()
        if not requested or dt == 0.:
            deadline.check(time.monotonic())
            return hold, 1. if not requested else 0., reason
        arms = self.contact_arms.get(frozenset(next(iter(pending)))) if len(pending) == 1 else None
        free = arms[0].intersection(requested) if arms else frozenset()
        delta = {n:target[n]-reference[n] if n in requested and n not in free else 0.
                 for n in self.names}
        length = max(map(abs,delta.values()))
        if not math.isfinite(dt) or dt < 0 or not all(math.isfinite(target[n]) for n in requested):
            raise ValueError('DEXBOT2_INVALID_RETREAT_TARGET')
        trial = hold.copy()
        scale = 0.
        if length:
            # Use ordinary per-axis rates. _path subdivides the full move
            # at joint_sample_step_rad without clipping the commanded step.
            interval = min(.1, dt)
            scale = min(1., min(interval * min(self.profile.max_speed, self.profile.speed(n)) / abs(d)
                                for n,d in delta.items() if d))
            trial.update({n:hold[n]+scale*delta[n] for n in self.names})

        trial.update({n:target[n] for n in free})
        if trial == hold:
            deadline.check(time.monotonic())
            return hold, 0., reason
        constraints = self._normal_limits(measured,hold,dt,actual,anchor,ref,trial)
        trial, factor = self._limit_step(hold,trial,constraints)

        def permits(candidate):
            # Check both full-body paths. Start the second from feedback, with
            # the same commanded increment on the restricted joints.
            measured_goal = {n:candidate[n] if n in free else measured[i]+(candidate[n]-hold[n])
                             for n,i in zip(self.names,self.indices)}
            for goal in (candidate,measured_goal):
                if any(not self.profile.limits[n][0]<=v<=self.profile.limits[n][1]
                       for n,v in goal.items()):
                    return False
            try:
                self._path(anchor,hold,candidate,preview.pinned,deadline,copy(policy),midpoint=True)
                origin = dict(zip(self.names,measured[self.indices]))
                self._path(measured,origin,measured_goal,None,deadline,copy(test),midpoint=True)
            except ValueError as exc:
                if str(exc) != 'PREPARE_RECOVERY_NEW_CONTACT':
                    raise
                return False
            deadline.check(time.monotonic())
            return True

        # A pure outward J2 request can close some right hand/shin normals.
        # Try the takeover direction only while the operator asks to move out.
        pair = ('xiaotui_Link', 'right_hand')
        if (lift is None and assist_speed > 0. and pending <= self.shin_pairs.keys()
                and pair in actual and pair in ref and delta['right_joint2'] < 0.
                and trial['right_joint2'] == hold['right_joint2'] and delta['right_joint1'] == 0.
                and all(abs(hold[n]-feedback[n]) < cfg['max_exit_joint_travel_rad'] for n in self.right_lift)):
            step = min(-delta['right_joint2'] * scale,
                       min(dt, self.profile.control_period) * min(cfg['max_joint_speed_rad_s'], assist_speed))
            assisted = trial.copy()
            assisted.update({n: hold[n] + ratio * step for n, ratio in self.right_lift.items()})
            # J1 changes the set of moving geometry. Recompute the constraints
            # and require the whole coupled step, never an isolated J1 motion.
            limits = self._normal_limits(measured,hold,dt,actual,anchor,ref,assisted)
            checked, _ = self._limit_step(hold,assisted,limits)
            if checked == assisted and permits(assisted):
                return assisted, step / -delta['right_joint2'], reason
        if trial == hold:
            deadline.check(time.monotonic())
            return hold, 0., reason
        if permits(trial):
            return trial, factor * (scale if length else 1.), reason
        if free and length:
            # If the partner is also blocked, try the touching arm alone.
            # Holding other axes changes relative motion. Recheck both paths.
            for arm, rate_scale in zip(arms, (1., scale)):
                single = {n:trial[n] if n in arm else hold[n] for n in self.names}
                if single == hold or single == trial:
                    continue
                single, factor = self._limit_step(hold,single,constraints)
                if single != hold and permits(single):
                    return single, factor * rate_scale, reason
        deadline.check(time.monotonic())
        return hold,0.,reason

    def admit(self, feedback, reference, target, preview, deadline, *, exact=False, point_reference=None,
              clear=None, retreat=None, lift=None, assist_speed=math.inf):
        measured = self.geometry.vector(feedback)
        if clear is None:
            clear = set()
        collision = None
        try:
            self._check(measured, deadline, None, clear)
        except SelfCollision as exc:
            if retreat is None or not isinstance(deadline,StreamProgress) or not hasattr(preview,'pinned'):
                raise
            collision = exc
        if collision or (retreat is not None and self.live_pairs):
            result = self._contact_path(feedback,reference,target,preview,deadline,retreat,collision,lift,assist_speed)
            if result is not None:
                return result
        if self.live_pairs is not None:
            self.reset_escape()
        self.latest_clear = {n: feedback[n] for n in self.names}
        factor = 1.
        if retreat is not None and not exact and isinstance(deadline,StreamProgress):
            if target != reference:
                if retreat[2] == 0.:
                    target, factor = dict(reference), 0.
                else:
                    constraints = self._normal_limits(measured,reference,retreat[2],target=target)
                    target, factor = self._limit_step(reference,target,constraints)
        reason = 'DEXBOT2_APPROACH_LIMIT' if factor < 1. else ''
        # Scaling a grip release toward the previous goal restores queued travel.
        for scale in ((1.,) if exact else (1., .5, .25, .125, .0625, .03125, 0.)):
            candidate = target if exact else {
                n: reference[n] + scale * (target[n] - reference[n]) for n in self.names}
            try:
                self._path(measured, reference, candidate, preview, deadline, clear=clear,
                           point_reference=point_reference)
            except SelfCollision as exc:
                reason = reason or str(exc)
            else:
                if isinstance(deadline, StreamProgress):
                    deadline.check(time.monotonic())
                elif time.monotonic() >= deadline:
                    raise CollisionCheckTimeout('DEXBOT2_COLLISION_CHECK_TIMEOUT')
                return candidate, scale * factor, reason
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


def _timed_solve(*args):
    begin = time.monotonic_ns()
    result = _solve(*args)
    return result, begin, time.monotonic_ns()


def _warmup(feedback, reference, period):
    _, poses, _, _ = _solver.solve(feedback, reference, None, 0, period, reference)
    poses[:, 0, 3] += .001
    _solver.solve(feedback, reference, poses, 3, period, reference)


@dataclass
class ReleaseBrake:
    """First hold packet and the finite deceleration window on the RT clock."""
    stamp: float
    expiry: float
    wire_ns: int = 0
    until_ns: int = 0
    last_ns: int = 0


class StreamProgress:
    """Single-threaded progress monitor. Repeated callbacks never renew a stream."""
    def __init__(self, config):
        self.input_gap = config['input_max_age']
        self.feedback_gap = config['feedback_max_age']
        self.observer = None
        self.pair = None
        self.unread = False
        self.rt_ns = self.planned_rt = None
        self.input_until = self.feedback_until = math.inf

    def observe(self, frames, feedback, now, mono, accept=None):
        left, right = frames.get('left'), frames.get('right')
        if ((left and left.stop) or (right and (right.stop or right.buttons & 2))):
            raise ValueError('VR_STOP')
        if feedback is None or feedback.positions is None:
            raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
        if self.rt_ns != feedback.rt_ns:
            if self.rt_ns is not None and feedback.rt_ns < self.rt_ns:
                raise ValueError('DEXBOT2_RT_OBSERVATION_ORDER')
            if self.observer is not None:
                # The ABI5 receiver already validated this immutable sample.
                if feedback is not self.observer.sample:
                    raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
                self.feedback_until = self.observer.expires_at
            else:
                # Offline sources lack the receiver's monotonic cutoff.
                age = now - feedback.stamp
                if not 0 <= age < self.feedback_gap:
                    raise ValueError('DEXBOT2_RT_OBSERVATION_STALE')
                self.feedback_until = mono + (self.feedback_gap - age)
            self.rt_ns = feedback.rt_ns
        # Test progress on the new snapshot. An unpaired, repeated or
        # rejected input still leaves its original deadline in force.
        try:
            return self._observe_pair(left, right, now, mono, accept)
        finally:
            self.check(mono)

    def _observe_pair(self, left, right, now, mono, accept):
        if left is None or right is None:
            raise ValueError('VR_PAIR_INVALID')
        if left.seq != right.seq:
            return None
        if left.source_id != right.source_id:
            raise ValueError('VR_PAIR_MISMATCH')
        if self.pair is not None:
            old, _ = self.pair
            if old.source_id != left.source_id:
                raise ValueError('VR_CONNECTION_CHANGED')
            if left.seq < old.seq:
                return None
            if left.seq == old.seq:
                if self.pair != (left, right):
                    raise ValueError('VR_PAIR_CONFLICT')
                return False
        first = min(left.stamp, right.stamp)
        if not (max(left.stamp, right.stamp) <= now and now-first < self.input_gap):
            raise ValueError('VR_STALE_OR_INVALID_FRAME')
        # Only commit progress after the controller accepted this pair.
        if accept is not None and not accept(left, right, now):
            return None
        self.input_until = mono + (self.input_gap - (now-first))
        self.pair = left, right
        self.unread = True
        return True

    def check(self, mono):
        if mono >= self.feedback_until:
            raise ValueError('DEXBOT2_RT_OBSERVATION_LOST')
        if mono >= self.input_until:
            raise ValueError('DEXBOT2_SOURCE_INTERRUPTED')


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
        self.body = None
        self.arm_names = self.guard.names
        lower, upper = arm_limits(self.profile, self.arm_names, self.config)
        self.arm_limits = dict(zip(self.arm_names, zip(lower, upper)))
        if not simulation and self.config.get('body_controls', False):
            from .body_controls import BodyControls
            self.body = BodyControls(self.profile, self.posture_reference)
            self.guard.names = self.arm_names + self.body.names
            self.guard.indices = [self.guard.geometry.joints[n] for n in self.guard.names]
        if self.body is not None and not (0 < self.config['input_max_age'] <= self.config['command_max_age'] <= 1.):
            raise ValueError('DEXBOT2_INPUT_LIFETIME')
        self.hold_limits = {**self.profile.limits, **self.arm_limits}
        self.arm_speed = {n: min(self.profile.max_speed, self.profile.speed(n)) for n in self.arm_names}
        self.session_type = IndependentArmsSession
        # Only the fixed-base stream has a full CAD gate on the combined
        # point immediately before commit. Keep lightweight IK posture costs.
        solver_config = self.config if self.body is None else dict(self.config, cad_clearance_pairs=[])
        self.worker = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'),
                                          initializer=_init_solver, initargs=(robot.urdf, solver_config, robot.profile))
        self.frames = {}
        self.wakeup = None
        self.regularizer = .07 if self.body is not None else 0.
        self.future = None
        self.warm = False
        self.collision_latched = False
        self.reset()

    def reset(self, now=0.):
        self.retry_motion = False
        if self.body is not None:
            self.body.reset()
        # Only the fixed-base V18 controller uses edge-confirmed engagement.
        session_cfg = dict(self.config, confirm_grip_frames=True) if self.body is not None else self.config
        self.guard.reset_escape()
        self.last_guard_ms = None
        self.awaiting_motion = True
        # An empty mapping awaits the first accepted hold. None stays disarmed.
        self.takeover_lift = {} if self.body is not None and now > 0. else None
        self.session = self.session_type(session_cfg, 0, now)
        self.events = StreamProgress(self.config) if self.body is not None else None
        self.resume_sample = None
        self.recapture_mask = 0
        self.input_pause = None
        self.rejected_seq = -1
        self.grip_holds = {}
        self.release_brakes = {}
        self.status = {}
        self.posture = None
        self.last_measured = None
        self.limited_since = None
        # A running numerical request remains owned by its old session.

    def _admit(self, stamp, feedback, reference, target, preview, deadline, **options):
        rt_ns = getattr(feedback, 'rt_ns', None)
        mark('guard_begin', stamp, rt_ns=rt_ns)
        # Reuse this admission's one end event. No per-point log records.
        work = (dict(uncached_poses=0, box_scans=0, hull_queries=0,
                     narrow_candidates=0, clearance_queries=0) if timing_trace._enabled else None)
        self.guard.geometry._guard_work = work
        start = time.monotonic_ns()
        try:
            result = self.guard.admit(feedback.positions, reference, target, preview, deadline, **options)
        except Exception as exc:
            self.last_guard_ms = (time.monotonic_ns() - start) / 1e6
            mark('guard_end', stamp, rt_ns=rt_ns, duration_ms=self.last_guard_ms,
                 scale=None, reason=str(exc), exception=type(exc).__name__, **(work or {}))
            raise
        finally:
            self.guard.geometry._guard_work = None
        self.last_guard_ms = (time.monotonic_ns() - start) / 1e6
        mark('guard_end', stamp, rt_ns=rt_ns, duration_ms=self.last_guard_ms,
             scale=float(result[1]), reason=result[2], **(work or {}))
        return result

    def _path_deadline(self, now, mono, expiry, feedback, direct):
        if self.events is not None:
            return self.events
        budget = self.config.get('collision_check_budget_s', self.profile.control_period)
        if direct:
            budget = min(budget, feedback.stamp + self.config['feedback_max_age'] - now)
        return mono + min(expiry - now, budget)

    def _pair_expiry(self, left, right):
        # Required by the external execution protocol, never renewed by a new pair.
        first = min(left.stamp, right.stamp)
        expiry = first + self.config['input_max_age']
        if self.events is not None:
            return expiry
        return min(expiry, max(left.stamp, right.stamp) + self.config['command_max_age'])

    def _fresh(self, now, feedback):
        return (feedback is not None and feedback.positions is not None
                and 0 <= now - feedback.stamp <= self.config['feedback_max_age']
                and all(side in self.frames and
                        0 <= now - self.frames[side].stamp <= self.config['input_max_age']
                        for side in ('left', 'right')))

    def ready(self, now, feedback):
        return self._fresh(now, feedback) and self._warm_ready(feedback)

    def _warm_ready(self, feedback):
        if self.warm:
            return True
        if self.future is None:
            reference = {n: feedback.positions[n] for n in self.arm_names}
            self.future = self.worker.submit(_warmup, feedback.positions, reference, self.profile.control_period)
        elif self.future.done():
            self.future.result()
            self.future = None
            self.warm = True
        return self.warm

    def release_wire(self, stamp, wire_ns):
        for brake in self.release_brakes.values():
            if brake.stamp == stamp and not brake.wire_ns:
                brake.wire_ns = wire_ns

    def _csp_hold(self, names, feedback):
        source = feedback.positions if self.simulation else getattr(feedback, 'reference', None)
        held = {}
        for n in names:
            q = (source or {}).get(n, math.nan)
            measured = feedback.positions.get(n, math.nan)
            lo, hi = self.hold_limits[n]
            if not (lo <= q <= hi and lo <= measured <= hi):
                raise ValueError('DEXBOT2_INVALID_RELEASE_FEEDBACK:' + n)
            held[n] = q
        return held

    def _braking_holds(self, feedback, now):
        # The body16 RT ramps v to zero at 2*v_max per second. During
        # braking, latch only positions RT has already issued, never extrapolate
        # or track the motor. Freeze the final sample to avoid a return stroke.
        for group, brake in tuple(self.release_brakes.items()):
            if not brake.until_ns and now >= brake.expiry:
                del self.release_brakes[group]
                continue
            if (not brake.wire_ns or not feedback.acknowledges(brake.wire_ns)
                    or feedback.rt_ns <= brake.last_ns):
                continue
            if not brake.until_ns:
                brake.until_ns = feedback.rt_ns + 500_000_000
            brake.last_ns = feedback.rt_ns
            self.grip_holds.update(self._csp_hold(self.profile.groups[group], feedback))
            if feedback.rt_ns >= brake.until_ns:
                mark('grip_release_latched', brake.stamp, group=group, rt_ns=feedback.rt_ns)
                del self.release_brakes[group]

    def _release(self, execution, feedback, left, right, mask, now, monotonic_now, *, input_hold=False):
        """Cancel the disengaged arm in this tick, without waiting for IK."""
        if self.future is not None:
            # A running task may not cancel. It no longer owns a result slot.
            self.future.cancel()
            self.future = None
        # A local brake is not a new operator command. Keep the original
        # cutoff of the last good pair, including on repeated bad packets.
        stamp = now if input_hold else max(left.stamp, right.stamp)
        expiry = self._pair_expiry(left, right)
        epoch = execution.active_epoch
        reference = dict(execution.reference)
        self._braking_holds(feedback, now)
        groups = [g for bit, g in ((1, 'left_arm'), (2, 'right_arm')) if mask & bit]
        names = [n for g in groups for n in self.profile.groups[g]]
        if input_hold:
            names.extend(self.body.names)
        held = self._csp_hold(names, feedback)
        if self.body is not None:
            self.body.reset_ramp()
        target = {**reference, **self.grip_holds, **held}
        deadline = self._path_deadline(now, monotonic_now, expiry, feedback, True)
        mark('grip_release', stamp, seq=left.seq, mask=mask, feedback_stamp=feedback.stamp,
             previous_rad={n: reference[n] for n in held}, hold_rad=held)
        with execution.checked_frame(now, held, release=True) as preview:
            candidate, scale, reason = self._admit(
                stamp, feedback, reference, target, preview, deadline, exact=True,
                retreat=(feedback.reference,(),0.) if self.events is not None else None)
            if candidate is None or (scale != 1. and self.guard.live_pairs is None):
                raise TeleopPathBlocked('DEXBOT2_RELEASE_COLLISION_BLOCKED:' + reason)
            checked = time.monotonic()
            if self.events is not None:
                self.events.check(checked)
            elif checked >= deadline:
                raise CollisionCheckTimeout('DEXBOT2_RELEASE_CHECK_TIMEOUT')
            mark('submit_begin', stamp)
            if not execution.submit_teleop(epoch, candidate, stamp, expiry, now, checked):
                raise ValueError('DEXBOT2_RELEASE_REJECTED')
            mark('submit_return', stamp)
        self.grip_holds.update({n: q for n, q in held.items() if n in self.arm_limits})
        if self.body is not None:
            self.release_brakes.update({g: ReleaseBrake(stamp, expiry) for g in groups})
        mark('grip_release_submitted', stamp, mask=mask)
        self.last_measured = self.limited_since = None
        self.status = dict(released_mask=mask, motion_limited=bool(reason), reason=reason)

    def position_target(self, execution, feedback, reference, target, stamp, plan):
        # Body controls exist only for real fixed-base operation. Validate the
        # common point reference once, even for simultaneous arm and stick motion.
        if self.body is None:
            return target, ()
        groups = [self.profile.groups[g] for bit, g in ((1, 'left_arm'), (2, 'right_arm'))
                  if self.session.active_mask & bit and not self.body.suppress]
        if not groups and not plan:
            return target, ()
        if not feedback.reference or any(not math.isfinite(feedback.reference.get(n, math.nan))
                                         for n in self.guard.names):
            raise ValueError('DEXBOT2_POSITION_FEEDBACK')
        if groups:
            target = close_position_loop(
                groups, self.arm_limits, self.arm_speed, reference, target, feedback.reference,
                feedback.positions, min(.1, stamp-execution.last_observed),
                execution.engine.io.real_session.MAX_ARM_LEAD, arm_profile=getattr(feedback, 'arm_profile', None))
        return target, tuple(n for group in groups for n in group) + tuple(plan or ())

    def _superseded(self, origin, requested, latest):
        """Which active tasks have crossed their solve origin in flight?

        Compare requests in the same robot frame, with the same positional
        weighting as the task. A newer sequence alone is not a cancellation.
        """
        if requested is None or latest is None:
            return ()
        blocked = []
        for i, key in enumerate(('left_arm', 'right_arm')):
            if not self.session.active_mask & (1 << i):
                continue
            before, after = requested[i], latest[i]
            if np.array_equal(before, after):
                continue
            offset = origin[i, :3, 3]
            xyz = (before[:3, 3] - offset) @ (after[:3, 3] - offset)
            base = origin[i, :3, :3].T
            old, new = Rotation.from_matrix(np.stack((base @ before[:3, :3],
                                                       base @ after[:3, :3]))).as_rotvec()
            if self.config.get('position_task_weight', 1.) * xyz + old @ new <= 0.:
                blocked.append(key)
        return tuple(blocked)

    # Only malformed operator samples are recoverable here. Never catch
    # solver, path, transport, feedback, stop, or session faults in this scope.
    _INPUT_GAP = frozenset({
        'VR_PAIR_SKEW', 'VR_STALE_OR_INVALID_FRAME', 'VR_STICK_INVALID',
        'VR_INPUT_UNORDERED', 'VR_TRACKING_INVALID', 'VR_HEADSET_UNAVAILABLE',
    })
    _BAD_SAMPLE = _INPUT_GAP.union({
        'VR_HEADSET_HEADING_UNDEFINED', 'VR_INVALID_POSE', 'VR_INVALID_ROTATION',
        'VR_INVALID_BUTTON', 'VR_PAIR_CONFLICT',
    })

    def take_controls(self):
        """One consumer, one accepted frame. A hold never replays a sample."""
        e = self.events
        unread, e.unread = e.unread, False
        parking = self.body.homing or self.body.suppress
        recovering = self.resume_sample is not None
        if self.collision_latched or (parking and (self.input_pause or recovering)):
            return 'stop', None
        if self.input_pause or recovering:
            return ('pause' if recovering else 'regrip'), None
        # A inhibits driving, but does not surrender the active session.
        state = 'park' if parking else 'active'
        return state, self.body.operator_input(*e.pair) if unread else None

    def _accept_pair(self, left, right, now):
        if min(left.stamp, right.stamp) <= self.session.selected_at:
            return False
        if left.seq <= self.rejected_seq:
            raise ValueError('VR_PAIR_CONFLICT')
        pair = left, right
        for frame in pair:
            issue = self.body.input_error(frame)
            if issue:
                raise ValueError(issue)
            if self.takeover_lift is not None and not self.body.released(frame):
                self.takeover_lift = None
        held = False
        if self.input_pause:
            from bindu_teleoperation.vr.mapping import headset_pose
            # Validate real measurements before masking controls during a hold.
            for hand, frame in zip(self.session.hands, pair):
                if not 0 <= frame.grip <= 1:
                    raise ValueError('VR_INVALID_BUTTON:' + frame.side)
                if hand.direction_reference == 'headset_on_engage':
                    headset_pose(frame, hand.cfg, now)
            resume = self.resume_sample is not None and self._same_controls(pair) and all(
                f.head_source_id == f.source_id and f.head_seq > h.frame.head_seq
                and f.stamp > h.frame.stamp for h, f in zip(self.session.hands, pair))
            if self.resume_sample is not None and not resume:
                self._require_regrip()
            neutral = all(not f.buttons and f.grip < h.grip_release
                          for h, f in zip(self.session.hands, pair)) and self.body.centered(right)
            held = not (resume or neutral)
            if held:
                left, right = (replace(f, grip=0., buttons=0, stick=(0., 0.)) for f in pair)
        previous_mode = self.body.mode
        self.body.apply(left, right)
        if self.body.suppress:
            left, right = replace(left, grip=0.), replace(right, grip=0.)
        self.session.ingest(left, right, now, age_checked=True)
        # A grip change or body mode change invalidates the same worker.
        if previous_mode != self.body.mode:
            self.session.grasp_generation += 1
        if self.input_pause and not held:
            self.recapture_mask = self.session.active_mask
            self.resume_sample = self.input_pause = None
            self.status = dict(motion_limited=False, reason='')
        return True

    def _same_controls(self, pair):
        for i, (hand, f) in enumerate(zip(self.session.hands, pair)):
            if (not f.valid or f.source_id != hand.source
                    or f.mapping != 'whole_body_v1' or f.stop or f.init or f.buttons
                    or f.clutch_seq != hand.clutch_seq
                    or f.head_source_id not in ('', None, f.source_id)):
                return False
            if f.side == 'right' and not self.body.centered(f):
                return False
            held = self.session.active_mask & (1 << i)
            if not (hand.grip_press < f.grip <= 1 if held else 0 <= f.grip < hand.grip_release):
                return False
        return True

    def _require_regrip(self):
        self.resume_sample = None
        self.recapture_mask = 0
        self.session.suspend()
        self.body.reset()

    def _pause_input(self, execution, feedback, now, mono, reason):
        self.takeover_lift = None
        sample = self.frames['left'], self.frames['right']
        if self.input_pause and (self.resume_sample is None or sample == self.resume_sample[1]):
            return
        code = reason.partition(':')[0]
        # A tracking placeholder has no usable buttons or trigger values.
        # Compare the last accepted controls with the next valid pair in
        # _accept_pair, then recapture the robot pose before following.
        recoverable = code in self._INPUT_GAP and sample[0].seq > self.session.seq
        if self.input_pause:
            # The same checked hold remains in force. Rejected packets never
            # refresh the source deadline or cause another hold submission.
            if recoverable:
                self.resume_sample = (execution.active_epoch, sample)
            else:
                self._require_regrip()
                self.input_pause = reason
            return
        self.input_pause = reason
        self.session.grasp_generation += 1
        if (recoverable and not self.body.suppress
                and self._same_controls(self.events.pair)):
            self.resume_sample = (execution.active_epoch, sample)
            # Keep clutch state and yaw only. Normal FK capture will bind the
            # new hand poses to the held robot pose, discarding missed travel.
            self.session.suspend(keep_grip=True)
            self.body.reset()
        else:
            self._require_regrip()
        self._hold_input(execution, feedback, now, mono)

    def _hold_input(self, execution, feedback, now, mono):
        self._release(execution, feedback, *self.events.pair, 3, now, mono, input_hold=True)
        self.status = dict(motion_limited=True, input_paused=True, reason=self.input_pause)

    def tick(self, execution, feedback, now, monotonic_now):
        try:
            self._advance_motion(execution, feedback, now, monotonic_now)
        except HomeBlocked as exc:
            # Exit the point-preview context before requesting a checked brake.
            if self.events is None:
                raise TeleopPathBlocked(str(exc)) from exc
            self._pause_input(execution, feedback, now, monotonic_now, str(exc))

    def _advance_motion(self, execution, feedback, now, monotonic_now):
        events = self.events
        if self.resume_sample is not None and execution.active_epoch != self.resume_sample[0]:
            self._require_regrip()
            raise ValueError('DEXBOT2_TELEOP_CONTROL_CHANGED')
        previous = 0 if self.input_pause else self.session.active_mask
        if events is not None:
            try:
                changed = events.observe(self.frames, feedback, now, monotonic_now, self._accept_pair)
            except ValueError as exc:
                if events.pair is None or str(exc).partition(':')[0] not in self._BAD_SAMPLE:
                    raise
                self.rejected_seq = max(self.rejected_seq, self.frames['left'].seq)
                self._pause_input(execution, feedback, now, monotonic_now, str(exc))
                return
            if self.input_pause and changed:
                self._hold_input(execution, feedback, now, monotonic_now)
            if self.input_pause or changed is None:
                return
            left, right = events.pair
        else:
            if not self._fresh(now, feedback):
                raise ValueError('DEXBOT2_TELEOP_INPUT_OR_FEEDBACK_STALE')
            left, right = (self.frames[side] for side in ('left', 'right'))
            if left.seq != right.seq or min(left.stamp, right.stamp) <= self.session.selected_at:
                return
            self.session.ingest(left, right, now, age_checked=True)
        if self.body is not None and self.body.homing:
            self.grip_holds.clear()
            self.release_brakes.clear()
        for bit, group in ((1, 'left_arm'), (2, 'right_arm')):
            if self.session.active_mask & ~previous & bit:
                self.release_brakes.pop(group, None)
                for n in self.profile.groups[group]:
                    self.grip_holds.pop(n, None)
        self.recapture_mask &= self.session.active_mask
        released = previous & ~self.session.active_mask
        if released:
            self._release(execution, feedback, left, right, released, now, monotonic_now)
            return
        # A stalled worker cannot renew a moving target. When the existing
        # motion is nearing expiry, admit a NEW checked stop from fresh input.
        # Never extend the lifetime of old input or stale feedback.
        if events is not None and execution.engine is not None:
            active = execution.engine.active
            deadline = active.stamp + active.valid_for if active else execution.started_at + execution.teleop_source_gap
            if (now + self.profile.max_tick_gap >= deadline and now < deadline
                    and max(left.stamp,right.stamp) > execution.last_observed
                    and self._pair_expiry(left,right) > deadline):
                self._checked_rest(execution, feedback, now, monotonic_now, left, right)
                return
        if self.posture is None:
            self.posture = {**execution.reference, **self.posture_reference}
        if self.future is not None:
            if not self.future.done() or not self._consume(execution, feedback, now, monotonic_now, left):
                return
            # Slow synchronous validation may have occupied an entire period.
            # Return to the executor for input/feedback before queuing more
            # work from the pre-validation snapshot. Never renew its lifetime.
            if events is not None and time.monotonic()-monotonic_now >= self.profile.control_period:
                mark("yield_after_guard", left.stamp, seq=left.seq)
                return
        self._queue(execution, feedback, now, monotonic_now, left, right)

    def _update_lift(self, hold, planned):
        live = self.guard.live_pairs or set()
        pairs = self.guard.shin_pairs
        if any(pair not in pairs for _, pair in live):
            self.takeover_lift = None
            return
        # Latch once, then only remove sides. Never add a later contact.
        self.takeover_lift = {
            pair: self.takeover_lift.get(pair, hold)
            for pair in (pairs if planned is None else planned)
            if ('feedback', pair) in live and ('rt', pair) in live} or None

    def _lift_targets(self, feedback, previous, hold, dt):
        cfg = self.config['collision_recovery']
        dt = min(dt, self.profile.control_period)
        step = cfg['max_joint_speed_rad_s'] * dt
        targets = {}
        if not feedback.arm_profile or not feedback.arm_profile[0]:
            return targets
        for pair, start in self.takeover_lift.items():
            side = self.guard.shin_pairs[pair]
            # Right J2 alone closes some hand/shin contact normals in the
            # hanging posture. A small J1 component clears them together.
            axes = {'left_joint2': 1.} if side == 'left' else self.guard.right_lift
            planned = {}
            for n, ratio in axes.items():
                lo, hi = self.arm_limits[n]
                end = start[n] + ratio * math.radians(7.)
                if n.endswith('2'):
                    end = min(end, self.body.home[n]) if ratio > 0 else max(end, self.body.home[n])
                goal = previous[n] + ratio * step
                goal = min(hi, end, goal) if ratio > 0 else max(lo, end, goal)
                if ((goal - hold[n]) * ratio <= 0. or
                        abs(hold[n] - feedback.positions[n]) >= cfg['max_exit_joint_travel_rad']):
                    break
                planned[n] = goal
            else:
                targets[pair] = close_position_loop(
                    [axes], self.arm_limits, self.arm_speed, previous, planned, hold,
                    feedback.positions, dt, cfg['max_exit_joint_travel_rad'], arm_profile=feedback.arm_profile)
        return targets

    def _consume(self, execution, feedback, now, monotonic_now, left):
        """Return whether a new solve may start in this tick."""
        events = self.events
        future, self.future = self.future, None
        identity, generation, epoch, reference, stamp, origin, requested = self.request
        if (identity, generation, epoch) != (self.session.identity, self.session.grasp_generation,
                                             execution.active_epoch):
            mark("qp_superseded", stamp)
            return True
        expiry = self._pair_expiry(*origin)
        if now >= expiry:
            mark("qp_skip_expired", stamp, seq=left.seq)
            return True
        try:
            (values, poses, diagnostic, limited), begin_ns, end_ns = future.result()
        except (TimeoutError, np.linalg.LinAlgError, ValueError) as exc:
            if events is None or (isinstance(exc, ValueError) and not isinstance(exc, np.linalg.LinAlgError)
                                  and str(exc) != 'DEXBOT2_TELEOP_QP_NONFINITE'):
                raise
            self._miss(str(exc) or 'DEXBOT2_TELEOP_QP_TIMEOUT')
            return True
        probing = self.retry_motion and self.session.mode == 'follow'
        self.retry_motion = False
        mark("qp_collected", stamp, worker_begin_ns=begin_ns, worker_end_ns=end_ns)
        target = dict(zip(self.arm_names, map(float, values), strict=True))
        if probing:
            # The first successful solve only demonstrates recovery.
            # Rebase to the current pose without replaying the probe.
            for n in self.arm_names:
                target[n] = reference[n]
            self.session.anchors = [None, None]
            self.recapture_mask = self.session.active_mask
        if self.session.mode == 'follow' and (probing or self.session.target is None):
            self.session.capture(poses)
        plan = dt = None
        if self.body is not None:
            for group in self._superseded(poses, requested, self.session.target):
                for n in self.profile.groups[group]:
                    target[n] = reference[n]
                mark('qp_direction_changed', stamp, group=group, latest_seq=left.seq)
            dt = min(.1, stamp-execution.last_observed)
            if not self.body.suppress:
                dt, plan = self.body.plan_stick(
                    monotonic_now, dt, reference=reference, feedback=feedback)
                if plan:
                    # Never jump to an unfinished home trajectory's endpoint.
                    joints = tuple(reference)
                    initial = execution.engine.initial_reference(joints, now)
                    for n in tuple(plan):
                        i = joints.index(n)
                        if max(abs(initial.q[i]-reference[n]), abs(initial.v[i]),
                               abs(initial.a[i])) > 1.e-8:
                            del plan[n]
            else:
                self.body.reset_ramp()
            target = self.body.targets(reference, target, dt, plan=plan,
                                       feedback=feedback)
        braking = bool(self.release_brakes)
        if braking:
            self._braking_holds(feedback, now)
            # Scale only the partner's motion on a near collision.
            reference = {**reference, **self.grip_holds}
        target.update(self.grip_holds)
        target, direct = self.position_target(execution, feedback, reference, target, stamp, plan)
        deadline = self._path_deadline(now, monotonic_now, expiry, feedback, braking or direct)
        pins = self.guard.names if events is not None and self.awaiting_motion and not self.body.homing else direct
        point = feedback.reference if pins else None
        allowed = set()
        if events is not None and not self.body.homing and not braking and not probing:
            if requested is not None:
                for i, group in enumerate(('left_arm','right_arm')):
                    if (self.session.active_mask & (1<<i) and self.session.anchors[i] is not None
                            and not np.array_equal(self.session.raw_input[i],self.session.anchors[i])):
                        allowed.update(self.profile.groups[group])
            if plan:
                allowed.update(n for n in plan if abs(self.body.axes.get(n,0.))>self.body.DEADZONE)
        # Submit the first hold unchanged before considering a bounded lift.
        # Do not leave a stalled lift armed after the takeover window.
        if self.takeover_lift is not None and now - self.session.selected_at >= 8.:
            self.takeover_lift = None
        first_hold = False
        lift = None
        if events is not None:
            if self.body.homing and not braking and not probing:
                allowed.update(n for n in self.guard.names if target[n] != reference[n])
            if not allowed and self.awaiting_motion:
                first_hold = True
                target = self._csp_hold(self.guard.names,feedback)
                if self.takeover_lift:
                    lift = self._lift_targets(feedback, reference, target, stamp-execution.last_observed)
        # Check and submit the exact same preview before returning to ROS.
        # Only the IK solve runs outside the executor.
        with execution.checked_frame(now, pins) as preview:
            prior = self.guard.live_pairs, self.guard.latest_clear
            try:
                clear = set()
                candidate, scale, reason = self._admit(
                    stamp, feedback, reference, target, preview,
                    deadline, point_reference=point, clear=clear, exact=first_hold, lift=lift,
                    assist_speed=(feedback.arm_profile[0] if 'right_joint2' in allowed
                                  and not self.body.homing and feedback.arm_profile else 0.),
                    retreat=(feedback.reference,allowed,stamp-execution.last_observed) if events is not None else None)
                blocked = scale == 0. and bool(reason)
                # Only a fully checked zero-step hold can stay in teleop.
                # Never turn a failed path or a homing move into a free retry.
                if candidate is None:
                    raise TeleopPathBlocked('DEXBOT2_TELEOP_COLLISION_BLOCKED:' + reason)
                if blocked and self.body is not None and self.body.homing:
                    raise HomeBlocked('DEXBOT2_HOME_BLOCKED:' + reason)
                if blocked and self.guard.live_pairs is None and self.session.active_mask == 3 and not braking and not plan and events is not None:
                    candidate = self._free_partner(
                        feedback, reference, target, preview, deadline,
                        point, candidate, clear, stamp-execution.last_observed)
            except (TimeoutError, ValueError) as exc:
                self.guard.live_pairs, self.guard.latest_clear = prior
                if events is None or (isinstance(exc, ValueError) and str(exc) != 'NO_FEASIBLE_CONTINUATION'):
                    raise
                self._miss('DEXBOT2_COLLISION_CHECK_TIMEOUT' if isinstance(exc, TimeoutError) else str(exc))
                return True
            mark("submit_begin", stamp)
            checked = time.monotonic()
            if events is not None:
                events.check(checked)
                if now + (checked - monotonic_now) >= expiry:
                    self.guard.live_pairs, self.guard.latest_clear = prior
                    mark("qp_skip_expired", stamp, seq=self.session.seq)
                    return False
            elif pins and checked >= deadline:
                raise CollisionCheckTimeout('DEXBOT2_POSITION_CHECK_TIMEOUT')
            if execution.submit_teleop(epoch, candidate, stamp, expiry, now, checked,
                                       reuse_observation=self.simulation):
                if self.takeover_lift is not None:
                    if first_hold and not blocked:
                        self._update_lift(candidate, lift)
                    else:
                        self.takeover_lift = None
                if allowed:
                    self.awaiting_motion = False
                if blocked and self.session.mode == 'follow' and self.guard.live_pairs is None:
                    # FK is from the held arm reference. Rebase only arms
                    # that actually tried to advance, preserving the partner.
                    for j, group in enumerate(('left_arm', 'right_arm')):
                        if (self.session.active_mask & (1 << j) and
                                any(target[n] != candidate[n] for n in self.profile.groups[group])):
                            self.session.anchors[j] = None
                    self.session.capture(poses)
                if plan is not None:
                    self.body.commit_stick(monotonic_now, dt, plan, reference, candidate)
                mark("submit_return", stamp)
                self._report(diagnostic, limited, scale, reason, now if self.simulation else stamp)
            else:
                self.guard.live_pairs, self.guard.latest_clear = prior
        return True

    def _miss(self, reason):
        self.status = dict(motion_limited=True, reason=reason)
        mark('plan_skipped', self.session.stamp, reason=reason)

    def _checked_rest(self, execution, feedback, now, mono, left, right):
        self.takeover_lift = None
        # If IK stalls, validate a stop using the current feedback.
        # A failed brake check is a protection event, never a retryable solve.
        if self.future is not None:
            self.future.cancel()
            self.future = None
        stamp = max(left.stamp, right.stamp)
        target = self._csp_hold(self.guard.names, feedback)
        with execution.checked_frame(now, self.guard.names, release=True) as preview:
            candidate, _, reason = self._admit(stamp, feedback, execution.reference,
                target, preview, self.events, exact=True, retreat=(feedback.reference, (), 0.))
            checked = time.monotonic()
            self.events.check(checked)
            if candidate != target or not execution.submit_teleop(execution.active_epoch, candidate,
                    stamp, self._pair_expiry(left,right), now, checked):
                raise TeleopPathBlocked('DEXBOT2_RELEASE_COLLISION_BLOCKED:' + reason)
        self.body.reset_ramp()
        self.retry_motion = True
        self._miss('DEXBOT2_PLANNER_HOLD')

    def _queue(self, execution, feedback, now, monotonic_now, left, right):
        events = self.events
        stamp = max(left.stamp, right.stamp)
        tracking = self.simulation and self.session.mode == 'follow'
        if stamp > execution.last_observed or (tracking and stamp == execution.last_observed):
            if events is not None:
                if events.planned_rt == events.rt_ns:
                    return
                events.planned_rt = events.rt_ns
            elif not self.simulation and now + (time.monotonic()-monotonic_now) >= self._pair_expiry(left, right):
                return
            reference = dict(execution.reference)
            # The nominal posture term alone can move a stationary wrist.
            # Enable each recovered arm only on input relative to its new anchor.
            if self.recapture_mask and self.session.target is not None:
                for i, anchor in enumerate(self.session.anchors):
                    if self.recapture_mask & (1 << i) and not np.array_equal(
                            self.session.raw_input[i], anchor):
                        self.recapture_mask &= ~(1 << i)
            solve_mask = self.session.active_mask & ~self.recapture_mask
            requested_target = self.session.target if solve_mask else None
            self.request = (self.session.identity, self.session.grasp_generation, execution.active_epoch,
                            reference, stamp, (left, right), requested_target)
            solve_dt = self.profile.control_period if self.simulation else min(.1, stamp - execution.last_observed)
            mark("qp_queued", stamp, seq=left.seq)
            arm_reference = {n: reference[n] for n in self.arm_names}
            self.future = self.worker.submit(_timed_solve, dict(feedback.positions), arm_reference, requested_target,
                                             solve_mask, solve_dt, self.posture, self.regularizer)
            if self.wakeup is not None:
                self.future.add_done_callback(self._result_ready)

    def _free_partner(self, feedback, reference, target, preview, deadline, rt, hold, clear, dt):
        # Only after a checked hold. Test the entire robot, never a single
        # isolated link. If both alternatives pass there is no clear priority.
        groups = [self.profile.groups[k] for k in ('left_arm', 'right_arm')]
        if not all(any(target[n] != reference[n] for n in group) for group in groups):
            return hold
        constraints = self.guard._normal_limits(self.guard.geometry.vector(feedback.positions), reference, dt)
        permitted = []
        for group in groups:
            trial = dict(hold)
            trial.update({n: target[n] for n in group})
            trial, factor = self.guard._limit_step(reference,trial,constraints)
            if not factor or trial == hold:
                continue
            result, _, _ = self._admit(feedback.stamp, feedback, reference, trial, preview,
                                       deadline, exact=True, point_reference=rt, clear=clear)
            if result is not None:
                permitted.append(result)
        return permitted[0] if len(permitted) == 1 else hold

    def _result_ready(self, result):
        # Worker only signals the single-threaded executor. Never read a
        # sample or publish from a pool callback. Timer is the fallback.
        notify = self.wakeup
        if notify is not None and result is self.future and not result.cancelled():
            try:
                notify()
            except RuntimeError:  # shutting down
                pass

    def close(self):
        self.wakeup = None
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
        scale = float(scale)  # ROS state is JSON, including the comparison below.
        self.status = dict(diagnostic, geometry_scale=scale, reason=reason, measured_progress_m_s=speed,
                           motion_limited=scale < 1. or (self.limited_since is not None
                                                        and stamp - self.limited_since >= .25))
