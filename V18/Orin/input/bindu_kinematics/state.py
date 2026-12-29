"""Read-only named-joint FK observations with explicit validity and provenance.

No device access or IK. Unknown joints are never exposed as zero measurements.
Only requested frame pairs whose entire relative chain is observed are valid.
"""
import copy
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


class KinematicState:
    def __init__(self, urdf, frames, *, max_age=.25, future_tolerance=.02,
                 calibration_verified=False, model_verified=False):
        import pinocchio as pin
        if not finite(max_age) or not finite(future_tolerance) or not 0 <= future_tolerance < max_age:
            raise ValueError('POSE_TIME_CONFIG')
        if type(calibration_verified) is not bool or type(model_verified) is not bool:
            raise ValueError('POSE_CALIBRATION_CONFIG')
        self.pin = pin
        self.max_age, self.future = max_age, future_tolerance
        self.calibrated, self.model_verified = calibration_verified, model_verified
        raw = Path(urdf).read_bytes()
        self.sha256 = hashlib.sha256(raw).hexdigest()
        root = ET.fromstring(raw)
        links = [l.get('name') for l in root.findall('link')]
        if len(set(links)) != len(links):
            raise ValueError('POSE_DUPLICATE_LINK')
        self.parent, self.joints, self.mimic, self.limits = {}, {}, {}, {}
        for j in root.findall('joint'):
            name, kind = j.get('name'), j.get('type')
            parent, child = j.find('parent').get('link'), j.find('child').get('link')
            if name in self.joints or child in self.parent or parent not in links or child not in links:
                raise ValueError('POSE_INVALID_TREE')
            if kind not in ('fixed', 'revolute', 'continuous'):
                raise ValueError('POSE_UNSUPPORTED_JOINT')
            self.parent[child] = (parent, name)
            self.joints[name] = kind
            m = j.find('mimic')
            if m is not None:
                values = (float(m.get('multiplier', '1')), float(m.get('offset', '0')))
                if kind == 'fixed' or not all(map(math.isfinite, values)):
                    raise ValueError('POSE_INVALID_MIMIC')
                self.mimic[name] = (m.get('joint'), *values)
            if kind == 'revolute':
                limit = j.find('limit')
                if limit is None:
                    raise ValueError('POSE_MISSING_LIMIT')
                lo, hi = float(limit.get('lower')), float(limit.get('upper'))
                if not math.isfinite(lo) or not math.isfinite(hi) or lo > hi:
                    raise ValueError('POSE_INVALID_LIMIT')
                self.limits[name] = (lo, hi)
        roots = set(links)-set(self.parent)
        if len(roots) != 1:
            raise ValueError('POSE_INVALID_TREE')
        self.root = roots.pop()
        def chain(link):
            result = set()
            visited = set()
            while link in self.parent:
                if link in visited:
                    raise ValueError('POSE_TREE_CYCLE')
                visited.add(link)
                link, name = self.parent[link]
                if self.joints[name] != 'fixed':
                    result.add(name)
            if link != self.root:
                raise ValueError('POSE_DISCONNECTED_TREE')
            return result
        self.chains = {link: chain(link) for link in links}
        self.independent = tuple(sorted(n for n, k in self.joints.items() if k != 'fixed' and n not in self.mimic))
        self.dependencies = {}
        def dependencies(name, seen):
            if name not in self.joints or self.joints[name] == 'fixed' or name in seen:
                raise ValueError('POSE_MIMIC_DEPENDENCY')
            if name in self.mimic:
                return dependencies(self.mimic[name][0], seen | {name})
            return {name}
        for name, kind in self.joints.items():
            if kind != 'fixed':
                self.dependencies[name] = dependencies(name, set())
        self.frames = {}
        for label, spec in frames.items():
            if type(spec.get('calibrated', False)) is not bool:
                raise ValueError('POSE_CALIBRATION_CONFIG')
            reference, child = spec['reference'], spec['child']
            if reference not in links or child not in links:
                raise ValueError('POSE_UNKNOWN_FRAME')
            offset = np.asarray(spec.get('offset', np.eye(4)), dtype=float).reshape(4, 4)
            if (not np.isfinite(offset).all() or not np.allclose(offset[3], [0,0,0,1]) or
                    not np.allclose(offset[:3,:3].T@offset[:3,:3], np.eye(3), atol=1e-8) or
                    not np.isclose(np.linalg.det(offset[:3,:3]), 1)):
                raise ValueError('POSE_INVALID_TOOL_TRANSFORM')
            path = self.chains[reference] ^ self.chains[child]
            required = set().union(*(self.dependencies[n] for n in path)) if path else set()
            self.frames[label] = dict(reference=reference, child=child, offset=offset,
                                     required=required, path=path,
                                     calibrated=spec.get('calibrated', False))
        if not self.frames:
            raise ValueError('POSE_NO_FRAMES')
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.data = self.model.createData()
        self.indices = {}
        for n, k in self.joints.items():
            if k == 'fixed':
                continue
            jid = self.model.getJointId(n)
            if jid >= self.model.njoints:
                raise ValueError('POSE_PINOCCHIO_JOINT')
            joint = self.model.joints[jid]
            if joint.nv != 1 or joint.nq != (2 if k == 'continuous' else 1):
                raise ValueError('POSE_PINOCCHIO_LAYOUT')
            self.indices[n] = joint.idx_q
        self.sample = None
        self.last_stamp = 0.
        self.last_now = None
        self.reason = 'NO_JOINT_OBSERVATION'

    def invalidate(self, reason):
        self.sample = None
        self.reason = reason

    def _clock(self, now):
        if not finite(now) or now < 0 or (self.last_now is not None and now < self.last_now):
            raise ValueError('POSE_MONOTONIC_CLOCK')
        self.last_now = now

    def observe(self, names, positions, stamp, source_now, received_at, *, source='joint_feedback', unit='rad'):
        self.invalidate('POSE_INVALID_OBSERVATION')
        try:
            self._clock(received_at)
            if source not in ('joint_feedback', 'recorded_joint_feedback', 'synthetic', 'display_reference') or unit != 'rad':
                raise ValueError('POSE_SOURCE_OR_UNIT')
            if (not finite(stamp) or not finite(source_now) or stamp <= 0 or stamp <= self.last_stamp or
                    not -self.future <= source_now-stamp <= self.max_age):
                raise ValueError('POSE_SOURCE_STAMP')
            if (len(names) != len(positions) or not names or any(not isinstance(n, str) for n in names) or
                    len(set(names)) != len(names) or set(names)-set(self.independent) or
                    any(not finite(v) for v in positions)):
                raise ValueError('POSE_JOINT_LAYOUT')
            values = dict(zip(names, positions))
            def resolve(name):
                if name in values:
                    return values[name]
                if name in self.mimic:
                    parent, scale, offset = self.mimic[name]
                    if self.dependencies[name] <= values.keys():
                        values[name] = resolve(parent)*scale+offset
                        return values[name]
                return None
            for name in self.mimic:
                resolve(name)
            for name, value in values.items():
                if not math.isfinite(value):
                    raise ValueError('POSE_NONFINITE_DERIVED_JOINT')
                if name in self.limits and not self.limits[name][0]-1e-8 <= value <= self.limits[name][1]+1e-8:
                    raise ValueError('POSE_JOINT_LIMIT:'+name)
            q = self.pin.neutral(self.model)
            for name, value in values.items():
                i = self.indices[name]
                if self.joints[name] == 'continuous':
                    q[i:i+2] = [math.cos(value), math.sin(value)]
                else:
                    q[i] = value
            self.pin.framesForwardKinematics(self.model, self.data, q)
            # Model link origins for measured-state visualization/TF. A missing
            # independent joint invalidates only links downstream of that joint.
            links = {}
            for name, path in self.chains.items():
                required = set().union(*(self.dependencies[n] for n in path)) if path else set()
                missing = sorted(required-values.keys())
                item = dict(valid=not missing, missing_joints=missing,
                            parent=self.parent.get(name, (None, None))[0])
                if not missing:
                    item['matrix_row_major'] = self.data.oMf[
                        self.model.getFrameId(name, self.pin.BODY)].homogeneous.ravel().tolist()
                links[name] = item
            poses = {}
            for label, spec in self.frames.items():
                missing = sorted(spec['required']-values.keys())
                item = dict(reference_frame=spec['reference'], child_frame=spec['child'],
                            valid=not missing, missing_joints=missing,
                            derived_joints=sorted(spec['path'] & self.mimic.keys()))
                if not missing:
                    a = self.data.oMf[self.model.getFrameId(spec['reference'], self.pin.BODY)]
                    b = self.data.oMf[self.model.getFrameId(spec['child'], self.pin.BODY)]
                    transform = a.inverse().homogeneous @ b.homogeneous @ spec['offset']
                    quaternion = self.pin.Quaternion(transform[:3,:3]).coeffs()
                    if quaternion[3] < 0:
                        quaternion = -quaternion
                    item.update(position_m=transform[:3,3].tolist(), quaternion_xyzw=quaternion.tolist(),
                                matrix_row_major=transform.ravel().tolist(),
                                physically_verified=bool(source in ('joint_feedback','recorded_joint_feedback')
                                    and self.calibrated and self.model_verified and spec['calibrated']))
                poses[label] = item
            self.last_stamp = stamp
            self.sample = dict(stamp=stamp, received_at=received_at, source_now=source_now,
                               source=source, joints=values, frames=poses, links=links)
            self.reason = 'OK'
        except (ValueError, TypeError) as exc:
            self.invalidate(str(exc))
            raise

    def snapshot(self, now, source_now):
        try:
            self._clock(now)
            if not finite(source_now):
                raise ValueError('POSE_SOURCE_CLOCK')
            if self.sample is not None:
                s = self.sample
                if not -self.future <= source_now-s['stamp'] <= self.max_age or now-s['received_at'] > self.max_age:
                    raise ValueError('POSE_STALE')
        except ValueError as exc:
            self.invalidate(str(exc))
        result = dict(schema_version=1, kind='joint_based_kinematic_pose',
                      root_frame=self.root, model_sha256=self.sha256, reason=self.reason,
                      valid=False, frames={}, links={}, world_localization_available=False,
                      hardware_command_supported=False, calibration_verified=self.calibrated,
                      model_physically_verified=self.model_verified)
        if self.sample is not None:
            s = self.sample
            result.update(source=s['source'], stamp=s['stamp'], age_s=now-s['received_at'],
                          source_age_s=source_now-s['stamp'],
                          joint_positions_rad=dict(s['joints']), frames=copy.deepcopy(s['frames']),
                          links=copy.deepcopy(s['links']),
                          valid=all(v['valid'] for v in s['frames'].values()),
                          reason='OK' if all(v['valid'] for v in s['frames'].values()) else 'PARTIAL_OBSERVATION')
        return result
