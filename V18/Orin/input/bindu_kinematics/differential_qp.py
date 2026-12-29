"""Sequential bounded QP for single-arm pose candidates; no device output.

Each linearized solve constrains the total displacement from the request seed,
not just the last iteration. Posture is soft; no wrist or elbow is locked.
This is position IK, not a velocity/acceleration controller or global planner.
"""
import time
import numpy as np
from bindu_contracts.teleoperation import IKResult
from .model import ArmModel
from .collision import CollisionModel


class DifferentialQPIK:
    def __init__(self, config):
        import casadi as ca
        self.cfg, self.arm = config, ArmModel(config)
        n = len(self.arm.names)
        self.collision = CollisionModel(self.arm, config['collision']) if 'collision' in config else None
        if self.collision and not config.get('measured_context', False):
            raise ValueError('IK_COLLISION_REQUIRES_MEASURED_CONTEXT')
        self.reference = np.asarray(config.get('posture_reference', np.zeros(n)), dtype=float)
        self.posture = np.asarray(config.get('posture_weights', np.full(n, .02)), dtype=float)
        self.weights = np.array([config.get('position_weight', 500.)]*3 +
                                [config.get('rotation_weight', 50.)]*3)
        self.damping = float(config.get('qp_damping', .01))
        self.trust = float(config.get('qp_trust_step', .10))
        self.iterations = int(config.get('qp_iterations', 30))
        self.smooth = float(config['smooth_weight'])
        if (self.reference.shape != (n,) or self.posture.shape != (n,) or
                not np.isfinite(self.reference).all() or not np.isfinite(self.posture).all() or
                (self.reference < self.arm.lower).any() or (self.reference > self.arm.upper).any() or
                (self.posture < 0).any() or not np.isfinite(self.weights).all() or (self.weights <= 0).any() or
                not np.isfinite([self.damping, self.trust, self.smooth]).all() or
                self.damping <= 0 or self.trust <= 0 or self.smooth < 0 or self.iterations <= 0 or
                any(not np.isfinite(config[k]) or config[k] <= 0 for k in
                    ('max_joint_step','solve_timeout','position_tolerance','rotation_tolerance'))):
            raise ValueError('IK_INVALID_QP_CONFIG')
        self.qp = ca.conic('arm_step', 'proxqp', {'h': ca.Sparsity.dense(n,n), 'a': ca.Sparsity(0,n)},
                           {'error_on_fail':False, 'proxqp':{'verbose':False,'eps_abs':1e-10,'eps_rel':1e-10}})
        self.diagnostics = {}

    def error(self, target, actual):
        return np.r_[target[:3,3]-actual[:3,3],
                     np.asarray(self.arm.pin.log3(target[:3,:3] @ actual[:3,:3].T)).reshape(3)]

    def cost(self, q, seed, target, context):
        error = self.error(target, self.arm.fk(q, context))
        return float(error @ (self.weights*error) +
                     np.sum(self.posture*(q-self.reference)**2) + self.smooth*np.sum((q-seed)**2))

    def solve(self, request):
        start = time.monotonic()
        self.diagnostics = dict(iterations=0, solver='differential_qp', collision_checked=False)
        try:
            seed = np.asarray(request.seed, dtype=float)
            if (tuple(request.names) != self.arm.names or seed.shape != self.arm.lower.shape or
                    not np.isfinite(seed).all() or (seed < self.arm.lower).any() or (seed > self.arm.upper).any()):
                raise ValueError('IK_INVALID_SEED')
            context = np.asarray(request.context if request.context else self.arm.context_default, dtype=float)
            if ((self.cfg.get('measured_context',False) and self.arm.context_names and not request.context) or
                    context.shape != (len(self.arm.context_names),) or not np.isfinite(context).all() or
                    (context < self.arm.full.lowerPositionLimit[self.arm.context_indices]).any() or
                    (context > self.arm.full.upperPositionLimit[self.arm.context_indices]).any()):
                raise ValueError('IK_INVALID_CONTEXT')
            target = np.asarray(request.target,dtype=float).reshape(4,4) if request.target else self.arm.fk(seed,context)
            rotation = target[:3,:3]
            if (not np.isfinite(target).all() or not np.allclose(target[3],[0,0,0,1]) or
                    not np.allclose(rotation.T@rotation,np.eye(3),atol=1e-3) or
                    not np.isclose(np.linalg.det(rotation),1.,atol=1e-3)):
                raise ValueError('IK_INVALID_TARGET')
            if self.collision and not self.collision.safe(seed,context):
                raise ValueError('IK_COLLISION_SEED')
            q = seed.copy()
            lower = np.maximum(self.arm.lower, seed-self.cfg['max_joint_step'])
            upper = np.minimum(self.arm.upper, seed+self.cfg['max_joint_step'])
            initial_error = self.error(target,self.arm.fk(q,context))
            # An unchanged clutch anchor must not cause autonomous posture drift.
            if request.target and np.linalg.norm(initial_error) > 1e-8:
                for iteration in range(self.iterations):
                    if time.monotonic()-start > self.cfg['solve_timeout']:
                        raise ValueError('IK_TIMEOUT')
                    pose = self.arm.fk(q,context)
                    error = self.error(target,pose)
                    j = self.arm.jacobian(q,context)
                    j[3:] = self.arm.pin.Jlog3(rotation@pose[:3,:3].T) @ j[3:]
                    h = j.T @ (self.weights[:,None]*j) + np.diag(self.posture+self.smooth+self.damping)
                    g = -j.T@(self.weights*error)+self.posture*(q-self.reference)+self.smooth*(q-seed)
                    lb, ub = np.maximum(lower-q,-self.trust), np.minimum(upper-q,self.trust)
                    answer = self.qp(h=h,g=g,lbx=lb,ubx=ub)
                    if not self.qp.stats()['success']:
                        raise ValueError('IK_QP_FAILED')
                    delta = np.asarray(answer['x']).ravel()
                    if not np.isfinite(delta).all():
                        raise ValueError('IK_QP_FAILED')
                    if (delta < lb-1e-8).any() or (delta > ub+1e-8).any():
                        raise ValueError('IK_QP_BOUND_VIOLATION')
                    self.diagnostics['iterations'] = iteration+1
                    if np.max(np.abs(delta)) < 1e-6:
                        break
                    cost = self.cost(q,seed,target,context)
                    for fraction in (1., .5, .25, .125, .0625):
                        trial = q+fraction*delta
                        if (trial < lower-1e-8).any() or (trial > upper+1e-8).any():
                            raise ValueError('IK_QP_BOUND_VIOLATION')
                        # Remove sub-ulp active-bound overshoot before the next
                        # QP; otherwise a nominal zero bound can become inverted.
                        trial = np.clip(trial,lower,upper)
                        if self.cost(trial,seed,target,context) < cost-1e-12:
                            q = trial
                            break
                    else:
                        break
            actual = self.arm.fk(q,context)
            error = self.error(target,actual)
            pe, re = float(np.linalg.norm(error[:3])), float(np.linalg.norm(error[3:]))
            self.diagnostics.update(position_error_m=pe,rotation_error_rad=re,
                min_limit_margin_rad=float(np.min(np.minimum(q-self.arm.lower,self.arm.upper-q))))
            if (not np.isfinite(q).all() or (q < lower-1e-8).any() or (q > upper+1e-8).any()):
                raise ValueError('IK_QP_BOUND_VIOLATION')
            if pe > self.cfg['position_tolerance'] or re > self.cfg['rotation_tolerance']:
                raise ValueError('IK_RESIDUAL')
            if self.collision and not self.collision.segment_safe(seed,q,context):
                raise ValueError('IK_COLLISION_PATH')
            self.diagnostics['collision_checked'] = self.collision is not None
            elapsed = time.monotonic()-start
            if elapsed > self.cfg['solve_timeout']:
                raise ValueError('IK_TIMEOUT')
            return IKResult(request,True,'OK',tuple(q),tuple(actual.ravel()),pe,re,elapsed)
        except (ValueError,RuntimeError) as exc:
            self.diagnostics['failure_detail'] = str(exc)
            return IKResult(request,False,str(exc) if isinstance(exc,ValueError) else 'IK_QP_FAILED',
                            elapsed=time.monotonic()-start)
