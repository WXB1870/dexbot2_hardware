"""Two independent relative hand targets, sharing one fenced execution stream."""
import numpy as np
import uuid
import math
from .session import TeleopSession
from .vr.mapping import relative_target, pose_matrix


class IndependentArmsSession:
    def __init__(self, config, generation, selected_at, **_):
        self.cfg=config;self.generation=generation;self.selected_at=selected_at
        self.pair_max_skew_s=float(config.get('pair_max_skew_s',.02))
        if not math.isfinite(self.pair_max_skew_s) or self.pair_max_skew_s<=0:
            raise ValueError('VR_PAIR_MAX_SKEW')
        self.identity=uuid.uuid4().hex
        self.hands=[TeleopSession(dict(config,side=side,mapping_mode='robot_base'),())
                    for side in ('left','right')]
        self.mode='idle';self.seq=-1;self.stamp=0.;self.source=None
        self.axial=None;self.grasp_mode='independent:0';self.grasp_generation=0
        self.active_mask=0;self.anchor_input=self.anchor_tool=self.target=None
        self.anchors=[None,None];self.robot_anchors=[None,None]
        self.current_input=self.raw_input=None

    def ingest(self, left, right, now, *, age_checked=False):
        try:
            return self._ingest(left,right,now,age_checked)
        except ValueError:
            for hand in self.hands:
                if hand.pose_filter:hand.pose_filter.reset()
            raise

    def _ingest(self, left, right, now, age_checked):
        frames=(left,right)
        if left is None or right is None:
            raise ValueError('VR_PAIR_INVALID')
        if left.source_id != right.source_id or left.seq != right.seq:
            raise ValueError('VR_PAIR_MISMATCH')
        # Each ROS timestamp was rounded to float seconds independently.
        # Together their rounding errors can span one timestamp ULP.
        skew = abs(left.stamp-right.stamp)
        rounding = max(math.ulp(left.stamp), math.ulp(right.stamp))
        if not math.isfinite(skew) or skew > self.pair_max_skew_s + rounding:
            raise ValueError('VR_PAIR_SKEW')
        if min(left.stamp,right.stamp) <= self.selected_at:
            raise ValueError('VR_PAIR_INVALID')
        prepared = []
        for hand, frame in zip(self.hands, frames):
            try:
                prepared.append(hand._prepare_frame(frame, now, age_checked=age_checked))
            except ValueError as exc:
                raise ValueError(f"{exc}:{hand.cfg['side']}") from exc
        if any(item is None for item in prepared):
            return False
        previous=self.active_mask;mask=0;changed=False
        for i,(hand,frame) in enumerate(zip(self.hands,(left,right))):
            before=hand.generation
            hand._commit_frame(frame,*prepared[i])
            if hand.mode=='follow':mask|=1<<i
            if hand.generation!=before:
                changed=True;self.anchors[i]=self.robot_anchors[i]=None
        self.source,self.seq,self.stamp=left.source_id,left.seq,max(left.stamp,right.stamp)
        self.current_input=np.array([hand.filtered_pose for hand in self.hands])
        self.raw_input=np.array([hand.raw_pose for hand in self.hands])
        if changed or mask!=previous:
            self.grasp_generation+=1
            self.grasp_mode='independent:'+str(mask)
            self.reanchor(preserve_active=True)
        self.active_mask=mask;self.mode='follow' if mask else 'idle'
        self.anchor_input=self.current_input.copy() if mask else None
        if self.mode=='follow' and self.anchor_tool is not None:self.target=self.mapped_target()
        return True

    def reanchor(self, *, preserve_active=False):
        self.anchor_tool = self.target = None
        if not preserve_active:
            self._reset_hands(False)

    def _reset_hands(self, keep_grip):
        self.anchors = [None, None]
        self.robot_anchors = [None, None]
        for hand in self.hands:
            if hand.pose_filter:
                hand.pose_filter.reset()
            if not keep_grip:
                hand.mode = 'idle'
                hand.anchor_input = hand.anchor_robot = None
                hand.anchor_pending = False

    def suspend(self, *, keep_grip=False):
        """Discard both pose baselines; keep grip only for a recoverable hold."""
        self.anchor_tool = self.target = None
        self._reset_hands(keep_grip)
        if not keep_grip:
            self.active_mask = 0
            self.grasp_mode = 'independent:0'
            self.mode = 'idle'
            for hand in self.hands:
                hand.pressed_since = None
                hand.released = False

    def capture(self, poses):
        if self.mode!='follow':raise ValueError('INDEPENDENT_ARMS_NOT_ENGAGED')
        poses=np.asarray(poses,dtype=float)
        if poses.shape!=(2,4,4):raise ValueError('INDEPENDENT_ARMS_TARGET_LAYOUT')
        for i,pose in enumerate(poses):
            pose_matrix(tuple(pose.ravel()))
            if not self.active_mask&(1<<i):
                self.anchors[i]=None;self.robot_anchors[i]=pose.copy()
            elif self.anchors[i] is None:
                # FK capture can finish after several moving input samples.
                # Re-seed only the recaptured side; the other hand's baseline
                # and filter trajectory must survive its partner's release.
                hand=self.hands[i]
                if hand.pose_filter:
                    hand.pose_filter.reset()
                    hand.filtered_pose=hand.pose_filter.update(hand.raw_pose,hand.frame.stamp)
                    self.current_input[i]=hand.filtered_pose
                self.anchors[i]=self.current_input[i].copy()
                self.robot_anchors[i]=pose.copy()
        self.anchor_input=self.current_input.copy()
        self.anchor_tool=poses.copy();self.target=self.mapped_target()

    def mapped_target(self):
        targets=self.anchor_tool.copy()
        for i in range(2):
            if self.active_mask&(1<<i):
                targets[i]=np.asarray(relative_target(self.anchors[i].ravel(),self.current_input[i].ravel(),
                    self.robot_anchors[i].ravel(),self.cfg['position_scale'],mapping_mode='robot_base',
                    operator_yaw_rad=self.hands[i].mapping_yaw)).reshape(4,4)
        return targets
