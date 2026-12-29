"""ABI5 independent hand streams owned by the active device session."""
import math
import json
from pathlib import Path

# Wire order: thumb, index, middle, ring, little; tip, pitch, yaw.
# Orin obstacles_move/left_hand_home.json and left_arm/arm_config.py.
LEFT = (tuple(map(math.radians, [1.5,1.5,1.43]+[1.38,.53,0.]*4)),
        tuple(map(math.radians, [10.,14.,0.]+[20.,32.,0.]*4)))


SHARED_FLEXION = "shared_flexion_hold_yaw"


def right_poses(path):
    """Allow explicit flexion-only operation or a commissioned full pose."""
    if not path:
        return None
    d=json.loads(Path(path).read_text())
    if d == {"control": SHARED_FLEXION}:
        return SHARED_FLEXION
    if d.get('commissioned') is not True:
        return None
    names=[f'right_{f}_{a}' for f in ('thumb','index','middle','ring','little')
           for a in ('tip','pitch','yaw')]
    def pose(values):
        if set(values)!=set(names):
            raise ValueError('RIGHT_HAND_LAYOUT')
        q=[]
        for i,name in enumerate(names):
            v=values[name]
            if type(v) not in (float,int) or not (0,0,-15)[i%3]<=v<=(60,75,15)[i%3]:
                raise ValueError('RIGHT_HAND_LIMIT '+name)
            q.append(math.radians(v))
        return tuple(q)
    opened,closed=pose(d['open_deg']),pose(d['closed_deg'])
    if opened==closed:
        raise ValueError('RIGHT_HAND_IDENTICAL_POSES')
    for reference,pose_values in zip(LEFT,(opened,closed)):
        for j,x in enumerate(pose_values):
            if j%3!=2 and not math.isclose(x,reference[j],abs_tol=1e-9):
                raise ValueError("UNVERIFIED_FLEXION_PROFILE "+names[j])
    return opened,closed


MODES = {"position":0x22,"impedance":0x33,"force":0x44}
def mode_from_file(path):
    if not path:
        return 0x33
    text=Path(path).read_text().strip()
    if not text.startswith("mode=") or text[5:] not in MODES:
        raise ValueError("V18 手部模式仅允许 mode=impedance、mode=position 或 mode=force")
    return MODES[text[5:]]

class Grippers:
    """Independent, time-based hand setpoints on the paired V18 stream."""
    def __init__(self, channels, timeout, right=None, mode=0x33):
        self.mode=mode
        self.mode_bit={0x22:1,0x33:2,0x44:4}[mode]
        order = tuple(f'{side}_{finger}_{axis}' for side in ('left','right')
                      for finger in ('thumb','index','middle','ring','little')
                      for axis in ('tip','pitch','yaw'))
        if len(channels)!=48 or tuple(channels[18:])!=order:
            raise ValueError('V18_HAND_CHANNEL_LAYOUT')
        self.names = order[:15], order[15:]
        self.timeout = timeout
        self.hold_right_yaw = right == SHARED_FLEXION
        self.poses = LEFT, LEFT if self.hold_right_yaw else right
        self.reset()

    STREAM = 1 << 63
    TRAVEL = 3.5

    def reset(self):
        self.right_yaw = None
        self.confirmed=[False,False]
        self.ids = [0,0]
        self.target = [(),()]
        self.issued = [None,None]
        self.receipts=[0,0]
        self.terminal=[None,None]
        self.side_valid=[False,False]
        self.side_at=[-math.inf,-math.inf]
        self.retreat=[{},{}]
        self.busy = [False,False]
        self.standby = [False,False]
        self.arming = [False,False]
        self.blocked = [False,False]
        self.recovering = [0,0]
        self.failed_id = [0,0]
        self.retry = [False,False]
        self.outcome = ['idle' if p else 'disabled' for p in self.poses]
        self.status_at = -math.inf
        self.ready = False
        self.cancel()

    def cancel(self):
        self.confirmed=[False,False]
        self.neutral_seen = [False,False]
        self.last = [None,None]
        self.skip_sample()

    pause = cancel

    def skip_sample(self):
        # Drop unsent input. Never recreate a motion or renew a grip from cache.
        self.pending = None
        self.until = math.inf

    def opening_error(self, i, measured):
        if not measured or not self.target[i]:
            return ''
        delta=[abs(measured.get(n,math.nan)-x) for n,x in zip(self.names[i],self.target[i])]
        if not all(map(math.isfinite,delta)):
            return ''
        def excess(j):
            tol=(2. if j<3 else 4.) if self.mode==0x33 else 1.5
            return math.degrees(delta[j])-tol
        j=max((j for j in range(15) if self.mode!=0x33 or j%3!=2),key=excess)
        if excess(j)<=1e-9:
            return ''
        finger=('拇指','食指','中指','无名指','小指')[j//3]
        axis=('末节','弯曲','侧摆')[j%3]
        return f'，当前{finger}{axis}与指令相差 {math.degrees(delta[j]):.1f}°'

    def status(self, text, mono):
        self.ready = False
        self.side_valid=[False,False]
        try:
            d = dict(x.split('=',1) for x in text.split() if '=' in x)
            if any(d.get(k)!=v for k,v in dict(alive='1',ready='1',error='0',hand_pose='1',
                    hand_stream='5',hand_hold='1',hand_reset='1',hand_held_mask='0',write_enable='1',
                    arm_mode='2',state='3').items()):
                self.cancel()
                return
            mask=int(d['hand_modes'])
            if not (0<mask<8 and mask & self.mode_bit):
                self.cancel()
                return
        except (ValueError,KeyError):
            self.cancel()
            return
        if mono-self.status_at >= self.timeout:
            self.cancel()
        self.status_at = mono
        self.ready = True
        for i,side in enumerate('lr'):
            self.standby[i]=self.confirmed[i]=False
            if not self.poses[i]:
                continue
            # A bad receipt cannot grant motion or renew this side.
            try:
                aid,phase,result,actual=(int(d['hand_'+side+'_'+k])
                                         for k in ('action','phase','result','mode'))
            except (ValueError,KeyError):
                continue
            if self.mode==0x33 and phase==3 and result==2:
                self.neutral_seen[i]=False
                self.last[i]=None
                self.busy[i]=True
                self.outcome[i]='interrupted'
                continue
            if (not self.receipts[i]<=aid<=self.ids[i] or
                    (aid==self.receipts[i] and self.terminal[i] is not None and
                     (phase!=4 or result!=self.terminal[i])) or
                    (aid and (not aid & self.STREAM or ((aid>>55)&255)!=self.mode)) or
                    (phase in (2,5) and actual!=self.mode) or
                    (phase in (0,4) and actual!=0) or
                    (phase in (1,3) and actual not in (0,self.mode,-1)) or
                    (not aid and (phase or result)) or (aid and not (
                    (phase in (1,2,5) and result==0) or (phase in (3,4) and result in (1,2,3))))):
                continue
            if mono-self.side_at[i]>=self.timeout:
                self.neutral_seen[i]=False
                self.last[i]=None
            self.side_valid[i]=True
            self.side_at[i]=mono
            self.receipts[i]=aid
            self.terminal[i]=result if phase==4 else None
            self.confirmed[i]=phase in (2,5)
            self.standby[i]=aid==self.ids[i] and phase in (0,4) and actual==0
            self.arming[i] = phase==1 or (phase==0 and bool(self.ids[i]))
            self.busy[i] = phase in (1,2,3,5) or aid!=self.ids[i]
            if result in (2,3):
                if aid>self.failed_id[i]:
                    self.failed_id[i]=aid
                    self.blocked[i]=True
                    self.recovering[i]=0
                    self.last[i]=None
                    self.retry[i]=self.issued[i]!=0
                self.busy[i]=phase!=4 or bool(self.recovering[i])
            if self.recovering[i] and aid>=self.recovering[i] and result not in (2,3):
                self.recovering[i]=0
                self.blocked[i]=False
            self.outcome[i]=('idle','arming','moving','stopping',
                             ('','reached','stopped_short','timeout')[result],'holding')[phase]

    def observe(self, command, mono, until, measured=None, freeze=False):
        if (not self.ready or not 0<=mono-self.status_at<self.timeout or measured is None
                or command is None or len(command)!=2):
            self.cancel()
            return
        self.until = until
        self.pending = command,measured,freeze

    def _advance(self,i,v,raw,now):
        if not self.poses[i]:
            return
        v = 0. if v<=.02 else 1. if v>=.98 else v
        if not v:
            self.neutral_seen[i]=True
        if self.blocked[i] and v:
            self.retry[i]=True
        if not self.neutral_seen[i] or (not v and self.issued[i] is None):
            return
        if self.arming[i] and v:
            if self.ids[i]&2 and not self.blocked[i]:
                self.ids[i]+=1024
            self.last[i]=None
            return
        if self.blocked[i] and (v or not self.retry[i] or self.busy[i]):
            return
        q=tuple(raw.get(n,math.nan) for n in self.names[i])
        if not all(math.isfinite(x) for x in q):
            self.neutral_seen[i]=False
            self.last[i]=None
            return
        if self.last[i] is not None and now-self.last[i]<.009:
            return
        dt=.02 if self.last[i] is None else min(.05,now-self.last[i])
        self.last[i]=now
        if 0<v<1 and self.issued[i] is not None and abs(v-self.issued[i])<.01:
            v=self.issued[i]
        hold_yaw = i == 1 and self.hold_right_yaw
        if hold_yaw and (self.right_yaw is None or (v and not self.busy[i] and not self.issued[i])):
            # Latch feedback once per grasp. Do not mirror left yaw or chase noise.
            if any(abs(x)>math.radians(15) for x in q[2::3]):
                self.neutral_seen[i]=False
                self.last[i]=None
                return
            self.right_yaw=q[2::3]
        opened,closed=self.poses[i]
        releasing=not v and self.issued[i] not in (None,0)
        # In impedance mode, backing off the trigger must never build
        # additional flexion on a lagging finger. Cap each axis separately
        # until the operator explicitly deepens the squeeze again.
        easing = self.mode==0x33 and self.issued[i] is not None and 0<v<self.issued[i]
        if not v or not self.issued[i] or v>self.issued[i]:
            self.retreat[i].clear()
        prev=q if releasing or self.blocked[i] or not self.target[i] else self.target[i]
        target=[]
        for j,(a,b,x) in enumerate(zip(opened,closed,prev)):
            if hold_yaw and j%3==2:
                target.append(self.right_yaw[j//3])
                continue
            depth,duration=v,self.TRAVEL
            if j<3:
                depth=max(0.,(0.53+31.47*v-20.)/12.)
                duration*=12./31.47
                if sum(q[k] for k in (4,7,10,13))/4 < math.radians(20):
                    depth=0.
            goal=a+(b-a)*depth
            delta=max(abs(b-a),math.radians(1))*dt/duration
            # A free axis may still be travelling to the new, shallower goal.
            # Only limit axes already lagging by more than a commanded step.
            if easing and (x-q[j])*(b-a)>0 and abs(x-q[j])>delta:
                self.retreat[i][j]=x
            if j in self.retreat[i]:
                bound=self.retreat[i][j]
                goal=min(goal,bound) if b>=a else max(goal,bound)
            # Contact can leave the upstream setpoint beyond the actual finger.
            # A partial retreat must not unwind that invisible travel first.
            if (self.issued[i] is not None and 0<v<self.issued[i] and
                    (x-q[j])*(b-a)>0 and (goal-q[j])*(b-a)<0):
                x=q[j]
            y=max(x-delta,min(x+delta,goal))
            target.append(max(math.radians((0,0,-15)[j%3]),min(y,math.radians((60,75,15)[j%3]))))
        target=tuple(target)
        self.issued[i]=v
        if not v and not releasing and not self.blocked[i] and self.target[i]:
            # Once all flexion requests are final, a yaw-only difference must
            # not restart opening or keep resetting the settling timer.
            if target==self.target[i] or (self.mode==0x33 and all(
                    self.target[i][j]==opened[j] for j in range(15) if j%3!=2)):
                return
        self.target[i]=target
        self.ids[i]=self.STREAM | (self.mode<<55) | ((self.ids[i]+1024)&~1023) | (round(v*255)<<2) | (2 if v else 0) | int(self.blocked[i])
        if self.blocked[i]:
            self.recovering[i]=self.ids[i]
            self.retry[i]=False
        self.busy[i]=True

    def targets(self, mono, active):
        # Consume the sample and its deadline together. An expired unsent
        # sample still cancels. RT owns expiry once a grasp has been issued.
        pending, until = self.pending, self.until
        self.skip_sample()
        if not active or mono>=until or not self.ready or not 0<=mono-self.status_at<self.timeout:
            self.cancel()
        elif pending:
            command,raw,freeze=pending
            for i,v in enumerate(command):
                if (not self.poses[i] or not self.side_valid[i] or
                        not 0<=mono-self.side_at[i]<self.timeout or
                        type(v) not in (float,int) or not 0<=v<=1):
                    self.last[i]=None
                    continue
                if freeze and v>.02:
                    # A restricted sample may only hold an existing grasp or release.
                    if self.neutral_seen[i] and self.issued[i] and not self.blocked[i]:
                        self.ids[i]+=1024
                        self.last[i]=mono
                    continue
                self._advance(i,v,raw,mono)
        return self.target[0],self.target[1],tuple(self.ids)
