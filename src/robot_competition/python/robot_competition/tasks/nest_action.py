"""Right-arm-only standard policy; object poses are observations, never writable state."""
import mujoco
import numpy as np
from .food_boxes import GRASP_ROTATION, HEIGHT, R_TOP, R_BOTTOM, WALL
from .food_boxes import HOME_ROTATIONS

CLOSURE = 100
# Place the closed pad across the rolled lip with horizontal overlap margin.
# The vertical target includes the measured loaded-arm tracking deflection.
GRIP_OFFSET = np.array([-R_TOP,0.,HEIGHT+.003])
APPROACH_OFFSET = np.array([-.08,0.,.10])
# The inner bucket wall clears the outer rolled rim at this vertical separation.
NEST_STEP = HEIGHT+.001-WALL-(R_TOP-.005-R_BOTTOM)*(HEIGHT-WALL)/(R_TOP-R_BOTTOM)+.001


def yaw_matrix(angle):
    c,s = np.cos(angle),np.sin(angle)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


def nested_group(source, parents):
    group={source}
    for _ in range(2):
        group.update(i for i,p in enumerate(parents) if p in group)
    return group


def approach_yaw(position, state=None, ignored=()):
    # First keep the entire low approach ray outside a conservative torso corner.
    reach = .225-GRIP_OFFSET[0]-APPROACH_OFFSET[0]
    base = (0. if position[0]-reach>=.17 or position[1]<=-.30
            else float(np.arctan2(position[1]+.30,position[0]-.17)))
    if state is None:
        return base
    geometry=np.asarray(state["grip_geometry"])
    low=geometry[:,0]+GRIP_OFFSET+[-.08,0,0]
    high=geometry[:,1]+GRIP_OFFSET
    boxes=np.asarray(state["boxes"])
    bounds=np.asarray(state["box_bounds"])
    # Search either side of the bucket, but never route the wrist through the
    # torso corner. A tall finished stack may obstruct the originally preferred side.
    for angle in sorted(np.deg2rad(np.arange(-60,61,2)),key=abs):
        c,s=np.cos(angle),np.sin(angle)
        if position[0]-reach*c<.17:
            crossing=(position[0]-.17)/c
            if max(position[1]-crossing*s,position[1]-reach*s)>-.30:
                continue
        clear=True
        for i,box in enumerate(boxes):
            if i in ignored:
                continue
            overlap=(low[:,2]+position[2]<=bounds[i,1,2]+.005)&(
                high[:,2]+position[2]>=bounds[i,0,2]-.005)
            relative=yaw_matrix(-angle)@(box-np.asarray(position))
            gap=np.maximum(np.maximum(low[:,:2]-relative[:2],relative[:2]-high[:,:2]),0.)
            radius=R_TOP+.008+HEIGHT*np.sqrt(max(0.,1-state["box_up"][i][2]**2))
            if np.any(overlap & (np.linalg.norm(gap,axis=1)<radius+.005)):
                clear=False
                break
        if clear:
            return float(angle)
    raise RuntimeError("No clear rim approach for the observed bucket geometry")



class NestAction:
    def __init__(self):
        self.phase = "start"
        self.move = 0
        self.source = self.destination = None
        self.begin = 0.
        self.target = self.origin = self.last = None
        self.opening = 0
        self.closure = CLOSURE
        self.grasp_yaw = 0.
        self.grip_offset = GRIP_OFFSET.copy()
        self.carried_group = set()
        self.stable_since = None
        self.quaternion = np.zeros(4)
        self.grasp_q = np.zeros(4)
        mujoco.mju_mat2Quat(self.grasp_q, GRASP_ROTATION.ravel())
        mujoco.mju_mat2Quat(self.quaternion, HOME_ROTATIONS["r"].ravel())

    def select_grasp(self, state):
        self.carried_group = nested_group(self.source,state["parents"])
        self.grasp_yaw = approach_yaw(state["boxes"][self.source],state,self.carried_group)
        rotation = yaw_matrix(self.grasp_yaw)
        self.grip_offset = rotation @ GRIP_OFFSET
        mujoco.mju_mat2Quat(self.grasp_q, (rotation @ GRASP_ROTATION).ravel())
        self.closure = 92 if len(self.carried_group)>1 else CLOSURE

    def approach(self, state, t):
        self.select_grasp(state)
        point = np.asarray(state["boxes"][self.source])
        self.transition("approach", t,
                        point+self.grip_offset+yaw_matrix(self.grasp_yaw)@APPROACH_OFFSET, 1.)

    def recover(self, state, t, actual):
        self.opening = 0
        self.transition("recover", t, self.last+yaw_matrix(self.grasp_yaw)@[-.08,0,.04], 1.)

    def transition(self, phase, t, target, duration):
        self.phase, self.begin = phase, t
        self.origin, self.target = self.last.copy(), np.asarray(target, dtype=float)
        self.origin_q = self.quaternion.copy()
        distance = np.linalg.norm(self.target-self.origin)
        velocity = .14 if phase in ("lower", "reach", "insert") else .28 if phase in ("lift", "transfer") else .34
        acceleration = .75
        # Peak velocity and acceleration of the quintic profile.
        self.duration = max(duration, 1.875*distance/velocity, np.sqrt(5.78*distance/acceleration))
        # Limit wrist rotation as well as translation, including the first approach.
        angle = 2*np.arccos(np.clip(abs(np.dot(self.origin_q,self.grasp_q)),0,1))
        if phase != "clear":
            self.duration = max(self.duration,1.875*angle/.5)
        self.stable_since = None

    def command(self, state, age=0.):
        t = state["elapsed"] + min(age,.05)
        boxes = np.asarray(state["boxes"])
        if self.phase == "start":
            self.last = np.array(state["right_tip"])
            self.transition("clear",t,[.40,-.20,1.06],1.2)
        alpha=min(1.,max(0.,(t-self.begin)/self.duration))
        blend=alpha**3*(10-15*alpha+6*alpha**2)
        self.last=self.origin+blend*(self.target-self.origin)
        goal=self.grasp_q.copy()
        if self.phase=="clear":
            mujoco.mju_mat2Quat(goal, HOME_ROTATIONS["r"].ravel())
        if np.dot(self.origin_q,goal)<0:goal=-goal
        self.quaternion=(1-blend)*self.origin_q+blend*goal
        self.quaternion/=np.linalg.norm(self.quaternion)
        if self.phase=="transfer":
            angle = self.transfer_yaw0+blend*(self.grasp_yaw-self.transfer_yaw0)
            rotation = yaw_matrix(angle)
            self.last = self.transfer_center0+blend*(self.transfer_center1-self.transfer_center0)
            self.last += rotation @ self.transfer_local_offset
            mujoco.mju_mat2Quat(self.quaternion, (rotation @ GRASP_ROTATION).ravel())
        if self.phase=="close":
            self.opening=self.closure*blend
        elif self.phase=="release":
            self.opening=self.closure+(85-self.closure)*blend
        elif self.phase=="open":
            self.opening=85*(1-blend)
        actual=np.array(state["right_tip"])
        settled=np.linalg.norm(actual-self.target)<(.006 if self.phase in ("lower","align") else .012)
        if self.phase=="reach":
            # Radial overlap at the thin rim needs tighter horizontal accuracy;
            # the open finger gap tolerates the measured vertical servo deflection.
            settled=(np.linalg.norm(actual[:2]-self.target[:2])<.002
                     and abs(actual[2]-self.target[2])<.004)
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation,self.quaternion)
        angle = np.arccos(np.clip((np.trace(np.asarray(state["right_rotation"]).T
                                         @rotation.reshape(3,3))-1)/2,-1,1))
        settled = settled and angle < np.deg2rad(2)
        if self.phase=="close" and alpha>=1:
            touching = all(self.carried_group.intersection(group) for group in state["grip_contacts"])
            self.stable_since = (self.stable_since if self.stable_since is not None else t) if touching else None
            settled = self.stable_since is not None and t-self.stable_since>=.10
            if not settled and t-self.begin>self.duration+1.5:
                self.recover(state,t,actual)
                return self.last.tolist()
        if self.phase=="release":
            settled = state["gripper"] < -.05
        if self.phase=="open":
            settled = state["gripper"] < -.35
        if self.phase in ("align", "insert"):
            velocities = np.asarray(state["box_velocity"])
            up = np.asarray(state["box_up"])
            # Verify the real stack has settled before releasing the rim.
            supported = (state["supported"][self.source]
                         and state["parents"][self.source] == self.destination
                         and np.max(np.linalg.norm(velocities[:,:3],axis=1)) < .035
                         and np.dot(up[self.source], up[self.destination]) > np.cos(np.deg2rad(8))
                         and np.min(up[:,2]) > np.cos(np.deg2rad(15)))
            self.stable_since = (self.stable_since if self.stable_since is not None else t) if supported else None
            nested_stable = self.stable_since is not None and t-self.stable_since >= .15
            if nested_stable:
                # Real contact can finish nesting before the planned descent.
                # Hold the observed hand pose and release; do not keep pushing.
                self.last = actual.copy()
                self.opening = self.closure
                self.transition("release", t, actual, .4)
                return self.last.tolist()
            if self.phase == "insert":
                settled = False
        if self.phase == "settle":
            velocities = np.asarray(state["box_velocity"])
            settled = (np.max(np.linalg.norm(velocities[:,:3],axis=1)) < .035
                       and sum(parent>=0 for parent in state["parents"])==2)
        if alpha>=1 and settled:
            if self.phase=="clear":
                # Random order is a preference. A blocked bucket is moved after a
                # reachable neighbour, rather than forcing the hand through it.
                order=list(state["order"])
                for source in order:
                    self.source=source
                    try:
                        self.select_grasp(state)
                        break
                    except RuntimeError:
                        continue
                else:
                    raise RuntimeError("No collision-free bucket approach is available")
                order=[self.source]+[i for i in order if i!=self.source]
                self.moves=[(order[0],order[1])]
                # Move one bucket at a time: an unrestrained nested pair has no
                # rigid grasp and can tip around the outer bucket's held rim.
                self.moves.append((order[2],order[0]))
                self.source,self.destination=self.moves[0]
                self.approach(state,t)
            elif self.phase=="approach":
                self.transition("lower",t,boxes[self.source]+self.grip_offset
                                +yaw_matrix(self.grasp_yaw)@[-.08,0,0],1.)
            elif self.phase=="lower":
                self.transition("reach",t,boxes[self.source]+self.grip_offset,1.)
            elif self.phase=="reach":
                self.opening=0
                self.transition("close",t,self.last,.65)
            elif self.phase=="close":
                bounds = np.asarray(state["box_bounds"])
                others = [i for i in range(3) if i not in self.carried_group]
                self.clearance = max(bounds[i,1,2] for i in others)+.035
                bottom = min(bounds[i,0,2] for i in self.carried_group)
                # Budget the 12 mm arrival tolerance plus 8 mm of loaded grasp
                # deflection up front, instead of stopping and starting a second lift.
                self.transition("lift",t,self.last+[0,0,max(0.,self.clearance-bottom)+.020],1.5)
            elif self.phase=="lift":
                bounds = np.asarray(state["box_bounds"])
                held = (all(self.carried_group.intersection(group) for group in state["grip_contacts"])
                        and np.linalg.norm(actual-boxes[self.source]-self.grip_offset)<.04)
                if not held:
                    # Re-observe and retry the real grasp rather than moving an ungrasped bowl.
                    self.recover(state,t,actual)
                elif min(bounds[i,0,2] for i in self.carried_group)<self.clearance:
                    # Finger compliance changes the real held offset. Finish
                    # lifting from observed object clearance before translating.
                    deficit=self.clearance-min(bounds[i,0,2] for i in self.carried_group)
                    self.transition("lift",t,self.last+[0,0,deficit+.012],.3)
                else:
                    self.carried_offset=actual-boxes[self.source]
                    self.transfer_yaw0 = self.grasp_yaw
                    self.transfer_local_offset = yaw_matrix(-self.grasp_yaw) @ self.carried_offset
                    # Preserve the commanded endpoint despite real servo tracking lag.
                    self.transfer_center0 = self.last-self.carried_offset
                    self.transfer_center1 = boxes[self.destination].copy()
                    self.transfer_center1[2] = self.transfer_center0[2]
                    self.grasp_yaw = approach_yaw(boxes[self.destination]+[0,0,NEST_STEP],state,
                        self.carried_group | nested_group(self.destination,state["parents"]))
                    rotation = yaw_matrix(self.grasp_yaw)
                    self.grip_offset = rotation @ GRIP_OFFSET
                    mujoco.mju_mat2Quat(self.grasp_q,(rotation@GRASP_ROTATION).ravel())
                    target = self.transfer_center1+rotation@self.transfer_local_offset
                    self.transition("transfer",t,target,1.8)
                    angle = abs(self.grasp_yaw-self.transfer_yaw0)
                    radius = np.linalg.norm(self.transfer_local_offset[:2])
                    length = np.linalg.norm(self.transfer_center1-self.transfer_center0)+radius*angle
                    self.duration = max(self.duration,1.875*length/.28,1.875*angle/.5,
                        np.sqrt((5.78*length+radius*(1.875*angle)**2)/.75))
            elif self.phase=="transfer":
                offset=actual-boxes[self.source]
                if np.linalg.norm(offset-yaw_matrix(self.grasp_yaw)@self.transfer_local_offset)>.04:
                    self.recover(state,t,actual)
                else:
                    self.carried_offset=offset
                    self.transition("align",t,np.r_[boxes[self.destination,:2]+offset[:2],self.last[2]],.4)
            elif self.phase=="align":
                self.carried_offset=actual-boxes[self.source]
                self.transition("insert",t,boxes[self.destination]+self.carried_offset+[0,0,NEST_STEP],1.4)
            elif self.phase=="release":
                self.transition("retreat",t,self.last+yaw_matrix(self.grasp_yaw)@[-.08,0,.03],1.)
            elif self.phase=="retreat":
                self.transition("open",t,self.last,.4)
            elif self.phase=="open":
                if sum(parent>=0 for parent in state["parents"])==2:
                    self.transition("settle",t,self.last,.4)
                else:
                    if self.move==0:
                        self.source,self.destination=self.moves[1]
                    else:
                        # Replan from the actual remaining groups after a slip.
                        roots=[i for i in state["order"] if state["parents"][i]<0]
                        self.source,self.destination=roots[:2]
                    self.move+=1
                    self.opening=0
                    self.approach(state,t)
            elif self.phase=="recover":
                self.approach(state,t)
            elif self.phase=="settle":
                self.phase="finished"
        return self.last.tolist()
