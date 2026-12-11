"""Gazebo world controller. Arm and cargo acknowledgments use measured link poses."""
import json
import math
import os
import traceback
from itertools import combinations
from pathlib import Path

from gz.math7 import Pose3d, Vector3d
from gz.sim8 import Joint, Link, Model, World

from warehouse.equipment import (BELT_END, BOX_SIZE, CLEAR, GRIP_HEIGHT, HOME, INITIAL_ADVANCE,
                                 JAW_OPEN, OPEN_GAP_MIN, PAD_DROP, PAD_HALF, PAD_OFFSET,
                                 PITCH_BOX, belt_pose, deck_pose,
                                 home_angles, tool_angles)
from warehouse.mission import Mission
from warehouse.planner import BOXES, FLOOR, FULL, PITCH, PORT, RACKS, STARTS, xy
from warehouse.world import OVERVIEW, camera_pose

ARRIVAL = 0.011
SPEED = 1.48


def xyz(link, ecm):
    p = link.world_pose(ecm).pos()
    return p.x(), p.y(), p.z()


def cell_at(point):
    return round(point[0]/PITCH+5), round(point[1]/PITCH+3)


class WarehouseSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.world = World(entity)
        self.out = Path(os.environ['WAREHOUSE_RUN_DIR'])
        self.trace = (self.out/'trace.jsonl').open('w', buffering=1)
        self.ready = self.failed = self.finished = False

    def emit(self, kind, **data):
        self.trace.write(json.dumps(dict(t=round(self.now,4),kind=kind,**data),ensure_ascii=False)+'\n')

    def initialize(self, ecm):
        def model(name):
            m = Model(self.world.model_by_name(ecm,name))
            if not m.valid(ecm):
                raise RuntimeError(f'Missing Gazebo model {name}')
            return m
        models = [model(f'R{i+1}') for i in range(5)]
        self.bases = [Link(m.canonical_link(ecm)) for m in models]
        self.tools = [Link(m.link_by_name(ecm,'wrist')) for m in models]
        self.joints = [[Joint(m.joint_by_name(ecm,j+'_joint')) for j in ('shoulder','elbow','slide','wrist','left_jaw','right_jaw')] for m in models]
        self.fingers = [[Link(m.link_by_name(ecm,j)) for j in ('left_jaw','right_jaw')] for m in models]
        self.opening = [JAW_OPEN]*len(models)
        self.boxes = {name:model('box_'+name) for name in BOXES}
        self.box_links = {n:Link(m.canonical_link(ecm)) for n,m in self.boxes.items()}
        self.hazard = model('aisle_obstruction')
        self.hazard_link = Link(self.hazard.canonical_link(ecm))
        self.camera = model('director_camera')
        self.view = 'overview'
        self.anchors = {name:('belt',i) for i,name in enumerate(BOXES)}
        self.angles = [home_angles() for _ in models]
        self.charge_sessions = {}
        self.advance = 0.0
        self.min_sep = math.inf
        self.max_grip = self.max_release = 0.0
        self.samples = 0
        self.last_log = -1
        self.m = Mission(self.emit)
        self.executor = self.m.run()
        self.command = None
        self.answer = None
        self.waypoints = STARTS
        self.arm_stage = ''
        self.ready = True
        self.emit('initial',positions=STARTS, batteries=self.m.charge,
                  box_positions={n:xyz(link,ecm) for n,link in self.box_links.items()})

    def set_camera(self, ecm, view, pose):
        self.view = view
        self.camera.set_world_pose_cmd(ecm,Pose3d(*pose))

    def focus(self, ecm, view, target, offset):
        eye = tuple(a+b for a,b in zip(target,offset))
        self.set_camera(ecm,view,camera_pose(eye,target))

    def pads(self, ecm, robot):
        # Transform the inside centre of each rubber pad from its actual Gazebo link.
        points = []
        for side,link in zip((-1,1),self.fingers[robot]):
            pose = link.world_pose(ecm)
            local = Vector3d(side*(PAD_OFFSET-PAD_HALF),0,-PAD_DROP)
            p = pose.pos()+pose.rot().rotate_vector(local)
            points.append((p.x(),p.y(),p.z()))
        return points

    def sync_cargo(self, ecm, points):
        for name,(anchor,owner) in self.anchors.items():
            if anchor == 'belt':
                pos = belt_pose(owner,self.advance)
            elif anchor == 'deck':
                pos = deck_pose(points[owner])
            elif anchor == 'jaws':
                left,right = self.pads(ecm,owner)
                if abs(math.dist(left,right)-BOX_SIZE[0]) > 0.012:
                    raise RuntimeError('Gripper opened during loaded transfer')
                x,y,z = ((a+b)/2 for a,b in zip(left,right))
                pos = (x,y,z-(GRIP_HEIGHT-PAD_DROP))
            else:
                # After opening at a rack, only gravity and shelf contacts support the carton.
                continue
            link = self.box_links[name]
            link.set_linear_velocity(ecm,Vector3d(0,0,0))
            link.set_angular_velocity(ecm,Vector3d(0,0,0))
            link.add_world_force(ecm,Vector3d(0,0,9.81))  # 1 kg constrained carton
            self.boxes[name].set_world_pose_cmd(ecm,Pose3d(*pos,0,0,0))

    def begin_arm(self, ecm, cmd, points):
        robot, box, action = cmd['robot'], cmd['box'], cmd['action']
        source = xyz(self.box_links[box],ecm)
        if action == 'pickup':
            expected_anchor = 'belt', ord(box)-65
            destination = deck_pose(points[robot])
            if abs(source[0]-BELT_END) > 0.015 or self.m.queue[0] != box:
                raise RuntimeError('Box is not at the single release stop')
        elif action == 'handoff':
            expected_anchor = 'deck', cmd['donor']
            destination = deck_pose(points[robot])
        else:
            expected_anchor = 'deck', robot
            slot = self.m.job(box).slot
            if cmd['slot'] != slot.id or self.m.cells[robot] != slot.approach:
                raise RuntimeError('Unreserved shelf or incorrect aisle')
            destination = slot.surface
        if self.anchors[box] != expected_anchor:
            raise RuntimeError('Arm requested a parcel it cannot access')
        base = points[robot]
        home = (base[0]+HOME[0],base[1]+HOME[1],HOME[2])
        source_top = (*source[:2],source[2]+GRIP_HEIGHT)
        destination_top = (*destination[:2],destination[2]+GRIP_HEIGHT)
        source_up = (*source[:2],CLEAR)
        dest_up = (*destination[:2],CLEAR)
        self.stages = [
            (0.65, source_up, 'approach'), (0.52, source_top, 'lower'),
            (0.65, source_top, 'clamp'), (0.56, source_up, 'lift'),
            (0.92, dest_up, 'swing'), (0.56, destination_top, 'place'),
            (0.68, destination_top, 'release'), (0.45, dest_up, 'retract'),
            (0.55, home, 'park')]
        self.stage_idx = 0
        self.start_stage(base,robot)
        self.destination = destination
        mid = ((source[0]+destination[0]+base[0])/3,(source[1]+destination[1]+base[1])/3,1.00)
        offset = (0.70,-2.70,1.25)
        if action == 'handoff':
            offset = (0.25,-3.15,1.55)
        elif action == 'delivery':
            offset = (1.55,3.10 if base[1]>0 else -3.10,1.90)
        self.focus(ecm,action,mid,offset)
        self.emit('arm_start', action=action, robot=robot, box=box, source=source,
                  destination=destination, donor=cmd.get('donor'), slot=cmd.get('slot'))

    def start_stage(self, base, robot):
        _,point,self.arm_stage = self.stages[self.stage_idx]
        self.stage_start = self.now
        self.q0 = self.angles[robot]
        q = tool_angles(base,point)
        # Take the shorter yaw arc, maintaining continuity across the wrap.
        yaw = self.q0[0]+math.remainder(q[0]-self.q0[0],2*math.pi)
        self.q1 = (yaw,q[1],q[2])

    def actuate(self, ecm, cmd, points):
        r, box = cmd['robot'],cmd['box']
        duration,target,stage = self.stages[self.stage_idx]
        u = min(1,(self.now-self.stage_start)/duration)
        f = u*u*(3-2*u)
        self.angles[r] = tuple(a+(b-a)*f for a,b in zip(self.q0,self.q1))
        if stage == 'clamp':
            self.opening[r] = (1-f)*JAW_OPEN
        elif stage == 'release':
            self.opening[r] = f*JAW_OPEN
        if u < 1:
            return False
        tip = xyz(self.tools[r],ecm)
        error = math.dist(tip,target)
        if error > 0.018:
            if self.now-self.stage_start > duration+0.9:
                raise RuntimeError(f'{stage} tool failed to settle R{r+1}: {tip}, expected {target}')
            return False
        pads = self.pads(ecm,r)
        jaw_gap = math.dist(*pads)
        cargo = xyz(self.box_links[box],ecm)
        if stage == 'lower' and jaw_gap < OPEN_GAP_MIN:
            raise RuntimeError('Pincers must be open before closing around the carton')
        if stage == 'clamp':
            faces = [(cargo[0]+s*BOX_SIZE[0]/2,cargo[1],cargo[2]+GRIP_HEIGHT-PAD_DROP)
                     for s in (-1,1)]
            gap = max(math.dist(p,face) for p,face in zip(pads,faces))
            if gap > 0.012 or abs(jaw_gap-BOX_SIZE[0]) > 0.01:
                raise RuntimeError(f'Pincer did not meet both carton faces: {pads}, {faces}')
            self.max_grip = max(self.max_grip,gap)
            self.anchors[box] = ('jaws',r)
            self.emit('grip',robot=r,box=box,action=cmd['action'],pads=pads,
                      jaw_gap=jaw_gap,cargo=cargo,error=gap)
        if stage == 'place':
            gap = math.dist(cargo,self.destination)
            if self.anchors[box] != ('jaws',r) or gap > 0.022:
                raise RuntimeError('Carton must be seated before opening fingers')
            self.max_release = max(self.max_release,gap)
            self.anchors[box] = ('shelf',cmd['slot']) if cmd['action']=='delivery' else ('deck',r)
            self.emit('seated',robot=r,box=box,action=cmd['action'],cargo=cargo,
                      target=self.destination,slot=cmd.get('slot'),jaw_gap=jaw_gap)
        if stage == 'release':
            gap = math.dist(cargo,self.destination)
            if gap > 0.022 or jaw_gap < OPEN_GAP_MIN:
                raise RuntimeError('Release needs open jaws and a supported carton')
            self.emit('release',robot=r,box=box,action=cmd['action'],cargo=cargo,
                      target=self.destination,slot=cmd.get('slot'),pads=pads,jaw_gap=jaw_gap,error=gap)
        self.stage_idx += 1
        if self.stage_idx == len(self.stages):
            self.arm_stage = ''
            return True
        self.start_stage(points[r],r)
        return False

    def begin(self, ecm, cmd, points):
        self.began = self.now
        op = cmd['op']
        if op == 'move':
            self.set_camera(ecm,'overview',OVERVIEW)
            self.waypoints = cmd['target']
        elif op == 'arm':
            self.begin_arm(ecm,cmd,points)
        elif op == 'feed':
            i = cmd['index']
            if any(self.anchors[n][0]=='belt' for n in BOXES[:i]):
                raise RuntimeError('Previous parcel still on conveyor')
            self.feed_from = self.advance
            self.feed_to = INITIAL_ADVANCE+i*PITCH_BOX
            self.emit('belt_start', box=cmd['box'], advance=self.advance)
            self.focus(ecm,'feed',(-8.0,0,0.7),(1.6,-4.75,2.4))
        elif op == 'charge':
            r = cmd['robot']
            if self.m.loads[r] or math.dist(points[r],xy(cmd['station'])) > ARRIVAL:
                raise RuntimeError('Charger interlock: docking or empty-deck condition failed')
            self.focus(ecm,'charge',(*points[r],0.46),(1.9,-2.5,1.50))
        elif op == 'obstacle':
            self.hazard.set_world_pose_cmd(ecm,Pose3d(*xy(cmd['cell']),0.02,0,0,0))
            self.emit('obstruction',cell=cmd['cell'])
            self.set_camera(ecm,'overview',OVERVIEW)
        elif op == 'hold':
            self.set_camera(ecm,'overview',OVERVIEW)

    def update_command(self, ecm, points):
        c = self.command
        elapsed = self.now-self.began
        op = c['op']
        if op == 'move':
            if all(math.dist(p,xy(cell)) < ARRIVAL for p,cell in zip(points,self.waypoints)):
                self.answer = tuple(cell_at(p) for p in points)
                return True
            if elapsed > 4:
                raise RuntimeError(f'Chassis tracking timeout: {points} → {self.waypoints}')
        elif op == 'sense':
            self.answer = cell_at(xyz(self.hazard_link,ecm))
            return True
        elif op == 'feed':
            self.advance = min(self.feed_to,self.feed_from+0.61*elapsed)
            pos = xyz(self.box_links[c['box']],ecm)
            return self.advance == self.feed_to and abs(pos[0]-BELT_END) < 0.008
        elif op == 'arm':
            return self.actuate(ecm,c,points)
        elif op == 'charge':
            r = c['robot']
            return self.m.charge[r] == FULL
        elif op == 'hold':
            return elapsed >= c['duration']
        elif op == 'obstacle':
            return elapsed >= 0.8
        return False

    def monitor_and_drive(self, ecm, points, dt):
        self.samples += 1
        sep = min(math.dist(a,b) for a,b in combinations(points,2))
        self.min_sep = min(self.min_sep,sep)
        if sep < 0.98:
            raise RuntimeError('Vehicle separation violation')
        for r,(link,p,cell) in enumerate(zip(self.bases,points,self.waypoints)):
            before = xy(self.m.cells[r])
            after = xy(cell)
            projection = tuple(min(max(v,min(a,b)),max(a,b)) for v,a,b in zip(p,before,after))
            if math.dist(p,projection)>0.075:
                raise RuntimeError('Chassis left its released segment')
            for obstacle in RACKS | self.m.blocked:
                x,y = xy(obstacle)
                if abs(x-p[0])<0.92 and abs(y-p[1])<0.91:
                    raise RuntimeError('Obstacle clearance violation')
            dx,dy = after[0]-p[0],after[1]-p[1]
            gain = min(SPEED/max(1e-8,math.hypot(dx,dy)),1/dt)
            link.set_linear_velocity(ecm,Vector3d(gain*dx,gain*dy,0))
            link.set_angular_velocity(ecm,Vector3d(0,0,0))
            yaw,elbow,slide = self.angles[r]
            # Counter-rotate the wrist so both pads stay parallel to the carton faces.
            commands = (yaw,elbow,slide,-yaw-elbow,self.opening[r],self.opening[r])
            for joint,q in zip(self.joints[r],commands):
                joint.reset_position(ecm,[q])

    def update_chargers(self, points):
        for r, station in list(self.m.charging_routes.items()):
            if self.m.status[r] != 'charging':
                continue
            if self.m.loads[r] or math.dist(points[r], xy(station)) > 0.018:
                raise RuntimeError('Charge attempted off dock or under load')
            since, initial = self.charge_sessions.setdefault(r,(self.now,self.m.charge[r]))
            self.m.charge[r] = min(FULL, initial+int((self.now-since)*12))
            if self.m.charge[r] == FULL:
                self.m.emit('charge_end', robot=r, station=station, remaining=FULL)
                self.m.status[r] = 'idle'
                del self.m.charging_routes[r]
                del self.charge_sessions[r]

    def finish(self, ecm):
        final_positions = {}
        for job in self.m.jobs:
            pos = xyz(self.box_links[job.name],ecm)
            if (self.anchors[job.name] != ('shelf',job.slot.id) or
                    self.m.stored.get(job.slot.id) != job.name or math.dist(pos,job.slot.surface)>0.025):
                raise RuntimeError(f'Final box {job.name} shelf pose mismatch')
            final_positions[job.name] = pos
        result = dict(completed=True, delivered=self.m.delivered, moves=self.m.moves,
                      shelf_inventory=self.m.stored, final_box_positions=final_positions,
                      battery_remaining=self.m.charge, plan_revisions=self.m.revision,
                      minimum_center_distance_m=round(self.min_sep,4), monitor_samples=self.samples,
                      max_grip_error_m=round(self.max_grip,5), max_release_error_m=round(self.max_release,5),
                      sim_seconds=round(self.now,3))
        self.emit('verified',**result)
        tmp = self.out/'result.tmp'
        tmp.write_text(json.dumps(result,indent=2)+'\n')
        tmp.replace(self.out/'result.json')
        self.finished = True

    def pre_update(self, info, ecm):
        if info.paused or self.failed or self.finished:
            return
        try:
            self.now = info.sim_time.total_seconds()
            if not self.ready:
                self.initialize(ecm)
            points = [xyz(link,ecm)[:2] for link in self.bases]
            if self.command is None:
                try:
                    self.command = self.executor.send(self.answer)
                except StopIteration:
                    self.finish(ecm)
                    return
                self.answer = None
                self.begin(ecm,self.command,points)
            self.update_chargers(points)
            completed = self.update_command(ecm,points)
            self.monitor_and_drive(ecm,points,info.dt.total_seconds())
            self.sync_cargo(ecm,points)
            if self.now-self.last_log >= 0.097:
                self.emit('state', positions=[[round(x,3),round(y,3)] for x,y in points],
                          batteries=self.m.charge, loads=self.m.loads, status=self.m.status, queue=self.m.queue,
                          delivered=self.m.delivered, shelf_inventory=self.m.stored, revision=self.m.revision, slot=self.m.slot,
                          blocked=sorted(self.m.blocked), view=self.view, command=self.command, stage=self.arm_stage)
                self.last_log = self.now
            if completed:
                self.command = None
        except Exception:
            self.failed = True
            for link in getattr(self,'bases',[]):
                link.set_linear_velocity(ecm,Vector3d(0,0,0))
            (self.out/'error.txt').write_text(traceback.format_exc())
            traceback.print_exc()


def get_system():
    return WarehouseSystem()
