"""Event-driven WMS. A yielded command completes only after Gazebo acknowledges it."""
import math
from warehouse.planner import (BATTERIES, BOXES, CHARGERS, FLOOR, FULL, PORT, RESERVE,
                               STARTS, Grid, allocate_slots, neighbors, plan, safe_step, xy)
from warehouse.equipment import GRIP_HEIGHT, deck_pose, tool_angles


class Mission:
    def __init__(self, emit):
        self.emit = emit
        self.cells = STARTS
        self.charge = list(BATTERIES)
        self.moves = [0]*5
        self.status = ['idle']*5
        self.loads = [None]*5
        self.assignments = [0]*5
        self.delivered = []
        self.queue = list(BOXES)
        self.jobs = allocate_slots(BOXES, Grid())
        self.stored = {}
        self.blocked = set()
        self.revision = 0
        self.injected_drain = False
        self.injected_obstacle = False
        self.charging_routes = {}
        self.reservation = [STARTS]
        self.slot = 0

    def aisle(self, robot):
        parked = set(self.cells) - {self.cells[robot]}
        return Grid(self.blocked | parked)

    def stations(self, robot):
        grid = self.aisle(robot)
        return sorted((len(path)-1, s) for s in CHARGERS
                      if s not in self.charging_routes.values() and (path := grid.path(self.cells[robot], s)))

    def required(self, robot, job, pickup=False):
        grid = Grid(self.blocked)
        start = self.cells[robot]
        path = grid.path(PORT if pickup else start, job.drop)
        approach = grid.path(start, PORT) if pickup else (start,)
        return (len(path)+len(approach)-2+RESERVE) if path and approach else math.inf

    def step(self, targets):
        free = FLOOR-self.blocked
        if not safe_step(self.cells, targets, free):
            raise RuntimeError('Traffic interlock refused a grid transition')
        measured = yield dict(op='move', target=targets)
        if tuple(measured) != tuple(targets):
            raise RuntimeError('Gazebo arrival differs from released grid step')
        for i,(before,after) in enumerate(zip(self.cells,measured)):
            if before != after:
                self.moves[i] += 1
                self.charge[i] -= 1
                if self.charge[i] < 0:
                    raise RuntimeError('Battery exhausted during motion')
        self.cells = tuple(measured)
        self.emit('arrival', positions=self.cells, batteries=self.charge)
        for robot,station in list(self.charging_routes.items()):
            if self.cells[robot] == station and self.status[robot] == 'to_charge':
                self.status[robot] = 'charging'
                self.emit('charge_start', robot=robot, station=station, remaining=self.charge[robot])

    def travel(self, destinations, incident_box=None, pickup=None):
        goals = list(self.cells)
        for robot, cell in destinations.items():
            goals[robot] = cell
        count = 0
        while self.cells != tuple(goals):
            # Recheck on rerouting as newly blocked cells can increase the remaining cost.
            short = next((r for r,g in destinations.items() if self.loads[r] and
                          self.job(self.loads[r]).drop == g and
                          self.charge[r] < self.required(r,self.job(self.loads[r]))), None)
            if short is not None:
                job = self.job(self.loads[short])
                rescuer = yield from self.recover(short, job)
                destinations = dict(destinations)
                destinations[short] = self.charging_routes[short]
                destinations[rescuer] = job.drop
                goals = [destinations.get(i,c) for i,c in enumerate(self.cells)]
            self.revision += 1
            slots, metrics = plan(self.cells, goals, self.charge, self.blocked, 25+self.revision)
            self.reservation = slots
            self.slot = 0
            self.emit('plan', revision=self.revision, positions=self.cells, goals=goals,
                      reservation=slots, blocked=sorted(self.blocked), **metrics)
            for k, expected in enumerate(slots[1:], 1):
                # Demo disturbance is placed in the world. The release guard reads it back.
                if incident_box == 'B' and count >= 2 and not self.injected_obstacle:
                    r = self.loads.index('B')
                    cell = expected[r]
                    prohibited = {PORT, *CHARGERS, *(job.drop for job in self.jobs), *self.cells}
                    if cell not in prohibited and any(n in FLOOR-prohibited-{cell} for n in neighbors(self.cells[r])):
                        yield dict(op='obstacle', cell=cell)
                        self.injected_obstacle = True
                sensed = yield dict(op='sense')
                conflict = next((i for i,(a,b) in enumerate(zip(self.cells,expected))
                                 if b != a and b == sensed), None)
                if conflict is not None:
                    self.blocked.add(sensed)
                    for n in neighbors(self.cells[conflict]):
                        local = list(self.cells)
                        local[conflict] = n
                        if safe_step(self.cells,local,FLOOR-self.blocked):
                            break
                    else:
                        raise RuntimeError('No safe sidestep; fleet held')
                    self.emit('local_avoid', robot=conflict, obstacle=sensed, expected=expected, side=n)
                    yield from self.step(local)
                    self.emit('deviation', robot=conflict, expected=expected, measured=self.cells)
                    break
                yield from self.step(expected)
                self.slot = k
                count += 1
                if incident_box == 'A' and not self.injected_drain and count == 1:
                    r = self.loads.index('A')
                    old = self.charge[r]
                    self.charge[r] = min(old, self.stations(r)[0][0]+2)
                    self.injected_drain = True
                    self.emit('battery_reading', robot=r, previous=old, remaining=self.charge[r])
                if pickup is not None:
                    picker, waiting_job = pickup
                    if self.cells[picker] == PORT and self.loads[picker] is None:
                        yield from self.pick(picker, waiting_job)
                if any(self.loads[r] and self.job(self.loads[r]).drop == goals[r] and
                       self.charge[r] < self.required(r,self.job(self.loads[r])) for r in destinations):
                    break

    def job(self, name):
        return next(j for j in self.jobs if j.name == name)

    def select_station(self, robot):
        options = self.stations(robot)
        if not options or options[0][0] > self.charge[robot]:
            raise RuntimeError('No reachable powered charging dock')
        cost, station = options[0]
        self.emit('charger_selected', robot=robot, start=self.cells[robot], station=station,
                  routes=options, cost=cost, remaining=self.charge[robot])
        self.status[robot] = 'to_charge'
        self.charging_routes[robot] = station
        return station

    def recharge(self, robot):
        station = self.select_station(robot)
        yield from self.travel({robot:station})
        if self.status[robot] == 'to_charge':
            self.status[robot] = 'charging'
            self.emit('charge_start', robot=robot, station=station, remaining=self.charge[robot])
        yield dict(op='charge', robot=robot, station=station)
        if self.charge[robot] != FULL:
            raise RuntimeError('Incomplete charge acknowledgment')

    def recover(self, donor, job):
        self.status[donor] = 'hold'
        stop = self.cells[donor]
        self.emit('low_loaded', robot=donor, box=job.name, cell=stop,
                  remaining=self.charge[donor], required=self.required(donor,job))
        yield dict(op='hold', duration=1.0)
        options = []
        for r,state in enumerate(self.status):
            if state != 'idle' or self.loads[r]:
                continue
            grid = self.aisle(r)
            for cell in neighbors(stop):
                path = grid.path(self.cells[r],cell)
                onward = Grid(self.blocked).path(cell,job.drop)
                if not path or not onward or len(path)+len(onward)-2+RESERVE > self.charge[r]:
                    continue
                try:
                    deck = deck_pose(xy(stop))
                    tool_angles(xy(cell), (*deck[:2],deck[2]+GRIP_HEIGHT))
                except ValueError:
                    continue
                options.append((len(path)-1,r,cell))
        if not options:
            raise RuntimeError('No available powered relief robot; donor remains stationary')
        _, receiver, cell = min(options)
        self.status[receiver] = 'rescue'
        self.emit('relief_dispatched', donor=donor, robot=receiver, box=job.name, target=cell)
        yield from self.travel({receiver:cell})
        yield dict(op='arm', action='handoff', robot=receiver, box=job.name, donor=donor)
        self.loads[donor], self.loads[receiver] = None, job.name
        self.assignments[receiver] += 1
        self.status[receiver] = 'carry'
        self.emit('handoff', donor=donor, robot=receiver, box=job.name, cell=stop)
        self.select_station(donor)
        return receiver

    def choose(self, job):
        choices = []
        for i,state in enumerate(self.status):
            if state != 'idle':
                continue
            path = Grid(self.blocked).path(self.cells[i],PORT)
            if path and self.charge[i] >= self.required(i,job,True):
                choices.append((self.assignments[i],len(path),i))
        if not choices:
            raise RuntimeError('No powered idle robot for FIFO head')
        robot = min(choices)[2]
        self.assignments[robot] += 1
        self.status[robot] = 'to_pick'
        self.emit('assign', robot=robot, box=job.name, goal=job.drop)
        return robot

    def screen_idle(self, job):
        for i,state in enumerate(self.status):
            needed = self.required(i,job,True)
            if state == 'idle' and self.charge[i] < needed:
                self.emit('low_empty', robot=i, remaining=self.charge[i], required=needed)
                yield from self.recharge(i)

    def feed(self, index):
        job = self.jobs[index]
        if self.queue[0] != job.name:
            raise RuntimeError('Previous parcel has not cleared the belt')
        yield dict(op='feed', index=index, box=job.name)
        self.emit('belt_ready', box=job.name)

    def pick(self, robot, job):
        if self.queue[0] != job.name or self.cells[robot] != PORT or self.loads[robot]:
            raise RuntimeError('FIFO port interlock')
        self.status[robot] = 'picking'
        yield dict(op='arm', action='pickup', robot=robot, box=job.name)
        self.loads[robot] = job.name
        self.queue.pop(0)
        self.status[robot] = 'carry'
        self.emit('pickup', robot=robot, box=job.name, cell=PORT)

    def run(self):
        for job in self.jobs:
            self.emit('slot_reserved', box=job.name, slot=job.slot.id, approach=job.drop,
                      surface=job.slot.surface)
        yield dict(op='hold', duration=2.0)
        yield from self.screen_idle(self.jobs[0])
        picker = self.choose(self.jobs[0])
        yield from self.feed(0)
        yield from self.travel({picker:PORT})
        yield from self.pick(picker,self.jobs[0])
        for i,job in enumerate(self.jobs):
            if self.loads[picker] != job.name:
                raise RuntimeError('Assigned robot does not have the requested box')
            next_pick = None
            destinations = {picker:job.drop}
            if i+1 < len(self.jobs):
                next_job = self.jobs[i+1]
                yield from self.feed(i+1)
                yield from self.screen_idle(next_job)
                next_picker = self.choose(next_job)
                next_pick = next_picker, next_job
                destinations[next_picker] = PORT
            yield from self.travel(destinations, incident_box=job.name, pickup=next_pick)
            carrier = self.loads.index(job.name)
            self.status[carrier] = 'placing'
            if self.cells[carrier] != job.drop or job.slot.id in self.stored:
                raise RuntimeError('Shelf approach or bay reservation mismatch')
            yield dict(op='arm', action='delivery', robot=carrier, box=job.name, slot=job.slot.id)
            self.stored[job.slot.id] = job.name
            self.loads[carrier] = None
            self.status[carrier] = 'idle'
            self.delivered.append(job.name)
            self.emit('delivery', robot=carrier, box=job.name, cell=self.cells[carrier], slot=job.slot.id)
            if next_pick:
                picker = next_pick[0]
                if not self.loads[picker]:
                    yield from self.pick(*next_pick)
        yield dict(op='hold', duration=2.0)
