"""Replay reservations, shelf allocation, pincer grasp, FIFO, custody and charging evidence from a Gazebo run."""
import json
import math
from pathlib import Path
from warehouse.equipment import BELT_END, BELT_TOP, BOX_SIZE, GRIP_HEIGHT, OPEN_GAP_MIN, PAD_DROP, belt_pose, deck_pose
from warehouse.planner import BATTERIES, BOXES, CHARGERS, FLOOR, FULL, PORT, RACKS, SLOTS, STARTS, Grid, safe_step, xy


def verify(run):
    run = Path(run)
    result = json.loads((run/'result.json').read_text())
    rows = [json.loads(line) for line in (run/'trace.jsonl').read_text().splitlines()]

    def require(ok, message):
        if not ok:
            raise ValueError(message)

    names = list(BOXES)
    assigned = {}
    stored = {}
    supported = None
    initial = rows[0]
    require(initial['kind']=='initial' and all(math.dist(initial['box_positions'][n],belt_pose(i,0)) < 0.01
            for i,n in enumerate(names)), 'All five cartons must start on the conveyor')
    cells = STARTS
    battery = list(BATTERIES)
    moves = [0]*5
    cargo = {n:('belt',i) for i,n in enumerate(names)}
    picked, delivered = [], []
    blocked, charging = set(), set()
    stations, frozen = {}, {}
    relief, clamped, fed, ready = None, None, None, None
    low_empty = lows = transfers = charges = replans = 0
    deviation = None
    last_state = None
    for e in rows:
        kind, r, name = e['kind'], e.get('robot'), e.get('box')
        if kind == 'slot_reserved':
            slot = SLOTS[e['slot']]
            require(name in names and name not in assigned and slot not in assigned.values(),
                    'Bay reserved twice or unexpected carton')
            require(tuple(e['approach'])==slot.approach and slot.approach in FLOOR and
                    tuple(e['surface'])==slot.surface and Grid().path(PORT,slot.approach),
                    'Invalid approach or shelf storage pose')
            a,b = slot.approach
            require((a,b+(1 if b==0 else -1)) in RACKS,'Destination has no shelf')
            assigned[name] = slot
        elif kind == 'plan':
            tables = [tuple(map(tuple,row)) for row in e['reservation']]
            require(tables[0]==cells and all(safe_step(a,b,FLOOR-blocked)
                    for a,b in zip(tables,tables[1:])), 'Invalid joint reservation')
            if deviation is not None:
                require(cells==deviation,'Replan did not start at measured deviation')
                deviation = None
            replans += 1
        elif kind == 'arrival':
            target = tuple(map(tuple,e['positions']))
            require(safe_step(cells,target,FLOOR-blocked),'Invalid measured motion')
            for i,(before,after) in enumerate(zip(cells,target)):
                step = int(before!=after)
                moves[i] += step
                battery[i] -= step
                observed = e['batteries'][i]
                if i in charging:
                    require(not step and battery[i] <= observed <= FULL,'Invalid charging ledger')
                    battery[i] = observed
                require(battery[i]==observed and observed>=0,'Energy ledger mismatch')
                if i in frozen:
                    require(after==frozen[i],'Loaded donor moved before confirmed handoff')
            cells = target
        elif kind == 'local_avoid':
            blocked.add(tuple(e['obstacle']))
        elif kind == 'deviation':
            deviation = tuple(map(tuple,e['measured']))
            require(e['measured']!=e['expected'] and deviation==cells,'Missing measured deviation')
        elif kind == 'battery_reading':
            require(e['previous']==battery[r] and e['remaining']<battery[r],'Invalid deviation injection')
            battery[r] = e['remaining']
        elif kind in ('low_empty','low_loaded'):
            require(e['remaining']==battery[r] < e['required'],'Low battery predicate failed')
            if kind=='low_loaded':
                require(cargo[name]==('deck',r),'Low vehicle was not carrying assigned box')
                frozen[r] = cells[r]
                lows += 1
            else:
                require(('deck',r) not in cargo.values(),'Empty-vehicle check failed')
                low_empty += 1
        elif kind == 'charger_selected':
            paths = Grid(blocked | (set(cells)-{cells[r]}))
            possible = sorted((len(path)-1, s) for s in CHARGERS
                              if s not in stations.values() and (path:=paths.path(cells[r],s)))
            require(bool(possible) and (e['cost'],tuple(e['station']))==possible[0] and
                    e['cost']<=battery[r] and r not in frozen,'Charger was not nearest reachable free dock')
            stations[r] = tuple(e['station'])
        elif kind == 'charge_start':
            require(cells[r]==stations[r] and ('deck',r) not in cargo.values() and
                    e['remaining']==battery[r],'Charging started before empty robot docked')
            charging.add(r)
        elif kind == 'charge_end':
            require(r in charging and cells[r]==stations[r] and e['remaining']==FULL,'Invalid charge completion')
            battery[r] = FULL
            del stations[r]
            charging.remove(r)
            charges += 1
        elif kind == 'relief_dispatched':
            require(e['donor'] in frozen and r not in frozen and ('deck',r) not in cargo.values()
                    and last_state['status'][r]=='idle', 'Relief robot was not idle')
            relief = (e['donor'],r,name)
        elif kind == 'belt_start':
            require(fed is None and name==names[len(picked)],'More than one released FIFO head')
            fed = name
        elif kind == 'belt_ready':
            require(name==fed and ready is None,'Invalid conveyor stop')
            ready = name
        elif kind == 'grip':
            action = e['action']
            pos = e['cargo']
            faces = [(pos[0]+s*BOX_SIZE[0]/2,pos[1],pos[2]+GRIP_HEIGHT-PAD_DROP) for s in (-1,1)]
            pads = e['pads']
            require(clamped is None and len(pads)==2 and
                    max(math.dist(p,f) for p,f in zip(pads,faces))<=0.012 and
                    abs(math.dist(*pads)-BOX_SIZE[0])<=0.01,'Pads must meet both box faces')
            if action=='pickup':
                require(name==ready and cells[r]==PORT and cargo[name][0]=='belt' and
                        math.dist(pos,(BELT_END,0,BELT_TOP))<0.015,'FIFO or source pose mismatch')
            elif action=='handoff':
                require(relief is not None and relief[1:]==(r,name) and cargo[name]==('deck',relief[0]),
                        'Handoff source mismatch')
            else:
                require(action=='delivery' and cargo[name]==('deck',r) and cells[r]==assigned[name].approach,
                        'Incorrect delivery carrier or destination')
            clamped = (r,name,action)
            cargo[name] = ('jaws',r)
        elif kind == 'seated':
            require(supported is None and clamped==(r,name,e['action']) and
                    abs(e['jaw_gap']-BOX_SIZE[0])<=0.01,'Parcel must remain clamped until supported')
            dest = assigned[name].surface if e['action']=='delivery' else deck_pose(xy(cells[r]))
            require(math.dist(e['target'],dest)<0.022 and math.dist(e['cargo'],dest)<0.022,
                    'Cargo did not reach expected support')
            supported = clamped
        elif kind == 'release':
            require(supported==clamped==(r,name,e['action']) and math.dist(e['cargo'],e['target'])<0.022
                    and math.dist(*e['pads'])>=OPEN_GAP_MIN,'Release without open jaws on support')
            if e['action']=='delivery':
                slot = assigned[name]
                require(e['slot']==slot.id and slot.id not in stored and math.dist(e['target'],slot.surface)<0.022,
                        'Incorrect shelf bay or double deposit')
                cargo[name] = ('shelf',slot.id)
                stored[slot.id] = name
            else:
                cargo[name] = ('deck',r)
            clamped = supported = None
        elif kind == 'pickup':
            require(name==ready==fed and cargo[name]==('deck',r),'Unacknowledged pickup')
            picked.append(name)
            ready = fed = None
        elif kind == 'handoff':
            require(relief==(e['donor'],r,name) and cargo[name]==('deck',r),'Incomplete handoff')
            del frozen[e['donor']]
            relief = None
            transfers += 1
        elif kind == 'delivery':
            require(e['slot']==assigned[name].id and cargo[name]==('shelf',e['slot']) and name not in delivered,'Delivery not physically confirmed')
            delivered.append(name)
        elif kind == 'state':
            last_state = e
            for donor,cell in frozen.items():
                require(math.dist(xy(cell),e['positions'][donor])<0.02,'Donor drifted during relay')
            for i in charging:
                require(math.dist(xy(stations[i]),e['positions'][i])<0.02,'Charging away from dock')
    require(stored==result['shelf_inventory'] and set(stored.values())==set(names)
            and all(math.dist(result['final_box_positions'][n],assigned[n].surface)<0.025 for n in names),
            'Final measured cartons do not match reserved shelf inventory')
    require(picked==names and sorted(delivered)==names and delivered==result['delivered'] and
            result['completed'] and not frozen and not stations and not charging and clamped is None,
            'Incomplete warehouse mission')
    require(low_empty and lows==transfers>=1 and charges==low_empty+lows and blocked and deviation is None,
            'Missing recovery or charging evidence')
    require(moves==result['moves'] and battery==result['battery_remaining'] and
            replans==result['plan_revisions'] and result['minimum_center_distance_m']>=0.98,
            'Summary inconsistent with telemetry')
    return result
