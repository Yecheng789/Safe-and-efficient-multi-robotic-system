"""Synchronize Gazebo camera frames and WMS telemetry, then encode a seekable MP4."""
import bisect
import json
import math
import subprocess
from functools import lru_cache
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from warehouse.planner import CHARGERS, PITCH, RACKS, RACK_ORIGINS, SLOTS
from warehouse.world import FPS

BG = '#101d25'
PANEL = '#192c36'
RULE = '#344b55'
TEXT = '#f2f4ef'
MUTED = '#acbfc2'
MINT = '#89dcca'
AMBER = '#ffc579'
SIGNALS = ('#54bfff','#ff9c6a','#59d7a9','#db9ae5','#ffe17a')
SIZE = (1600, 900)


@lru_cache(None)
def font(size, bold, mono):
    family = 'DejaVuSansMono' if mono else 'DejaVuSans'
    weight = '-Bold' if bold else ''
    return ImageFont.truetype(f'/usr/share/fonts/truetype/dejavu/{family}{weight}.ttf', size)


@lru_cache(1024)
def label(value, size, color, bold, mono):
    f = font(size,bold,mono)
    left,top,right,bottom = f.getbbox(value)
    img = Image.new('RGBA',(max(1,right-left+2),max(1,bottom-top+2)))
    ImageDraw.Draw(img).text((1-left,1-top),value,font=f,fill=color)
    return img


def put(img, pos, value, size=20, color=TEXT, bold=False, mono=False):
    tile = label(str(value),size,color,bold,mono)
    img.paste(tile,pos,tile)


def read_trace(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines()]


STAGE = {
    'approach': 'Approach', 'lower': 'Align jaws', 'clamp': 'Close jaws',
    'lift': 'Lift carton', 'swing': 'Transfer', 'place': 'Set down',
    'release': 'Open jaws', 'retract': 'Retract', 'park': 'Stow arm',
}
VIEWS = {
    'overview': 'Warehouse', 'feed': 'West gate', 'pickup': 'Belt pickup',
    'handoff': 'Handoff', 'delivery': 'Shelf bay', 'charge': 'Charging dock',
}
STATUS = {
    'idle': 'Idle', 'to_pick': 'To belt', 'picking': 'Picking', 'carry': 'Carrying',
    'rescue': 'To handoff', 'hold': 'Holding', 'to_charge': 'To charger',
    'charging': 'Charging', 'placing': 'Placing',
}


def event_caption(state, event):
    cmd = state['command']
    op = cmd['op']
    if op == 'arm':
        who = f'R{cmd["robot"]+1}'
        name = cmd['box']
        action = cmd['action']
        if action == 'handoff':
            detail = f'{who} takes carton {name} from R{cmd["donor"]+1} and keeps its shelf reservation.'
        elif action == 'delivery':
            detail = f'{who} moves carton {name} from its tray to shelf bay {cmd["slot"]}.'
        else:
            detail = f'{who} moves carton {name} from the belt to its tray.'
        return STAGE.get(state['stage'], 'Handling'), detail
    if op == 'feed':
        return 'Infeed', f'The belt carries carton {cmd["box"]} through the west gate to the pickup point.'
    if op == 'charge':
        return 'Charging', f'R{cmd["robot"]+1} is charging at the nearest available dock.'
    if len(state['delivered']) == 5:
        return 'Complete', 'All five cartons are in their assigned shelf bays.'
    if 'hold' in state['status']:
        i = state['status'].index('hold')
        return 'Low battery', f'R{i+1} waits with carton {state["loads"][i]} for a relief robot.'
    if 'to_charge' in state['status']:
        i = state['status'].index('to_charge')
        return 'To charger', f'R{i+1} follows the shortest open route to an available dock.'
    if 'charging' in state['status']:
        i = state['status'].index('charging')
        return 'Charging', f'R{i+1} is charging while the fleet continues its deliveries.'
    if event['kind'] in ('obstruction', 'local_avoid', 'deviation'):
        return 'Obstruction', 'A pallet blocks the aisle. The fleet replans from measured robot positions.'
    if event['kind'] == 'plan' and state['blocked']:
        return 'Rerouting', 'The new route reservations avoid the blocked cell.'
    if event['kind'] == 'slot_reserved':
        return 'Allocation', 'The WMS reserves five of the eight shelf bays.'
    return 'Dispatch', 'Robots follow their reserved routes and stop in the aisles beside the shelves.'


def grid_pixel(cell, offset=0):
    return round(1201+32*cell[0]+offset), round(357-29*cell[1]-offset)


def map_view(draw, state, plan, assigned):
    for x in range(12):
        draw.line((1185+32*x,168,1185+32*x,371),fill=RULE)
    for y in range(8):
        draw.line((1185,168+29*y,1537,168+29*y),fill=RULE)
    for cell in RACKS:
        x,y = grid_pixel(cell)
        draw.rounded_rectangle((x-14,y-12,x+14,y+12),radius=2,fill='#3b5159')
    for rack,(a,b) in RACK_ORIGINS.items():
        y = b+1 if b==1 else b
        x,y = grid_pixel((a+0.5,y))
        draw.text((x,y),rack,font=font(12,True,True),fill=TEXT,anchor='mm')
    for slot_id,name in assigned.items():
        slot = SLOTS[slot_id]
        a,b = slot.approach
        x,y = grid_pixel((a,1 if b==0 else 5))
        stocked = slot_id in state['shelf_inventory']
        draw.rounded_rectangle((x-9,y-9,x+9,y+9),2,outline=AMBER,fill=AMBER if stocked else PANEL)
        draw.text((x,y),name,font=font(12,True,True),fill=BG if stocked else AMBER,anchor='mm')
    for cell in CHARGERS:
        x,y = grid_pixel(cell)
        draw.rectangle((x-10,y-8,x+10,y+8),outline=MINT,width=2)
    if plan:
        states = plan['reservation'][state['slot']:]
        for i,color in enumerate(SIGNALS):
            path = [grid_pixel(row[i],(i-2)*1.3) for row in states]
            if len(path)>1:
                draw.line(path,fill=color,width=3)
    for hazard in state['blocked']:
        x,y = grid_pixel(hazard)
        draw.rectangle((x-9,y-8,x+9,y+8),fill='#d4763b')
        draw.line((x-4,y-4,x+4,y+4),fill=BG,width=2)
        draw.line((x-4,y+4,x+4,y-4),fill=BG,width=2)
    for i,(px,py) in enumerate(state['positions']):
        x,y = grid_pixel((px/PITCH+5,py/PITCH+3))
        draw.ellipse((x-5,y-5,x+5,y+5),fill=SIGNALS[i],outline=BG,width=2)


def still(camera, t, state, plan, event, assigned):
    img = Image.new('RGB',SIZE,BG)
    d = ImageDraw.Draw(img)
    put(img,(24,19),'Five-robot warehouse',38,bold=True)
    put(img,(1174,18),'Simulation time',16,MUTED)
    put(img,(1174,46),f'{t:06.2f} s',23,mono=True)
    put(img,(1414,18),'Cartons stored',16,MUTED)
    put(img,(1414,46),f'{len(state["delivered"])} / 5',24,MINT,mono=True)
    img.paste(camera,(24,93))
    d.rounded_rectangle((38,106,291,141),radius=5,fill=PANEL)
    put(img,(50,115),'Gazebo 3D  /  '+VIEWS[state['view']],16)
    d.rounded_rectangle((1162,93,1576,797),radius=9,fill=PANEL)
    put(img,(1185,112),'Routes and bays',24,bold=True)
    put(img,(1450,119),f'Plan v{state["revision"]}',16,MINT)
    map_view(d,state,plan,assigned)
    put(img,(1184,385),'● Robot    ─ Route    □ Reserved    ■ Stored',14,MUTED)
    d.line((1186,424,1551,424),fill=RULE)
    put(img,(1186,441),'Robot / load',16,MUTED)
    put(img,(1344,441),'Status',16,MUTED)
    put(img,(1489,441),'Battery',16,MUTED)
    loads = list(state['loads'])
    phases = [STATUS[s] for s in state['status']]
    cmd = state['command']
    if cmd['op'] == 'arm':
        r, action = cmd['robot'], cmd['action']
        stages_after_grip = {'lift','swing','place','release','retract','park'}
        if action == 'handoff':
            phases[r] = 'Receiving'
            if state['stage'] in stages_after_grip:
                loads[cmd['donor']] = None
        if state['stage'] in stages_after_grip:
            loads[r] = cmd['box']
        if action == 'delivery' and state['stage'] in {'retract','park'}:
            loads[r] = None
    for i,(status,charge,load) in enumerate(zip(state['status'],state['batteries'],loads)):
        y = 483+46*i
        color = SIGNALS[i]
        d.rounded_rectangle((1187,y+1,1193,y+22),radius=2,fill=color)
        put(img,(1204,y),f'R{i+1} / {load or "–"}',20,color,True,True)
        put(img,(1344,y),phases[i],18,AMBER if status=='hold' else TEXT)
        put(img,(1489,y),str(charge),19,MINT if status=='charging' else TEXT,mono=True)
        d.line((1186,y+33,1551,y+33),fill=RULE)
    put(img,(1186,728),'Pickup queue',16,MUTED)
    put(img,(1186,756),'   ›   '.join(state['queue']) or 'Empty',20,MINT)
    tag,message = event_caption(state,event)
    d.rounded_rectangle((24,816,1576,877),radius=8,fill=PANEL)
    put(img,(43,836),tag,21,MINT,True)
    d.line((205,830,205,863),fill=RULE,width=2)
    put(img,(226,836),message,21)
    return img


def encode(run, output):
    run, output = Path(run), Path(output)
    records = read_trace(run/'trace.jsonl')
    states = [e for e in records if e['kind']=='state']
    state_times = [s['t'] for s in states]
    events = [e for e in records if e['kind'] not in ('state','arrival')]
    plans = {p['revision']:p for p in events if p['kind']=='plan'}
    assigned = {e['slot']:e['box'] for e in events if e['kind']=='slot_reserved'}
    event_times = [e['t'] for e in events]
    summary = json.loads((run/'result.json').read_text())
    frames = sorted((run/'camera').glob('*.jpg'))
    stamps = [int(f.stem)/1e6 for f in frames]
    duration = summary['sim_seconds']
    if not stamps or stamps[0] > 0.50 or stamps[-1] < duration-0.20:
        raise RuntimeError('Camera does not cover the complete mission')
    if max((b-a for a,b in zip(stamps,stamps[1:]) if a<duration),default=0) > 0.30:
        raise RuntimeError('Discontinuous camera recording')
    command = ['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
               '-s',f'{SIZE[0]}x{SIZE[1]}','-r',str(FPS),'-i','-','-an','-c:v','libx264',
               '-threads','4','-preset','veryfast','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart','-metadata:s:v:0','language=eng',str(output)]
    with subprocess.Popen(command,stdin=subprocess.PIPE) as encoder:
        try:
            for n in range(math.ceil(duration*FPS)):
                t = (n+1)/FPS
                ci = max(0,bisect.bisect_right(stamps,t)-1)
                si = max(0,bisect.bisect_right(state_times,t)-1)
                state = states[si]
                with Image.open(frames[ci]) as cam:
                    latest = events[max(0,bisect.bisect_right(event_times,t)-1)]
                    frame = still(cam,t,state,plans.get(state['revision']),latest,assigned)
                encoder.stdin.write(frame.tobytes())
        finally:
            encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError('FFmpeg encoding failed')
