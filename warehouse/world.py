"""Generate the self-contained warehouse SDF. All geometry uses local primitives."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from warehouse.planner import BOXES, CHARGERS, COLORS, HEIGHT, PITCH, RACK_ORIGINS, SLOTS, STARTS, WIDTH, xy
from warehouse.equipment import (ARM_Z, BASE_Z, BELT_END, BELT_TOP, BOX_SIZE, DECK, JAW_OPEN, JAW_PIVOT, L1, L2,
                                 PAD_DROP, PAD_HALF, PAD_OFFSET, SHOULDER, belt_pose)

CAM_SIZE = (1120, 704)
FPS = 20
PARK = (-15, 0)
DARK = '#253844'
STEEL = '#526570'
WHITE = '#e3ecec'
ORANGE = '#d78142'


def sub(parent, tag, value=None, **attrs):
    elem = ET.SubElement(parent, tag, attrs)
    if value is not None:
        elem.text = str(value)
    return elem


def numbers(values):
    return ' '.join(f'{v:.5f}' for v in values)


def rgba(color):
    return numbers([int(color[i:i+2], 16) / 255 for i in (1, 3, 5)] + [1])


def model(world, name, position, static=True):
    m = sub(world, 'model', name=name)
    sub(m, 'pose', numbers((*position, 0, 0, 0)))
    sub(m, 'static', str(static).lower())
    link = sub(m, 'link', name='body')
    if not static:
        sub(link, 'gravity', 'false')
        inertia = sub(link, 'inertial')
        sub(inertia, 'mass', '1')
        tensor = sub(inertia, 'inertia')
        for tag in ('ixx', 'iyy', 'izz'):
            sub(tensor, tag, '0.1')
    return link


def shape(parent, name, p, size, color, collision=False, cylinder=False, yaw=0, pitch=0):
    for tag in (('visual', 'collision') if collision else ('visual',)):
        item = sub(parent, tag, name=name + '_' + tag)
        sub(item, 'pose', numbers((*p, 0, pitch, yaw)))
        geo = sub(item, 'geometry')
        if cylinder:
            cyl = sub(geo, 'cylinder')
            sub(cyl, 'radius', size[0])
            sub(cyl, 'length', size[1])
        else:
            sub(sub(geo, 'box'), 'size', numbers(size))
        if tag == 'visual':
            mat = sub(item, 'material')
            for channel in ('ambient', 'diffuse'):
                sub(mat, channel, rgba(color))
            sub(mat, 'specular', '0.12 0.12 0.12 1')


def arm(robot, chassis, color):
    # Joint frames are at their child link origins in the zero configuration.
    def articulated(name, parent, joint_type, axis, origin, lo, hi):
        link = sub(robot, 'link', name=name)
        sub(link, 'pose', numbers((*origin, 0, 0, 0)))
        sub(link, 'gravity', 'false')
        inertia = sub(link, 'inertial')
        sub(inertia, 'mass', '0.04')
        tensor = sub(inertia, 'inertia')
        for component in ('ixx', 'iyy', 'izz'):
            sub(tensor, component, '0.002')
        joint = sub(robot, 'joint', name=name+'_joint', type=joint_type)
        sub(joint, 'parent', parent)
        sub(joint, 'child', name)
        ax = sub(joint, 'axis')
        sub(ax, 'xyz', axis)
        lim = sub(ax, 'limit')
        sub(lim, 'lower', lo)
        sub(lim, 'upper', hi)
        sub(lim, 'effort', '100')
        sub(lim, 'velocity', '16')
        return link

    sx, sy = SHOULDER
    z = ARM_Z - BASE_Z
    shape(chassis, 'turret', (sx,sy,0.66), (0.11,0.52), DARK, cylinder=True)
    shape(chassis, 'mast', (sx,sy,1.235), (0.079,0.76), '#cfdae0', cylinder=True)
    upper = articulated('shoulder','body','revolute','0 0 1',(sx,sy,z),-20,20)
    shape(upper, 'boom', (L1/2,0,-0.05), (L1,0.118,0.13), '#efae43')
    shape(upper, 'motor', (0,0,-0.038), (0.105,0.16), color, cylinder=True)
    fore = articulated('elbow','shoulder','revolute','0 0 1',(sx+L1,sy,z),-3.15,3.15)
    shape(fore, 'boom', (L2/2,0,0.06), (L2,0.105,0.103), '#f3bb52')
    shape(fore, 'hub', (0,0,0.043), (0.088,0.15), DARK, cylinder=True)
    shape(fore, 'tool_head', (L2,0,0.04), (0.085,0.15), color, cylinder=True)
    end = (sx+L1+L2,sy,z)
    slide = articulated('slide','elbow','prismatic','0 0 -1',end,0,0.86)
    shape(slide,'shaft',(0,0,0.44),(0.031,0.88),'#bdc9cd',cylinder=True)
    wrist = articulated('wrist','slide','revolute','0 0 1',end,-40,40)
    shape(wrist,'servo',(0,0,0.066),(0.105,0.115),'#efae43',cylinder=True)
    shape(wrist,'crossbar',(0,0,0.015),(0.29,0.10,0.070),DARK)
    for side, name in ((-1,'left_jaw'),(1,'right_jaw')):
        finger = articulated(name,'wrist','revolute',f'0 {-side} 0',
                             (end[0]+side*JAW_PIVOT,sy,z),0,JAW_OPEN)
        shape(finger,'knuckle',(0,0,-0.008),(0.06,0.09,0.06),'#d59941')
        angle = -side*math.atan2(PAD_OFFSET,0.11)
        shape(finger,'lever',(side*PAD_OFFSET/2,0,-0.061),
              (0.036,0.066,math.hypot(PAD_OFFSET,0.11)),'#bdced5',pitch=angle)
        shape(finger,'shank',(side*(PAD_OFFSET+0.009),0,-0.173),
              (0.031,0.068,0.136),'#b2c5cc')
        shape(finger,'rubber_pad',(side*PAD_OFFSET,0,-PAD_DROP),
              (2*PAD_HALF,0.088,0.092),'#263942',True)


def camera_pose(eye, focus):
    dx,dy,dz = (b-a for a,b in zip(eye,focus))
    return (*eye, 0, math.atan2(-dz, math.hypot(dx,dy)), math.atan2(dy,dx))


OVERVIEW = camera_pose((-0.9,-17.4,12.1),(-1.85,-0.05,0.28))


def write_world(path):
    sdf = ET.Element('sdf', version='1.9')
    world = sub(sdf, 'world', name='warehouse')
    physics = sub(world, 'physics', name='floor_physics', type='ignored')
    sub(physics, 'max_step_size', 0.025)
    sub(physics, 'real_time_factor', 2)
    sub(world, 'gravity', '0 0 -9.81')
    for system, file in [('Physics', 'physics'), ('Sensors', 'sensors'), ('SceneBroadcaster', 'scene-broadcaster')]:
        plugin = sub(world, 'plugin', filename=f'gz-sim-{file}-system', name='gz::sim::systems::'+system)
        if system == 'Sensors':
            sub(plugin, 'render_engine', 'ogre2')
    plugin = sub(world, 'plugin', filename='gz-sim-python-system-loader-system', name='gz::sim::systems::PythonSystemLoader')
    sub(plugin, 'module_name', 'warehouse_system')
    scene = sub(world, 'scene')
    sub(scene, 'ambient', '0.65 0.65 0.65 1')
    sub(scene, 'background', '0.16 0.21 0.24 1')
    sub(scene, 'shadows', 'true')
    sub(scene, 'grid', 'false')
    light = sub(world, 'light', name='skylight', type='directional')
    sub(light, 'pose', '0 0 12 0 0 0')
    sub(light, 'direction', '0.35 0.50 -1')
    sub(light, 'diffuse', '0.84 0.84 0.84 1')
    sub(light, 'specular', '0.35 0.35 0.35 1')
    sub(light, 'cast_shadows', 'true')
    floor = model(world, 'floor', (0, 0, 0))
    shape(floor, 'apron', (0, 0, -0.15), (90, 90, 0.12), '#465965')
    shape(floor, 'platform', (0, 0, -0.065), (13.7, 9.02, 0.13), '#718890', True)
    for i in range(WIDTH+1):
        shape(floor, 'col'+str(i), ((i-WIDTH/2)*PITCH, 0, 0.003), (0.014, HEIGHT*PITCH, 0.006), '#526a75')
    for j in range(HEIGHT+1):
        shape(floor, 'row'+str(j), (0, (j-HEIGHT/2)*PITCH, 0.004), (WIDTH*PITCH, 0.014, 0.006), '#526a75')
    for y in (-4.25, 4.25):
        shape(floor, 'edge'+str(y), (0, y, 0.007), (13.3, 0.05, 0.014), '#edbb60')
    for x in (-6.64, 6.64):
        shape(floor, 'rail'+str(x), (x, 0, 0.008), (0.05, 8.55, 0.016), '#edbb60')

    for rack_id,(a,b) in RACK_ORIGINS.items():
        x,y = xy((a+0.5,b+0.5))
        rack = model(world, 'rack_'+rack_id, (x,y,0))
        shape(rack, 'plinth', (0,0,0.11), (2.12,1.99,0.22), DARK, True)
        for z in (0.28,0.83):
            shape(rack,'deck'+str(z),(0,0,z),(2.1,1.94,0.085),'#9eafaf',True)
            for dy in (-0.97,0.97):
                shape(rack,f'beam{z}_{dy}',(0,dy,z),(2.14,0.055,0.12),ORANGE,True)
        for dx in (-1.03,1.03):
            for dy in (-0.94,0.94):
                shape(rack,f'post{dx}_{dy}',(dx,dy,0.58),(0.075,0.075,1.16),DARK,True)
        for slot in SLOTS.values():
            if slot.rack == rack_id:
                px,py,top = slot.surface
                thick = top-(0.83+0.085/2)
                shape(rack,'bay_'+str(slot.bay),(px-x,py-y,top-thick/2),
                      (0.59,0.46,thick),'#648986',True)
                for side in (-1,1):
                    shape(rack,f'mark{slot.bay}_{side}',(px-x+side*0.273,py-y,top+0.001),
                          (0.023,0.42,0.002),'#edcd78')

    walls = model(world, 'warehouse_shell', (0,0,0))
    shape(walls, 'north', (0,4.62,0.59), (13.7,0.14,1.18), '#adc3ca', True)
    shape(walls, 'east', (6.80,0,0.36), (0.14,9.24,0.72), '#99b1bc', True)
    shape(walls, 'south_curb', (0,-4.62,0.06), (13.7,0.1,0.12), STEEL, True)
    for k in (-1,1):
        shape(walls, 'west'+str(k), (-6.77,k*2.83,0.72), (0.15,3.54,1.44), '#a5b8c0', True)
        shape(walls, 'doorpost'+str(k), (-6.77,k*0.99,1.03), (0.19,0.15,2.06), '#df9d42', True)
    shape(walls, 'lintel', (-6.77,0,2.0), (0.20,2.13,0.15), '#df9d42', True)
    belt = model(world, 'west_infeed_conveyor', (0,0,0))
    start_x, end_x = -10.95, BELT_END+0.20
    length = end_x-start_x
    middle = (start_x+end_x)/2
    shape(belt,'rubber',(middle,0,BELT_TOP-0.045),(length,0.56,0.09),'#394d59',True)
    for side in (-1,1):
        shape(belt,'frame'+str(side),(middle,side*0.315,0.39),(length,0.063,0.16),STEEL)
    for k in range(13):
        shape(belt,'roller'+str(k),(start_x+0.12+k*(length-0.24)/12,0,0.492),(0.035,0.55,0.008),'#70848a')
    for x in (start_x+0.2,middle,end_x-0.18):
        for y in (-0.23,0.23):
            shape(belt,'leg'+str(x)+str(y),(x,y,0.17),(0.07,0.07,0.34),DARK)
    for i,cell in enumerate(CHARGERS):
        x,y = xy(cell)
        station = model(world, 'charger_'+str(i+1),(x,y,0))
        shape(station,'plate',(0,0,0.008),(0.96,0.90,0.016),'#28755e')
        for k in (-1,1):
            shape(station,'contact'+str(k),(k*0.27,0,0.022),(0.09,0.72,0.012),'#e9c769')
        side = -1 if cell[0]==0 else 1
        shape(station,'tower',(side*0.54,0,0.27),(0.15,0.42,0.54),DARK)
        shape(station,'indicator',(side*0.54,0,0.56),(0.15,0.34,0.055),'#79e5aa')
    for i,name in enumerate(BOXES):
        cargo = model(world,'box_'+name,belt_pose(i,0),False)
        cargo.find('gravity').text = 'true'
        w,d,h = BOX_SIZE
        shape(cargo,'carton',(0,0,h/2),(w,d,h),'#c49360',True)
        shape(cargo,'band',(0,0,h/2),(0.065,d+0.004,h+0.004),COLORS[i])
        shape(cargo,'label',(0.09,-d/2-0.002,0.15),(0.10,0.004,0.072),WHITE)
    for i, start in enumerate(STARTS):
        x,y = xy(start)
        robot = model(world, f'R{i+1}', (x,y,BASE_Z), False)
        shape(robot, 'bumper', (0,0,0.18), (0.70,0.67,0.27), DARK, True)
        shape(robot, 'deck', (0,0,0.342), (0.66,0.63,0.16), COLORS[i])
        shape(robot, 'carrier', (DECK[0],DECK[1],DECK[2]-BASE_Z-0.014), (0.48,0.33,0.028), '#46525a')
        for dx in (-0.31,0.31):
            for dy in (-0.18,0.18):
                shape(robot, f'wheel{dx}_{dy}', (dx,dy,0.10), (0.065,0.14,0.18), '#17252d')
        arm(world.find("model[@name='R%d']" % (i+1)), robot, COLORS[i])
        # High contrast seven-segment roof number on the forward fascia.
        for seg in ['bc', 'abdeg', 'abcdg', 'bcfg', 'acdfg'][i]:
            sx,sy,vertical = {'a':(0,.068,0),'b':(.047,.036,1),'c':(.047,-.036,1),
                'd':(0,-.068,0),'e':(-.047,-.036,1),'f':(-.047,.036,1),'g':(0,0,0)}[seg]
            shape(robot, seg, (sx+0.24,-0.005+sy,0.43), (0.021 if vertical else 0.092,0.066 if vertical else 0.019,0.012), WHITE)
    hazard = model(world, 'aisle_obstruction', (*PARK,-1.2), False)
    shape(hazard, 'base', (0,0,0.12), (0.61,0.58,0.24), DARK, True)
    shape(hazard, 'cover', (0,0,0.27), (0.58,0.55,0.12), '#f17820')
    for k in (-1,0,1):
        shape(hazard, f'stripe{k}', (k*0.15,0,0.335), (0.07,0.50,0.012), '#342c26', yaw=-0.16)
    camera = model(world, 'director_camera', OVERVIEW[:3], False)
    world.find("model[@name='director_camera']/pose").text = numbers(OVERVIEW)
    sensor = sub(camera, 'sensor', name='overview', type='camera')
    sub(sensor, 'topic', '/warehouse/overview')
    sub(sensor, 'always_on', 'true')
    sub(sensor, 'update_rate', FPS)
    lens = sub(sensor, 'camera')
    sub(lens, 'horizontal_fov', '0.96')
    im = sub(lens, 'image')
    sub(im, 'width', CAM_SIZE[0])
    sub(im, 'height', CAM_SIZE[1])
    sub(im, 'format', 'R8G8B8')
    clip = sub(lens, 'clip')
    sub(clip, 'near', 0.1)
    sub(clip, 'far', 100)
    ET.indent(sdf)
    ET.ElementTree(sdf).write(Path(path), encoding='utf-8', xml_declaration=True)
