"""Start an isolated Gazebo server and capture its optical sensor, keyed by simulation time."""
import os
import signal
import subprocess
import threading
import time
import uuid
from pathlib import Path

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

from warehouse.world import CAM_SIZE, write_world


def capture(run):
    root = Path(__file__).resolve().parents[1]
    run = Path(run).resolve()
    frames = run/'camera'
    frames.mkdir(parents=True)
    world = run/'warehouse.sdf'
    write_world(world)
    os.environ['GZ_PARTITION'] = 'warehouse_'+uuid.uuid4().hex
    os.environ['GZ_IP'] = '127.0.0.1'
    node = Node()
    lock = threading.Lock()
    errors = []

    def store(msg):
        try:
            if (msg.width, msg.height) != CAM_SIZE or msg.step != msg.width*3:
                raise RuntimeError('Unexpected Gazebo camera format')
            stamp = msg.header.stamp
            micros = stamp.sec*1000000 + stamp.nsec//1000
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height,msg.width,3)
            with lock:
                ok = cv2.imwrite(str(frames/f'{micros:010d}.jpg'), cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),
                                 [cv2.IMWRITE_JPEG_QUALITY, 94])
            if not ok:
                raise OSError('Camera frame write failed')
        except Exception as exc:
            errors.append(str(exc))

    cv2.setNumThreads(1)
    if not node.subscribe(Image, '/warehouse/overview', store):
        raise RuntimeError('Camera subscription failed')
    env = dict(os.environ, WAREHOUSE_RUN_DIR=str(run), GZ_SIM_SYSTEM_PLUGIN_PATH=str(root/'warehouse'),
               PYTHONPATH=os.pathsep.join(map(str,[root,root/'warehouse'])),
               GZ_SIM_LOG_PATH=str(run/'logs'), GZ_LOG_PATH=str(run/'logs'),
               GZ_CONFIG_PATH='/usr/share/gz', GZ_SIM_RESOURCE_PATH=str(run))
    with (run/'gazebo.log').open('w') as log:
        proc = subprocess.Popen(['/usr/bin/gz','sim','-s','-r','--headless-rendering','-v','3',str(world)],
                                env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        started = time.monotonic()
        try:
            while not (run/'result.json').exists():
                if errors or (run/'error.txt').exists() or proc.poll() is not None:
                    raise RuntimeError('Gazebo run failed')
                elapsed = time.monotonic()-started
                if elapsed > 240 or (elapsed > 55 and not any(frames.iterdir())):
                    raise TimeoutError('Gazebo simulation or camera timed out')
                time.sleep(0.15)
            # Capture post-delivery hold frames even when the render thread lags physics.
            time.sleep(0.8)
        except Exception as exc:
            details = (run/'error.txt').read_text() if (run/'error.txt').exists() else ''
            details += '\n'+(run/'gazebo.log').read_text(errors='replace')[-3500:]
            raise RuntimeError(f'{exc}\n{details}\n{errors[:1]}') from exc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            node.unsubscribe('/warehouse/overview')
    if not any(frames.iterdir()):
        raise RuntimeError('No camera frames captured')


if __name__ == '__main__':
    import sys
    capture(Path(sys.argv[1]))
