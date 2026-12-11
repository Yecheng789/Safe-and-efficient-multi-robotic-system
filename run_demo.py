#!/usr/bin/python3
"""Run the five-robot mission, verify its trace and export the recording."""
import argparse
import os
from pathlib import Path
import sys
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('artifacts'))
    args = parser.parse_args()
    # Use the system Harmonic ABI for both the simulator and its Python bindings.
    if 'LD_LIBRARY_PATH' in os.environ:
        env = os.environ.copy()
        env.pop('LD_LIBRARY_PATH')
        os.execve(sys.executable,[sys.executable,*sys.argv],env)
    from warehouse.capture import capture
    from warehouse.video import encode
    from warehouse.verify import verify
    args.output.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.warehouse-',dir=args.output) as tmp:
        run = Path(tmp)
        print('Recording Gazebo camera frames...',flush=True)
        capture(run)
        result = verify(run)
        print('Verified all five deliveries. Encoding video...',flush=True)
        encode(run,run/'warehouse-demo.mp4')
        for name in ('warehouse-demo.mp4','result.json','trace.jsonl','warehouse.sdf'):
            (run/name).replace(args.output/name)
        print(f'{args.output}/warehouse-demo.mp4  |  {result["sim_seconds"]:.2f} simulation seconds')


if __name__ == '__main__':
    main()
