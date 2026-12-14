"""Re-run only the archived trajectory solver; never start Gazebo or a controller."""
import argparse
from pathlib import Path
import json
from panda_manipulation.projection_refusal import replay,selected_event


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path)
    p.add_argument('--timing-sequence',type=int)
    args=p.parse_args()
    result=json.loads((args.capture/'result.json').read_text())
    try:print(replay(selected_event(result,args.timing_sequence)))
    except ValueError as exc:p.error(str(exc))
