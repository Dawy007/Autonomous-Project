"""When did the lane manager's 'temporarily unavailable' warnings start, relative to driving?"""
import re
log = open('/tmp/auto.log').read().splitlines()
ts = lambda l: float(re.search(r'\[(\d+\.\d+)\]', l).group(1))
follow = next(ts(l) for l in log if 'State changed: INITIALIZING -> FOLLOW' in l)
warns = [ts(l) for l in log if 'temporarily unavailable' in l]
print('driving started (FOLLOW) at t=0; first warning at %+.1f s, last at %+.1f s, %d warnings'
      % (warns[0] - follow, warns[-1] - follow, len(warns)) if warns else 'no warnings')
