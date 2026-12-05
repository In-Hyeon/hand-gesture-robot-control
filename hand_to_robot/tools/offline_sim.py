"""ROS 없이 가짜 시나리오를 돌려 CSV 와 그래프(PNG)를 만든다.  사용: python3 tools/offline_sim.py"""
import csv
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from hand_to_robot.core.generator import CommandGenerator, GenParams, HandInput  # noqa: E402
from hand_to_robot.core.scenario import PERIOD, demo_hand  # noqa: E402

HZ = 30.0
g = CommandGenerator(GenParams(require_joint_state=False))
rows, t, last, last_rx = [], 0.0, None, 0.0
while t < PERIOD:
    s = demo_hand(t)
    if s is not None:
        last, last_rx = s, t
    h = None if last is None else HandInput(last[0], last[1], last[2], last[3], last[4], last_rx)
    cmd = g.update(h, t)
    rows.append([round(t, 3), cmd.state, *[round(q, 5) for q in cmd.target],
                 *[round(q, 4) for q in cmd.joints], cmd.gripper])
    t += 1.0 / HZ

out = os.path.join(os.path.dirname(__file__), 'offline_sim.csv')
with open(out, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['t', 'state', 'x', 'y', 'z', 'j1', 'j2', 'j3', 'j4', 'j5', 'gripper'])
    w.writerows(rows)
print('saved', out)
try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ts = [r[0] for r in rows]
    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for i, n in enumerate('xyz'):
        ax[0].plot(ts, [r[2 + i] for r in rows], label=n)
    ax[0].plot(ts, [r[10] * 0.05 for r in rows], '--', label='gripper(x0.05)')
    ax[0].set_ylabel('target [m]'); ax[0].legend(ncol=4)
    names = ['TIMEOUT', 'IDLE', 'HOLD', 'GRIPPER_LOCK', 'TRACKING']
    ax[1].step(ts, [names.index(r[1]) for r in rows], where='post')
    ax[1].set_yticks(range(len(names))); ax[1].set_yticklabels(names)
    ax[1].set_xlabel('t [s]')
    fig.tight_layout()
    png = out.replace('.csv', '.png')
    fig.savefig(png, dpi=110)
    print('saved', png)
except ImportError:
    print('matplotlib 없음: CSV 만 저장')
