"""One thing broken at a time: how much of the score is left, does the mission
still finish and get home? Same courses for every fault.

    python3 -m vortex_autonomy.mock.faults --seeds 0-23 [--profile random]
"""

import argparse
from collections import Counter
from multiprocessing import Pool

import numpy as np

from .run import DEFAULT_CFG, _job, parse_seeds

FAULTS = {
    "nothing": [],
    "map 3 m off": ["mock.map_sigma=3"],
    "no map": ["mock.no_map=true"],
    "60 % of hits lost": ["mock.miss=0.6"],
    "blind 20 s a minute": ["mock.blackout_s=20"],
    "red pole unseen": ["mock.unseen=[pole_red]"],
    "white pole unseen": ["mock.unseen=[pole_white]"],
    "gate half unseen": ["mock.unseen=[gate_search_rescue]"],
    "board unseen": ["mock.unseen=[torpedo_board]"],
    "tools fail half": ["mock.tool_fail=0.5"],
    "drift x5": ["mock.drift=5"],
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="0-23")
    ap.add_argument("--profile", default="robosub")
    ap.add_argument("--only", nargs="*", default=list(FAULTS))
    ap.add_argument("-j", type=int, default=14)
    a = ap.parse_args()
    seeds = parse_seeds(a.seeds)
    jobs = [
        (s, DEFAULT_CFG, False, 1.0, 1.0, False, False, FAULTS[f], a.profile)
        for f in a.only
        for s in seeds
    ]
    with Pool(a.j) as p:
        rs = p.map(_job, jobs, chunksize=1)
    print(
        f"{'fault':22} {'points':>6} {'worst':>6} {'finished':>8} {'home':>5} {'contacts':>8} {'time':>5} crashes  failed tasks"
    )
    for k, f in enumerate(a.only):
        r = rs[k * len(seeds) : (k + 1) * len(seeds)]
        sh = [100 * x["share"] for x in r]
        failed = Counter(t for x in r for t, ok in x["tasks"].items() if not ok)
        print(
            f"{f:22} {np.mean(sh):5.0f}% {min(sh):5.0f}% {sum(x['finished'] for x in r):8d} "
            f"{sum(bool(x['tasks'].get('home')) for x in r):5d} {sum(len(x['collisions']) for x in r):8d} "
            f"{np.mean([x['time'] for x in r]):5.0f} {sum('crash' in x for x in r):7d}  {dict(failed)}"
        )


if __name__ == "__main__":
    main()
