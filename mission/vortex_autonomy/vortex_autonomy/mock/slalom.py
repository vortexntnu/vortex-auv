"""Compare ways through the slalom: only the start opening and the rows.

python3 -m vortex_autonomy.mock.slalom --seeds 0-39 [--profile random]
    [--methods straight three_points] [--set mock.omega=0.1]
"""

import argparse
from multiprocessing import Pool

import numpy as np

from .run import DEFAULT_CFG, _job, parse_seeds


def main():
    from ..tasks import ROW_MOVES
    from . import slalom_methods  # noqa: F401

    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="0-39")
    ap.add_argument("--profile", default="robosub")
    ap.add_argument("--methods", nargs="*", default=list(ROW_MOVES))
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--difficulty", type=float, default=1.0)
    ap.add_argument("-j", type=int, default=14)
    a = ap.parse_args()
    seeds = parse_seeds(a.seeds)
    from .sim import make_course

    seeds = [
        s
        for s in seeds
        if any(e.kind == "rows" for e in make_course(s, a.profile).elements)
    ]
    jobs = [
        (
            s,
            DEFAULT_CFG,
            False,
            1.0,
            a.difficulty,
            False,
            False,
            [f"mock.rows={m}", *a.set],
            a.profile,
        )
        for m in a.methods
        for s in seeds
    ]
    with Pool(a.j) as p:
        rs = p.map(_job, jobs, chunksize=1)
    print(f"### {a.profile}, {len(seeds)} courses {a.set}")
    print(
        f"{'method':20} {'points':>7} {'hit runs':>8} {'contacts':>8} {'off sd':>7} {'time':>5} crashes"
    )
    for k, m in enumerate(a.methods):
        r = rs[k * len(seeds) : (k + 1) * len(seeds)]
        got = [sum(p for _, w, p in x["points"] if ": row " in w) for x in r]
        top = [got_ + x.get("lost", {}).get("rows", 0) for got_, x in zip(got, r)]
        hits = [
            sum(" side " in c[1] or " mid " in c[1] for c in x["collisions"]) for x in r
        ]
        off = np.array([v for x in r for v in x.get("row_cross", [])] or [np.nan])
        print(
            f"{m:20} {100 * sum(got) / max(1, sum(top)):6.0f}% {100 * np.mean([h > 0 for h in hits]):7.0f}% {sum(hits):8d} "
            f"{off.std():7.3f} {np.mean([x['time'] for x in r]):5.0f} {sum('crash' in x for x in r)}"
        )


if __name__ == "__main__":
    main()
