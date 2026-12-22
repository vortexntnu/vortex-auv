r"""A/B test: run variants on the same courses and compare them pairwise.

    python3 -m vortex_autonomy.mock.compare --seeds 0-99 \\
        base= cluster=world.estimator=cluster kde=world.estimator=kde

Each variant is name=override[,override...]. The first one is the baseline.
Prints mean/min score, collisions and the mean paired difference to the
baseline with its standard error (a difference under ~2 SE is noise).
"""

from __future__ import annotations

import argparse
import math
from multiprocessing import Pool

from .run import _job, parse_seeds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("variants", nargs="+")
    ap.add_argument("--seeds", default="0-99")
    ap.add_argument("--difficulty", type=float, nargs="+", default=[1.0])
    ap.add_argument("--map-sigma", type=float, default=1.0)
    ap.add_argument("--no-map", action="store_true")
    ap.add_argument("--profile", default="robosub")
    ap.add_argument(
        "--share", action="store_true", help="score as per mille of the possible points"
    )
    ap.add_argument("-j", type=int, default=12)
    a = ap.parse_args()
    seeds = parse_seeds(a.seeds)
    variants = []
    for v in a.variants:
        name, _, sets = v.partition("=")
        variants.append((name, [s for s in sets.split(",") if s]))
    for diff in a.difficulty:
        print(
            f"\n### {a.profile}, difficulty {diff}, map sigma {a.map_sigma}{' (no map)' if a.no_map else ''}, {len(seeds)} courses"
        )
        print(
            f"{'variant':12} {'mean':>6} {'min':>6} {'p10':>6} {'time':>5} {'coll':>5} {'diff vs base':>16}"
        )
        base = None
        for name, sets in variants:
            args = [
                (s, _cfg(), a.no_map, a.map_sigma, diff, False, False, sets, a.profile)
                for s in seeds
            ]
            with Pool(a.j) as p:
                rs = p.map(_job, args)
            sc = [r["score"] if not a.share else 1000 * r["share"] for r in rs]
            sc = [round(x) for x in sc]
            srt = sorted(sc)
            col = sum(len(r["collisions"]) for r in rs)
            t = sum(r["time"] for r in rs) / len(rs)
            d = ""
            if base is None:
                base = sc
            else:
                dd = [x - y for x, y in zip(sc, base)]
                m = sum(dd) / len(dd)
                se = math.sqrt(sum((x - m) ** 2 for x in dd) / (len(dd) - 1) / len(dd))
                d = f"{m:+7.0f} ± {se:4.0f}"
            print(
                f"{name:12} {sum(sc) / len(sc):6.0f} {srt[0]:6d} {srt[len(srt) // 10]:6d} {t:5.0f} {col:5d} {d:>16}"
            )


def _cfg():
    from .run import DEFAULT_CFG

    return DEFAULT_CFG


if __name__ == "__main__":
    main()
