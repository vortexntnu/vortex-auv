"""python3 -m pytest test   (from the package folder)"""

import copy
import os
import re

import yaml

from vortex_autonomy import bt, tasks
from vortex_autonomy.check import check
from vortex_autonomy.mock.run import DEFAULT_CFG, run_one

HERE = os.path.join(os.path.dirname(__file__), "..")


def load():
    with open(DEFAULT_CFG) as f:
        return yaml.safe_load(f)


def test_check_finds_mistakes():
    good = load()
    assert check(good)[0] == []
    for key, value in (
        ("template", "row"),
        ("area", "slalm"),
        ("centre", "pole_rd"),
        ("gapp", 1.5),
    ):
        bad = copy.deepcopy(good)
        bad["mission"]["tasks"][1][key] = value
        assert len(check(bad)[0]) == 1, key
    bad = copy.deepcopy(good)
    del bad["mission"]["tasks"][1]["gap"]
    assert "gap is missing" in check(bad)[0][0]


def test_example_course():
    r = run_one(1, profile=os.path.join(HERE, "config", "example_course.yaml"))
    assert r["finished"]
    assert all(r["tasks"].values())


def test_readme_block(tmp_path, monkeypatch):
    with open(os.path.join(HERE, "README.md")) as f:
        code = re.search(r"```python\n(.*?)```", f.read(), re.S)[1]
    ns = {**vars(tasks), "Wait": bt.Wait}
    exec(code, ns)
    monkeypatch.setitem(tasks.TEMPLATES, "hover", ns["hover"])
    monkeypatch.setitem(tasks.PARAMS, "hover", ("area over depth seconds", ""))
    cfg = load()
    cfg["mission"]["tasks"][1:] = [
        {
            "name": "hover",
            "template": "hover",
            "area": "octagon",
            "over": "octagon",
            "depth": 0.8,
            "seconds": 3,
            "budget_s": 150,
        }
    ]
    path = tmp_path / "m.yaml"
    path.write_text(yaml.safe_dump(cfg))
    assert run_one(4, cfg_path=str(path))["tasks"] == {"gate": True, "hover": True}


def test_posts_sway_around_their_place():
    import numpy as np

    from vortex_autonomy.geometry import Pose
    from vortex_autonomy.mock.elements import Rows

    e, rng = (
        Rows("slalom", Pose(5, 0, 0, 0), 3, 1.5, (2, 2), 0, 2.1),
        np.random.default_rng(1),
    )
    rest, far = [p[:2] for p in e.posts], 0.0
    for t in np.arange(0, 40, 0.1):
        e.swing(t, 0.2, 8.0, rng)
        far = max(
            far, max(np.hypot(p[0] - x, p[1] - y) for p, (x, y) in zip(e.posts, rest))
        )
        assert all((o.pose.x, o.pose.y) == p[:2] for o, p in zip(e.objs, e.posts))
    assert 0.19 < far < 0.2001
