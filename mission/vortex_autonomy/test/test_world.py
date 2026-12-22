import math

import numpy as np
import yaml

from vortex_autonomy.geometry import Pose
from vortex_autonomy.mock.run import DEFAULT_CFG
from vortex_autonomy.world import Detection, World


def test_unread_labels_do_not_outvote_a_read_one():
    w = World(yaml.safe_load(open(DEFAULT_CFG)))
    for k in range(6):
        w.add(
            [
                Detection(
                    "bin_search_rescue",
                    k * 0.2,
                    np.array([3.0, 0, 2]),
                    np.eye(3) * 0.01,
                )
            ],
            k * 0.2,
        )
    tr = w.tracks[0]
    w.recount(tr, ["bin_unknown"] * 26)
    assert tr.cls == "bin_search_rescue"
    w.recount(tr, ["bin_unknown"] * 25 + ["bin_survey_repair"])
    assert tr.cls == "bin_survey_repair"


def test_direction_of_an_opening_whose_signs_say_nothing():
    w, robot = World(yaml.safe_load(open(DEFAULT_CFG))), Pose(0, 0, 1, 0)
    w.set_prior({"gate": Pose(5, 5, 1, math.radians(60))}, Pose())

    def see(cls, x, y):
        for k in range(6):
            w.add(
                [Detection(cls, k * 0.2, np.array([x, y, 1.0]), np.eye(3) * 0.01)],
                k * 0.2,
            )

    see("gate_search_rescue", 4.5, 5.5)
    tr = w.tracks[0]
    assert (
        abs(w.direction(tr, robot) - math.radians(60)) < 0.1
    )  # one sign: as on the map
    see("gate_survey_repair", 5.5, 4.5)
    assert (
        abs(math.sin(w.direction(tr, robot) - math.radians(45))) < 0.05
    )  # two: across the line between them
