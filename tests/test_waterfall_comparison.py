"""Exercise comparison panels independently of the number or order of registered choices."""

import importlib.util
import json
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

if importlib.util.find_spec("matplotlib") is None:
    raise unittest.SkipTest("Install the sim extra to render waterfalls.")
import numpy as np

from examples import photon_waterfalls as waterfalls
from lidar_feedback.simulator.config import Experiment
from lidar_feedback.simulator.photon_counts import PhotonBudget
from lidar_feedback.simulator.policies import POLICIES, ScanPolicy
from lidar_feedback.simulator.tracking import TRACKERS, PlumeTrack


class WaterfallTests(unittest.TestCase):
    def test_grid_and_bottom_labels_follow_the_selected_axes(self):
        for rows, columns in ((3, 1), (1, 3), (1, 1)):
            with self.subTest(shape=(rows, columns)), patch.object(waterfalls.Figure, "savefig", autospec=True) as save:
                es = [f"estimator {i}" for i in range(rows)]
                ps = [f"policy {i}" for i in range(columns)]
                counts = np.zeros((rows, columns, 2, 4), dtype=int)
                waterfalls.plot_waterfalls(Path("."), "east", Experiment(), counts, [0, 0.1, 0.2],
                                           np.arange(5), PhotonBudget(), 5, estimators=es, policies=ps)
                panels = save.call_args.args[0].axes[:-1]  # Last axis is the shared color bar.
                self.assertEqual(len(panels), rows * columns)
                for (i, j), ax in zip(np.ndindex(rows, columns), panels):
                    self.assertEqual(ax.get_title(loc="left"), f"{es[i]}  /  {ps[j]}")
                    self.assertEqual(bool(ax.get_xlabel()), i == rows - 1)
                    self.assertEqual(bool(ax.get_ylabel()), j == 0)

    def test_registered_choices_flow_through_run_and_subsetting_preserves_photon_draws(self):
        class ThirdTrack(PlumeTrack):
            name, label = "third", "Third estimator"

        cfg = Experiment(measurement_source="photons", release_s=0.2, tail_s=0.1, parcels=30)
        configs = [cfg, replace(cfg, outlet_bearing_deg=90)]
        with TemporaryDirectory() as tmp, patch.dict(TRACKERS, {"third": ThirdTrack}), \
                patch.dict(POLICIES, {"center_test": ScanPolicy("Center test")}):
            folder = Path(tmp)
            all_counts, _, _ = waterfalls.run_waterfalls(folder, configs, PhotonBudget(), 17)
            self.assertEqual(all_counts.shape[:3], (2, 3, 3))
            subset, _, _ = waterfalls.run_waterfalls(folder, configs, PhotonBudget(), 17,
                                                      estimators=("third", "fixed_gain"), policies=("center_test",))
            np.testing.assert_array_equal(subset[:, :, 0], all_counts[:, [2, 0], 2])
            with np.load(folder / "photon-waterfalls.npz") as data:
                meta = json.loads(data["metadata"].item())
                self.assertEqual(meta["estimator"], ["third", "fixed_gain"])
                self.assertEqual(meta["scan_policy"], ["center_test"])
                np.testing.assert_array_equal(data["panel_photon_seeds"][1, 0, 0], [17, 1, 2, 2])
