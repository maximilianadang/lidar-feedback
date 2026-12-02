"""Keep the simulator's operator controls in sync with the experiment configuration."""

import importlib.util
import unittest
from dataclasses import fields
from html.parser import HTMLParser
from importlib.resources import files

if importlib.util.find_spec("numpy") is None:
    raise unittest.SkipTest("Install the sim extra to check the simulator controls.")

from lidar_feedback.simulator.config import Experiment


class SettingsParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.in_settings = False
        self.names = []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == "form":
            self.in_settings = attrs.get("id") == "settings"
        if self.in_settings:
            if "data-vector" in attrs:
                self.names.append(attrs["data-vector"])
            elif tag in {"input", "select", "textarea"} and "name" in attrs:
                self.names.append(attrs["name"])

    def handle_endtag(self, tag):
        if tag == "form":
            self.in_settings = False


class BrowserSettingsTests(unittest.TestCase):
    def test_each_operator_setting_has_one_control(self):
        parser = SettingsParser()
        parser.feed(files("lidar_feedback.simulator").joinpath("web/index.html").read_text())
        names = {field.name for field in fields(Experiment)}
        # These histories are recorded when the operator switches either selector live.
        names.difference_update({"estimator_switches", "scan_policy_switches", "field_preview"})
        names.remove("mass_rate_mg_s")
        names.add("mass_rate_g_s")
        self.assertCountEqual(parser.names, names)
