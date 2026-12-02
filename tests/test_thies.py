import unittest
from contextlib import nullcontext, redirect_stdout
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from lidar_feedback import WindReading
from lidar_feedback.thies import main, read_thies_wind


class ThiesTests(unittest.TestCase):
    def read(self, telegram, bearing=0, parsed=None):
        reader = SimpleNamespace(
            open_port=lambda port, baud: nullcontext(None),
            read_telegram=lambda port: telegram,
            parse_telegram=lambda raw: parsed,
        )
        with patch("lidar_feedback.thies._load_reader", return_value=reader):
            return read_thies_wind(Path("unused.py"), "/dev/test", 9600, bearing)

    def test_checksum_valid_telegram_uses_surveyed_north(self):
        reading = self.read("003.2;270;+000.0;+00;+018.5;06;3B", bearing=95)
        self.assertEqual(reading, WindReading(3.2, 5))

    def test_valid_calm_telegram_has_no_bearing(self):
        reading = self.read("000.0;322;+000.0;+00;+07.9;0E;7D", bearing=95)
        self.assertEqual(reading, WindReading(0))

    def test_corrupt_or_faulted_telegrams_have_no_reading(self):
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            self.read("003.2;271;+000.0;+00;+018.5;06;3B")
        with self.assertRaisesRegex(ValueError, "measurement fault"):
            self.read("003.2;270;+000.0;+00;+018.5;21;3E")

    def test_uses_upstream_parser_for_space_delimited_telegrams(self):
        reading = self.read(
            "3.2  270  00  A3",
            parsed={"wind_speed_horizontal": 3.2, "wind_dir_azimuth": 270, "status": "00"},
        )
        self.assertEqual(reading, WindReading(3.2, 270))

    def test_absent_telegram_has_no_reading(self):
        with self.assertRaisesRegex(ValueError, "no Thies telegram"):
            self.read(None)

    def test_terminal_watch_prints_valid_wind_and_calm(self):
        reader = SimpleNamespace(
            open_port=Mock(return_value=nullcontext(None)),
            read_telegram=Mock(side_effect=[
                "000.2;322;+000.0;+00;+07.9;0E;7F",
                "000.0;322;+000.0;+00;+07.9;0E;7D",
                KeyboardInterrupt,
            ]),
        )
        output = StringIO()
        with patch("lidar_feedback.thies._load_reader", return_value=reader), redirect_stdout(output):
            self.assertEqual(main(["--port", "/dev/test", "--watch"]), 0)
        reader.open_port.assert_called_once_with("/dev/test", 9600)
        self.assertEqual(output.getvalue().splitlines(), [
            "Wind 0.20 m/s from 322° (sensor frame)",
            "Wind 0.00 m/s (calm)",
        ])


if __name__ == "__main__":
    unittest.main()
