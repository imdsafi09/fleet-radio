"""Without its metadata, a folder is not a bag. That needs a plain answer."""

import pytest

from fleet_radio import RadioError
from fleet_radio.bag import run_bag


def test_a_recording_that_was_cut_off(tmp_path):
    (tmp_path / "cut_off").mkdir()
    with pytest.raises(RadioError, match="Cannot read"):
        run_bag(tmp_path / "cut_off", tmp_path / "out", None)
