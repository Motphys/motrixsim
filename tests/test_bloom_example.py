"""Check that the Bloom example loads and starts playback without opening a viewer."""

import sys
from pathlib import Path
from unittest.mock import patch

import motrixsim as mx

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))

from viewer import bloom_3d  # noqa: E402


def test_bloom_example_launch():
    with patch.object(mx.viewer, "launch") as launch:
        bloom_3d.main()

    launch.assert_called_once()
    model, data = launch.call_args.args
    assert model is not None and data is not None
    assert launch.call_args.kwargs["play"] is True
