import numpy as np
import pytest

from lerobot_conversion.lerobot_video_writer import MIN_EXPORT_VIDEO_HEIGHT, LeRobotVideoWriter


def test_sub_360p_frames_fail_loud(tmp_path):
    writer = LeRobotVideoWriter(tmp_path)
    tiny = [np.zeros((180, 320, 3), dtype=np.uint8)] * 3  # a wrongly-configured NATIVE/4.0 grab
    with pytest.raises(ValueError, match="expected height >= 360"):
        writer.encode_frames_as_video(tiny, 20.0, "observation.images.wrist", 0, 0)


def test_constant_matches_station_recording_height():
    assert MIN_EXPORT_VIDEO_HEIGHT == 360  # config_zed_camera.yml HD720 / 2.0 = 640x360
