from robotiq_conventions import (
    closed01_to_width_percent,
    knuckle_rad_to_closed01,
    width_percent_to_closed01,
)


def test_knuckle_rad_to_closed01_endpoints_and_clipping():
    assert knuckle_rad_to_closed01(0.0) == 0.0
    assert knuckle_rad_to_closed01(0.8) == 1.0
    assert knuckle_rad_to_closed01(0.8208) == 1.0
    assert knuckle_rad_to_closed01(-0.1) == 0.0


def test_width_percent_to_closed01_endpoints_and_clipping():
    assert width_percent_to_closed01(1.0) == 0.0
    assert width_percent_to_closed01(0.0) == 1.0
    assert width_percent_to_closed01(1.1) == 0.0
    assert width_percent_to_closed01(-0.1) == 1.0


def test_closed01_to_width_percent_endpoints_and_clipping():
    assert closed01_to_width_percent(0.0) == 1.0
    assert closed01_to_width_percent(1.0) == 0.0
    assert closed01_to_width_percent(-0.1) == 1.0
    assert closed01_to_width_percent(1.1) == 0.0
