"""Charging requires a request and a stationary robot inside a pad."""

import pytest
from sensor_msgs.msg import BatteryState

from ranger_gazebo.battery import Battery


@pytest.mark.parametrize("x,rate,requested", [(0.25, 0, True), (0, 0.1, True), (0, 0, False)])
def test_no_charge(x, rate, requested):
    battery = Battery([(0, 0)], 10, 0.5, 0.2)
    for i in range(30):
        status = battery.update(i / 10, (x, 0), rate, requested)
        assert status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        assert battery.level == 0.5


def test_odom_drain_and_stationary_charge():
    battery = Battery([(0, 0)], 10, 0.5, 0.2)
    battery.update(0, (-1, 0), 0, True)
    for i in range(1, 11):
        battery.update(i / 10, (-1 + i / 10, 0), 0, True)
    assert battery.level == pytest.approx(0.4)
    for i in range(11, 16):
        assert (
            battery.update(i / 10, (0, 0), 0, True) == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        )
    assert battery.update(1.7, (0, 0), 0, True) == BatteryState.POWER_SUPPLY_STATUS_CHARGING
    assert battery.level == pytest.approx(0.44)
    for i in range(18, 60):
        status = battery.update(i / 10, (0, 0), 0, True)
    assert status == BatteryState.POWER_SUPPLY_STATUS_FULL
    assert battery.level == 1
    battery.update(6, (11, 0), 0, False)
    assert battery.level == 0
