import pytest

from so101_cameras.devices import pick_devices

P = '/dev/v4l/by-path/platform-vhci_hcd.0-usb-0:{}:1.0-video-index0'


def test_lowest_port_is_wrist():
    assert pick_devices([P.format(3), P.format(1)]) == (P.format(1), P.format(3))


def test_ports_sort_as_numbers():
    assert pick_devices([P.format(10), P.format(2)]) == (P.format(2), P.format(10))


def test_ghost_ports_are_ignored():
    assert pick_devices([P.format(i) for i in (1, 2, 5, 6)]) == (P.format(5), P.format(6))


@pytest.mark.parametrize('n', [0, 1])
def test_needs_exactly_two(n):
    with pytest.raises(RuntimeError):
        pick_devices([P.format(i) for i in range(1, n + 1)])
