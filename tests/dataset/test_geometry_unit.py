from math import dist, pi, sqrt

import pytest


def test_t02_shortest_static_path_and_disconnected_or_invalid_endpoints():
    pytest.importorskip("shapely")
    from shapely.geometry import LineString, box
    from shapely.ops import unary_union

    from narrow_nav.dataset.geometry import centre_space, shortest_path

    rectangle = box(-3, -2, 3, 2)
    map_with_obstacle = rectangle.difference(box(-1, -1, 1, 1))
    path = shortest_path(map_with_obstacle, (-2.0, 0.0), (2.0, 0.0))
    assert LineString(path).length == pytest.approx(2 + 2 * sqrt(2))
    assert map_with_obstacle.area == pytest.approx(20.0)
    assert shortest_path(centre_space(rectangle, 0.25), (-2.0, 0.0), (2.0, 0.0)) == (
        (-2.0, 0.0),
        (2.0, 0.0),
    )
    assert shortest_path(map_with_obstacle, (0.0, 0.0), (2.0, 0.0)) is None
    assert shortest_path(map_with_obstacle, (2.0, 0.0), (10.0, 0.0)) is None
    connected = unary_union(
        [box(-3, -1, -1, 1), box(-1, -0.2, 1, 0.2), box(1, -1, 3, 1)]
    )
    assert shortest_path(centre_space(connected, 0.25), (-2.0, 0.0), (2.0, 0.0)) is None


def test_t02_directional_sweep_catches_mid_route_obstacle_and_yaw():
    pytest.importorskip("shapely")
    from shapely.geometry import box

    from narrow_nav.dataset.geometry import Footprint

    body = Footprint(box(-0.4, -0.2, 0.4, 0.2), 0.0)
    hallway = box(-3, -0.3, 3, 0.3)
    a, b = (-2, 0), (2, 0)
    assert hallway.contains(body.sweep(a, b, 0))
    assert not hallway.contains(body.sweep(a, b, pi / 2))
    with_obstacle = hallway.difference(box(-0.1, -0.05, 0.1, 0.05))
    assert with_obstacle.contains(body.at(a, 0))
    assert with_obstacle.contains(body.at(b, 0))
    assert not with_obstacle.contains(body.sweep(a, b, 0))


def test_t03_continuous_pair_check_detects_crossing_between_samples():
    pytest.importorskip("shapely")
    from narrow_nav.dataset.geometry import pair_clearance, timed_route

    a, b = [(-2, 0), (2, 0)], [(0, -2), (0, 2)]
    radii = {"robot": 0.18, "human": 0.25}
    offsets = {"robot": 0.0, "human": 0.04}
    simultaneous = {"robot": timed_route(a, 1.0), "human": timed_route(b, 1.0)}
    slack, nearest = pair_clearance(simultaneous, radii, offsets)
    assert dist(a[0], b[0]) > sum(radii.values())
    assert dist(a[-1], b[-1]) > sum(radii.values())
    assert nearest["time_s"] == 2.0
    assert slack == pytest.approx(-0.47)
    delayed = {**simultaneous, "robot": timed_route(a, 1.0, 4.0)}
    assert pair_clearance(delayed, radii, offsets)[0] > 0
