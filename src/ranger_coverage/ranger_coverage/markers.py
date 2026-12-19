"""Overlay special route legs and dock positions on the RViz coverage path."""

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def overlays(header, stations=(), route=None, mission=None):
    def marker(name, kind, rgb, width):
        item = Marker(header=header, ns=name, type=kind)
        item.scale.x = item.scale.y = item.scale.z = width
        item.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
        return item

    pads = marker("stations", Marker.CUBE_LIST, (1.0, 0.44, 0.05), 0.16)
    pads.points = [Point(x=float(x), y=float(y), z=0.08) for x, y in stations]
    connectors = marker("connectors", Marker.LINE_LIST, (0.94, 0.18, 0.20), 0.053)
    trips = marker("charging", Marker.LINE_LIST, (1.0, 0.81, 0.09), 0.06)

    def edge(item, start, end, height):
        for x, y, *_ in (start, end):
            item.points.append(Point(x=float(x), y=float(y), z=height))

    if route:
        for i, leg in enumerate(route.legs):
            if leg == "connector":
                edge(connectors, route.poses[i], route.poses[i + 1], 0.04)
            elif leg == "dock":
                edge(trips, route.poses[i], route.poses[i + 1], 0.07)
    if mission and mission.phase in ("returning", "charging", "resuming", "parking", "docking"):
        indices = mission.trip
        if mission.phase in ("parking", "docking"):
            indices = mission.home(mission.completed - 1)
        for a, b in zip(indices, indices[1:], strict=False):
            edge(trips, mission.points[a], mission.points[b], 0.07)

    markers = [pads, connectors, trips]
    for item in markers:
        if not item.points:
            item.action = Marker.DELETE
    return MarkerArray(markers=markers)
