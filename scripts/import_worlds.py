"""Convert original Ranger indoor scenes into static Fortress worlds and aligned Nav2 maps."""

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

OUTPUT = Path(__file__).resolve().parents[1] / "src/ranger_gazebo"
RESOLUTION = 0.05


def pose(node):
    return tuple(map(float, node.findtext("pose", "0 0 0 0 0 0").split()))


def solids(file):
    world = ET.parse(file).find("world")
    # Classic stores the edited world pose in state, overriding the original model pose.
    states = {
        (m.get("name"), link.get("name")): pose(link)
        for m in world.findall("state/model")
        for link in m.findall("link")
    }
    for model in world.findall("model"):
        for link in model.findall("link"):
            x, y, z, _, _, a = states[model.get("name"), link.get("name")]
            for collision in link.findall("collision"):
                geom = collision.find("geometry")[0]
                if geom.tag == "plane":
                    continue
                dx, dy, dz, _, _, yaw = pose(collision)
                if geom.tag == "box":
                    sx, sy, h = map(float, geom.findtext("size").split())
                elif geom.tag == "cylinder":
                    sx = sy = 2 * float(geom.findtext("radius"))
                    h = float(geom.findtext("length"))
                else:
                    raise ValueError(f"Unsupported geometry in {file}: {geom.tag}")
                yield (
                    x + dx * math.cos(a) - dy * math.sin(a),
                    y + dy * math.cos(a) + dx * math.sin(a),
                    z + dz,
                    a + yaw,
                    sx,
                    sy,
                    h,
                    geom.tag,
                )


def convert(file):
    name = file.stem
    objects = list(solids(file))
    # Keep the original start of the lab coverage experiment at local (0,0).
    start = (-3.0, 4.0) if name == "world_12_11" else (0.0, 0.0)
    extent = np.array([(x, y) for x, y, *_ in objects])
    radii = (
        np.array(
            [
                [
                    abs(math.cos(a)) * sx + abs(math.sin(a)) * sy,
                    abs(math.cos(a)) * sy + abs(math.sin(a)) * sx,
                ]
                for _, _, _, a, sx, sy, _, _ in objects
            ]
        )
        / 2
    )
    lower = np.floor((extent - radii).min(axis=0) - 0.5)
    upper = np.ceil((extent + radii).max(axis=0) + 0.5)
    width, height = np.rint((upper - lower) / RESOLUTION).astype(int)
    pixels = np.full((height, width), 254, dtype=np.uint8)
    for x, y, z, a, sx, sy, h, kind in objects:
        if z - h / 2 > 0.48 or z + h / 2 < 0.02:
            continue
        reach = math.hypot(sx, sy) / 2 + RESOLUTION
        i, j = np.maximum(0, np.floor((np.array([x, y]) - reach - lower) / RESOLUTION).astype(int))
        u, v = np.ceil((np.array([x, y]) + reach - lower) / RESOLUTION).astype(int)
        region = pixels[j:v, i:u]
        yy, xx = np.ogrid[: region.shape[0], : region.shape[1]]
        dx = lower[0] + (xx + i + 0.5) * RESOLUTION - x
        dy = lower[1] + (yy + j + 0.5) * RESOLUTION - y
        c, s = math.cos(a), math.sin(a)
        if kind == "box":
            hit = (abs(c * dx + s * dy) <= sx / 2) & (abs(-s * dx + c * dy) <= sy / 2)
        else:
            hit = dx**2 + dy**2 <= (sx / 2) ** 2
        region[hit] = 0
    # Find a free spawn if the old world has a wall or a prop at the origin.
    clear = math.ceil(0.55 / RESOLUTION)
    sums = np.pad((pixels == 0).astype(np.int32), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    k = 2 * clear + 1
    ys, xs = np.where(sums[k:, k:] - sums[:-k, k:] - sums[k:, :-k] + sums[:-k, :-k] == 0)
    free = lower + (np.column_stack((xs, ys)) + clear + 0.5) * RESOLUTION
    nearest = free[((free - start) ** 2).sum(axis=1).argmin()]
    if math.dist(nearest, start) > RESOLUTION:
        start = nearest
    origin = lower - start
    output = OUTPUT / "scenes"
    output.mkdir(exist_ok=True)
    (output / f"{name}.pgm").write_bytes(
        f"P5\n{width} {height}\n255\n".encode() + pixels[::-1].tobytes()
    )
    config = dict(
        image=f"{name}.pgm",
        resolution=RESOLUTION,
        origin=[*origin.tolist(), 0.0],
        negate=0,
        occupied_thresh=0.65,
        free_thresh=0.196,
    )
    (output / f"{name}.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    doc = ET.parse(OUTPUT / "worlds/lab.sdf")
    arena = doc.find("world/model")
    for link in arena.findall("link")[1:]:
        arena.remove(link)
    for size in arena.findall("link/*/geometry/box/size"):
        size.text = "200 200 0.1"
    for i, (x, y, z, a, sx, sy, h, kind) in enumerate(objects):
        link = ET.SubElement(arena, "link", name=f"solid_{i}")
        ET.SubElement(
            link, "pose"
        ).text = f"{x - start[0]:.7f} {y - start[1]:.7f} {z:g} 0 0 {a:.7f}"
        for tag in ("collision", "visual"):
            part = ET.SubElement(link, tag, name=tag)
            shape = ET.SubElement(ET.SubElement(part, "geometry"), kind)
            if kind == "box":
                ET.SubElement(shape, "size").text = f"{sx:g} {sy:g} {h:g}"
            else:
                ET.SubElement(shape, "radius").text = str(sx / 2)
                ET.SubElement(shape, "length").text = str(h)
        material = ET.SubElement(part, "material")
        ET.SubElement(material, "ambient").text = "0.48 0.56 0.64 1"
        ET.SubElement(material, "diffuse").text = "0.50 0.60 0.72 1"
    ET.indent(doc)
    doc.write(output / f"{name}.sdf", encoding="utf-8", xml_declaration=True)
    print(name, len(objects), start, width, height)


def convert_catalog(folder):
    """Port standalone example worlds. Keep explicit external resource references."""
    target = OUTPUT / "catalog"
    target.mkdir(exist_ok=True)
    for file in sorted(folder.rglob("*.world")):
        if (OUTPUT / "scenes" / (file.stem + ".sdf")).exists():
            continue
        name = "_".join(file.relative_to(folder).with_suffix("").parts)
        source = ET.parse(file).find("world")
        doc = ET.parse(OUTPUT / "worlds/lab.sdf")
        world = doc.find("world")
        arena = world.find("model")
        for link in arena.findall("link")[1:]:
            arena.remove(link)
        for size in arena.findall("link/*/geometry/box/size"):
            size.text = "500 500 0.1"
        arena.set("name", "ranger_ground")
        state = {m.get("name"): m.findtext("pose") for m in source.findall("state/model")}
        for model in source:
            if model.tag not in ("include", "model", "actor"):
                continue
            if model.get("name") in ("ground_plane", "sun") or model.findtext("uri") in (
                "model://sun",
                "model://ground_plane",
            ):
                continue
            # Use the saved pose and discard Classic plugins and material scripts.
            saved = state.get(model.get("name"))
            if saved:
                element = model.find("pose")
                if element is None:
                    element = ET.SubElement(model, "pose")
                element.text = saved
            for parent in model.iter():
                for child in list(parent):
                    if child.tag in ("plugin", "script") and parent.tag != "actor":
                        parent.remove(child)
            for uri in model.iter("uri"):
                if uri.text.startswith("/home/"):
                    if "/meshes/" in uri.text:
                        uri.text = "model://husky_ur3/meshes/" + uri.text.split("/meshes/", 1)[1]
                    else:
                        uri.text = "model://human_female/pupils.dae"
            world.append(model)
        ET.indent(doc)
        doc.write(target / (name + ".sdf"), encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path, help="Root of the ROS 1 checkout")
    archive = parser.parse_args().archive
    folder = (
        archive / "ranger_mini_ws/src/ugv_gazebo_sim-old_version/ranger/ranger_mini_gazebo/worlds"
    )
    for scene in (
        "HRI_MAP",
        "HRI_lab",
        "world_12_11",
        "world_create_map",
        "world_create_map2",
        "world_create_map3",
        "test_world",
        "test_world_2nd",
        "gaitech",
    ):
        convert(folder / f"{scene}.world")
    convert(archive / "Sprinkler_Robot_Path_Planning/map/room.world")
    convert_catalog(folder)
