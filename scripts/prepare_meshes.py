"""Group the official Ranger Mini STL triangles by finish without changing their geometry."""

import argparse
import hashlib
import shutil
from pathlib import Path

import numpy as np

# Git blobs from agilexrobotics/ugv_gazebo_sim, tree 4b4c3114c168d574bccd37fd6b29d9127875e744.
BLOBS = {
    "base_link.STL": "7011afa7e032e07526b52ded395cd99f21ade939",
    "ffl_wheel_link.STL": "adcd1142570c5034f45b1cc526d4e714ca6fe866",
    "ffr_wheel_link.STL": "d36223c35b930bb9fe356d64a72304ea3190ebfe",
    "front_left_steering_link.STL": "191b413e9c92801f233c15d2375633dc66de2809",
    "front_right_steering_link.STL": "e9fc177f7c73f2f9e1dbdc7917f1041a87f55e65",
    "rear_left_steering_link.STL": "a1688e8ddb1df2f3479bc54ce94942fe9aa771ec",
    "rear_right_steering_link.STL": "e647934707f37e8110cf0a10d5c761415ae5ce92",
    "rfl_wheel_link.STL": "fd56fa564426cd0972bbbaf12ed891aa7b2b2089",
    "rfr_wheel_link.STL": "a58178a6c42327effedc204d3d46bcccd1c6c8be",
}
MESHES = Path(__file__).resolve().parents[1] / "src/ranger_gazebo/meshes"
TRIANGLE = np.dtype([("normal", "<3f4"), ("points", "<(3,3)f4"), ("attribute", "<u2")])


def split(path):
    """The SolidWorks exporter groups the body by part. The wheels have local X axles."""
    data = np.fromfile(path, dtype=TRIANGLE, offset=84)
    if path.name == "base_link.STL":
        # Half-open face ranges in the pinned CAD export, including both deck rails.
        finish = np.full(len(data), "graphite", dtype="U10")
        finish[64364:68804] = "shell"
        finish[17666:20802] = "bumper"
        finish[25912:37056] = "grille"
        for start, stop in [
            (868, 15586),
            (15846, 16318),
            (25440, 25912),
            (37940, 45374),
            (56128, 63464),
        ]:
            finish[start:stop] = "rails"
    else:
        radii = np.linalg.norm(data["points"][:, :, 1:], axis=2)
        finish = np.where(radii.mean(axis=1) < 0.065, "hub", "tire")

    for name in np.unique(finish):
        triangles = data[finish == name]
        with (MESHES / f"{path.stem}_{name}.stl").open("wb") as out:
            out.write(b"AgileX Ranger Mini".ljust(80, b"\x00"))
            out.write(len(triangles).to_bytes(4, "little"))
            out.write(triangles.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Upstream ranger/ranger_mini/meshes directory")
    source = parser.parse_args().source
    for filename, expected in BLOBS.items():
        data = (source / filename).read_bytes()
        blob = b"blob %d\0" % len(data) + data
        if hashlib.sha1(blob, usedforsecurity=False).hexdigest() != expected:
            raise ValueError(f"Unexpected upstream mesh revision for {filename}")
    MESHES.mkdir(exist_ok=True)
    for filename in BLOBS:
        if "steering" in filename:
            shutil.copyfile(source / filename, MESHES / filename.lower())
        else:
            split(source / filename)


if __name__ == "__main__":
    main()
