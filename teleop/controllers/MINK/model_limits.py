"""Read native joint limits from the installed official T1 SDK URDF."""
import hashlib
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def load_urdf_limits(joint_names, path=None):
    if path is None:
        # Locate package data without importing/constructing the SDK client.
        spec = importlib.util.find_spec("astribot_sdk")
        if spec is None or not spec.submodule_search_locations:
            raise FileNotFoundError("official astribot_sdk package is required for URDF limits")
        path = (Path(next(iter(spec.submodule_search_locations))) / "robot_config" /
                "astribot_t1_v3/model/urdf/astribot_whole_body.urdf")
    path = Path(path).resolve()
    content = path.read_bytes()
    tree = ET.fromstring(content)
    result = {}
    for name in joint_names:
        joint = tree.find(f"joint[@name='{name}']")
        if joint is None or joint.get("type") not in ("revolute", "prismatic", "continuous"):
            raise ValueError(f"missing/unsupported controlled joint in URDF: {name}")
        limit = joint.find("limit")
        values = {}
        if joint.get("type") != "continuous":
            if limit is None or not {"lower", "upper"}.issubset(limit.attrib):
                raise ValueError(f"missing URDF position limits: {name}")
            values.update(lower=float(limit.get("lower")), upper=float(limit.get("upper")))
            if values["lower"] > values["upper"]:
                raise ValueError(f"invalid URDF position range: {name}")
        if limit is not None and "velocity" in limit.attrib:
            values["velocity"] = float(limit.get("velocity"))
            if values["velocity"] <= 0:
                raise ValueError(f"invalid URDF velocity limit: {name}")
        if not all(np.isfinite(value) for value in values.values()):
            raise ValueError(f"nonfinite URDF limit: {name}")
        result[name] = values
    return result, {"source": str(path), "sha256": hashlib.sha256(content).hexdigest(),
                    "joints": result, "planar_base_limits": None}
