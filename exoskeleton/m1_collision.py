"""Opt-in primitive M1 envelopes and the prohibited pair list."""

from itertools import combinations
import xml.etree.ElementTree as ET
import mujoco


def add_envelopes(root):
    """Enable explicit prohibited pairs while retaining normal foot-floor contacts."""
    legs = []
    for leg in range(1, 7):
        upper = root.find(f".//body[@name='leg{leg}']/geom")
        lower = root.find(f".//body[@name='lower{leg}']/geom")
        upper.set("name", f"upper_link{leg}")
        lower.set("name", f"lower_link{leg}")
        legs.append((upper.get("name"), lower.get("name"), f"foot{leg}"))

    pairs = root.find("contact")
    if pairs is None:
        pairs = ET.SubElement(root, "contact")
    for first, second in combinations(legs, 2):
        for a in first:
            for b in second:
                ET.SubElement(pairs, "pair", geom1=a, geom2=b)
    payload = root.find(".//geom[@name='payload']")
    for upper, lower, foot in legs:
        for a, b in [("floor", upper), ("floor", lower), ("chassis", lower), ("chassis", foot)]:
            ET.SubElement(pairs, "pair", geom1=a, geom2=b)
        if payload is not None:
            for geom in (upper, lower, foot):
                ET.SubElement(pairs, "pair", geom1="payload", geom2=geom)


def prohibited_clearance(model, data):
    """Return smallest sampled signed clearance among explicit prohibited pairs."""
    # The existing primitives are convex. MuJoCo returns the cutoff if farther away.
    return min((float(mujoco.mj_geomDistance(model, data, first, second, 0.1, None))
                for first, second in zip(model.pair_geom1, model.pair_geom2)), default=None)
