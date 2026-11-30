"""Compare prescribed rear-axle routes on original and missing-cone layouts."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]/"autonomy"))
from variable_s import course_archive, DESIGN_COURSES
from stress_series.geometry_check import cone_distances, curve_geometry


def check():
    geometry = {}
    courses = {}
    for name in DESIGN_COURSES:
        kind, level = name.rsplit("-", 1)
        survey = course_archive(name, "missing")
        authored = course_archive(name)["placements"][level]["cones"]
        retained = survey["placements"][level]["cones"]
        routes = {}
        for route, path in survey["geometry"]["paths"].items():
            key = kind, route
            if key not in geometry:
                geometry[key] = curve_geometry(path)
            rear, directions, station, sweep, _ = geometry[key]
            margins = {}
            for layout, cones in [("authored", authored), ("missing", retained)]:
                tree = cKDTree([c["xy"] for c in cones])
                distances, nearest = cone_distances(rear, directions, tree)
                bound = np.min(np.minimum(distances[1:], distances[:-1]) - sweep)
                i = int(np.argmin(distances))
                margins[layout] = dict(swept_flange_margin_lower_bound_m=float(bound),
                                       min_sampled_m=float(distances[i]),
                                       at_route_station_m=float(station[i]),
                                       closest_cone=cones[nearest[i]]["row"])
            if (margins["missing"]["swept_flange_margin_lower_bound_m"] + 1e-9 <
                    margins["authored"]["swept_flange_margin_lower_bound_m"]):
                raise ValueError(f"Removing cones reduced the clearance of {name} ({route})")
            routes[route] = margins
        courses[name] = routes
    manifest = HERE/"missing_cones/manifest.json"
    method = ("Minimum signed clearance from the swept body along each prescribed cubic-spline "
              "rear-axle route to retained cone flanges. Negative sampled clearance denotes geometric "
              "contact on this prescribed route. Uses stress_series/geometry_check.py with up to 8 mm "
              "station increments and a between-sample bound. Alternative routes and actual controller "
              "trajectories can differ.")
    return dict(method=method, source_manifest_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),
                courses=courses)


if __name__ == "__main__":
    (HERE/"missing_cones/reference-clearances.json").write_text(json.dumps(check(), indent=2)+"\n")
