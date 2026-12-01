# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Read original study evidence using the current policy vocabulary."""
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import re
from tempfile import NamedTemporaryFile

# These recorded diagnostics count decisions or observations. Delaunay code
# also uses a real list named triangles, which must keep its collection name.
_COUNT_NAMES = {
    "triangles": "triangle_count",
    "candidate_gates": "candidate_gate_count",
    "candidate_paths": "best_path_update_count",
    "matched_observations": "matched_observation_count",
    "accepted_observations": "accepted_observation_count",
    "new_tracks": "new_cone_estimate_count",
    "scored_tracks": "scored_cone_estimate_count",
}
_ID_NAMES = {"capture_index": "capture_sequence", "gravity_first_capture": "first_gravity_sequence"}
# Exact names here distinguish local cone IDs from survey IDs and native VO tracking.
_CONE_FIELDS = {
    "tracks": "cone_estimates",
    "track_ids": "cone_ids",
    "track_id": "cone_id",
    "tracking_only": "estimation_only",
    "gate_track_ids": "gate_cone_ids",
    "boundary_track_id": "boundary_cone_id",
    "boundary_track_ids": "boundary_cone_ids",
    "new_track_count": "new_cone_estimate_count",
    "scored_track_count": "scored_cone_estimate_count",
    "row_track_ids": "row_cone_ids",
    "fresh_row_track_ids": "fresh_row_cone_ids",
    "nearest_track_id": "nearest_cone_id",
    "track_associations": "cone_estimate_associations",
    "track_xy": "cone_estimate_xy",
    "survey_cone_to_track_ids": "survey_cone_to_local_cone_ids",
    "track_ids_matched_to_multiple_cones": "local_cone_ids_matched_to_multiple_survey_cones",
    "selected_tracks": "selected_cone_estimates",
    "arc_selected_near_tracks": "arc_selected_near_cone_estimates",
    "track_selections": "cone_estimate_selections",
    "preceding_row_tracks": "preceding_row_cone_estimates",
    "other_currently_observed_tracks": "other_currently_observed_cone_estimates",
    "cone_tracking": "cone_estimation",
    "min_centerline_to_tracked_cone_m": "min_centerline_to_cone_estimate_m",
    "first_cross_row_gate_with_returning_track_updated_now": "first_cross_row_gate_with_returning_cone_estimate_updated_now",
    "cross_row_driving_frames_with_returning_track_updated_now": "cross_row_driving_frames_with_returning_cone_estimate_updated_now",
    "would_pass_evidence_if_only_this_track_were_fresh": "would_pass_evidence_if_only_this_cone_estimate_were_fresh",
    "unchanged_unobserved_track_updates": "unchanged_unobserved_cone_estimate_updates",
}
_ESTIMATE_LISTS = frozenset(("cone_estimates", "selected_cone_estimates", "continuation_observations",
                             "other_currently_observed_cone_estimates", "preceding_row_cone_estimates"))
_CONE_PARAMETERS = {name: name.replace("track_", "cone_estimate_") for name in (
    "track_min_x_m", "track_max_x_m", "track_max_abs_y_m", "track_max_std_m",
    "track_min_range_m", "track_max_range_m", "track_max_unseen_s",
    "track_unconfirmed_weight", "track_decay_s", "near_track_forward_m", "near_track_weight",
)}
_CONE_PARAMETERS.update({
    "confirmed_hits": "min_confirmed_observation_count",
    "track_confirm_hits": "cone_estimate_min_confirmed_observation_count",
    "cone_estimate_confirm_hits": "cone_estimate_min_confirmed_observation_count",
})
_POLICY_NAMES = {**_COUNT_NAMES, **_ID_NAMES, **_CONE_FIELDS, **_CONE_PARAMETERS}
_NATIVE_SECTIONS = {"vo", "vio", "native", "imu"}
_UNIT_SUFFIX = re.compile(r"_(m|rad|deg)_s([23]?)(?=_|$)", re.IGNORECASE)


@lru_cache(maxsize=2048)
def current_name(name, *, native=False):
    """Translate a legacy serialized field or dimensional identifier."""
    # The native motion payload shares capture IDs and units with the policy,
    # but owns its image-feature tracks and any IDs or counters for them.
    names = _ID_NAMES if native else _POLICY_NAMES
    if name in names:
        return names[name]

    def rate(match):
        division = "_PER_S" if match.group(0).isupper() else "_per_s"
        return "_" + match[1] + division + match[2]
    return _UNIT_SUFFIX.sub(rate, name) if name.isidentifier() else name


def _recorded_argument(argument):
    if not isinstance(argument, str) or not argument.startswith("--"):
        return argument
    option, separator, value = argument[2:].partition("=")
    current = current_name(option.replace("-", "_")).replace("_", "-")
    return "--" + current + separator + value


def _renamed_fields(item, names):
    """Translate estimate-specific fields only inside records owned by the cone filter."""
    if not isinstance(item, dict):
        return item
    renamed = {names.get(key, key): value for key, value in item.items()}
    if len(renamed) != len(item):
        raise ValueError("Recorded cone fields collide")
    return renamed


def _estimate_records(records):
    return [_renamed_fields(item, {"id": "cone_id", "hits": "observation_count"}) for item in records]


def recorded_object(fields, *, native=False):
    """Translate one decoded record, keeping nested values and source filenames intact."""
    result = {}
    for key, value in fields.items():
        name = key if key in _COUNT_NAMES and not isinstance(value, int) else current_name(key, native=native)
        if not native and key == "tracks" and isinstance(value, int):
            # The closed-loop planner summarizes estimates beside its detected
            # cone count. Native odometry can count image-feature tracks.
            name = "cone_estimate_count" if "detected_cones" in fields else key
        if name in result:
            raise ValueError(f"Recorded fields collide at {name!r}")
        if native:
            result[name] = value
            continue
        if key == "arguments" and isinstance(value, list):
            value = [_recorded_argument(argument) for argument in value]
        elif name in _ESTIMATE_LISTS and isinstance(value, list):
            value = _estimate_records(value)
        elif name == "support" and isinstance(value, list) and (
                "selected_ego_delta" in fields or "hypothetical_arc_from_capture" in fields):
            value = _estimate_records(value)
        elif name == "chain" and isinstance(value, list):
            value = [_renamed_fields(item, {"track": "cone_id"}) for item in value]
        result[name] = value
    return result


def recorded_tree(value, *, native=False):
    """Build a current-key view when the caller also needs the original parsed evidence."""
    if isinstance(value, dict):
        fields = {key: recorded_tree(item, native=native or key in _NATIVE_SECTIONS)
                  for key, item in value.items()}
        return recorded_object(fields, native=native)
    if isinstance(value, list):
        return [recorded_tree(item, native=native) for item in value]
    return value


def decode_record(data):
    """Read one current or archived JSON document or JSONL row."""
    return recorded_tree(json.loads(data))


def current_profile_bytes(contents):
    """Translate archived TOML to the current profile text while retaining the tuned values."""
    def replace(match):
        return match[1] + current_name(match[2].decode("ascii")).encode("ascii") + match[3]
    contents = contents.replace(b"# Isaac Sim cone-driving policy \xc2\xb7 startup parameters",
                                b"# Cone policy and adapter startup parameters")
    contents = contents.replace(b"ROBOT_SIM_POLICY_PARAMETERS", b"CONE_POLICY_PARAMETERS")
    # These three sections use "track" for the cone filter. The stereo section
    # also describes tracks, belonging to the native odometry estimator.
    contents = contents.replace(b"[tracking]", b"[cone_estimation]")

    def cone_section(match):
        section = match[0].replace(b"Track retention", b"Cone estimate retention")
        section = section.replace(b"Minimum hits for full gaze weight", b"Minimum associated observations for full gaze weight")
        return re.sub(rb"\btrack(s?)\b", rb"cone estimate\1", section)

    contents = re.sub(rb"(?ms)^\[(?:pan|boundary|cone_estimation)\].*?(?=^\[|\Z)", cone_section, contents)
    return re.sub(rb"(?m)^([ \t]*)([A-Za-z_]\w*)([ \t]*=)", replace, contents)


def replay_profile_path(source):
    """Stage an equivalent profile only when the archived spellings differ."""
    source = Path(source)
    contents = source.read_bytes()
    active = current_profile_bytes(contents)
    if active == contents:
        return source
    dest = Path(__file__).resolve().parents[1] / ".local" / "replay-profiles"
    dest.mkdir(parents=True, exist_ok=True)
    profile = dest / (hashlib.sha256(active).hexdigest() + ".toml")
    if not profile.is_file():
        with NamedTemporaryFile(dir=dest, delete=False) as temp:
            temp.write(active)
        Path(temp.name).replace(profile)
    return profile
