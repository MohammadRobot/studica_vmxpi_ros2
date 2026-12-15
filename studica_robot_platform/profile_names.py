"""Canonical profile names and lookup for existing workspaces and robot installs."""

from pathlib import Path


_LEGACY_NAMES = {
    "class_2wd": "worldskills_amr_2wd",
    "worldskills_amr_4wd": "robot_4wd",
    "class_4wd": "robot_4wd",
    "class_mecanum": "worldskills_amr_mecanum",
    "class_omni": "worldskills_amr_omni",
    "stack_4wd": "studica_stack_4wd",
}


def canonical_profile_name(name: str) -> str:
    return _LEGACY_NAMES.get(name, name)


def _has_profile_file(directory: Path) -> bool:
    return any(
        (directory / filename).is_file()
        for filename in ("robot_profile.yaml", "robot_controllers.yaml")
    )


def resolve_profile_directory(root: Path | str, name: str) -> Path:
    root = Path(root)
    canonical_name = canonical_profile_name(name)
    requested = root / name
    if name != canonical_name and _has_profile_file(requested):
        return requested
    directory = root / canonical_name
    if directory.is_dir():
        return directory
    for legacy_name, replacement in _LEGACY_NAMES.items():
        legacy = root / legacy_name
        if replacement == canonical_name and _has_profile_file(legacy):
            return legacy
    return directory
