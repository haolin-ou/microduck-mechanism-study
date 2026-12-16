"""Keep saved imported part meshes independent of the original source file."""
from copy import deepcopy
import hashlib
from pathlib import Path

from parts import validate_parts


def package_parts(parts, preset_path):
    packaged = validate_parts(parts)
    preset_path = Path(preset_path).resolve()
    directory = preset_path.with_name(preset_path.stem + '_assets')
    for part in packaged:
        if part['kind'] != 'mesh':
            continue
        source = Path(part['mesh_file'])
        raw = source.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        destination = directory / (digest + '.stl')
        directory.mkdir(parents=True, exist_ok=True)
        if not destination.is_file() or hashlib.sha256(destination.read_bytes()).hexdigest() != digest:
            destination.write_bytes(raw)
        part['mesh_file'] = str(destination.relative_to(preset_path.parent))
    return packaged


def resolve_parts(parts, preset_path):
    if parts is None:
        return []
    if not isinstance(parts, list):
        raise ValueError('零件列表格式错误。')
    resolved = deepcopy(parts)
    for part in resolved:
        if isinstance(part, dict) and part.get('kind') == 'mesh':
            source = part.get('mesh_file')
            if isinstance(source, str) and source:
                candidate = Path(source)
                if not candidate.is_absolute():
                    candidate = Path(preset_path).resolve().parent / candidate
                part['mesh_file'] = str(candidate.resolve())
    return validate_parts(resolved)
