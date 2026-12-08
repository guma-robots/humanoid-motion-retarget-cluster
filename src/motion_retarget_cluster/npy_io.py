"""Pure-Python stdlib NumPy .npy (v1.0/v2.0) and .npz archive reader/writer.

Enables zero-dependency export and inspection of unitree_rl_mjlab / MuJoCo compatible
.npz humanoid motion clips while remaining 100% natively readable by numpy.load().
"""

from __future__ import annotations

import ast
import io
import math
import os
import struct
import tempfile
import zipfile
from pathlib import Path
from typing import Any, Dict, List, Mapping, Sequence, Tuple, Union

NPY_MAGIC = b"\x93NUMPY"
MAX_NPZ_FILE_BYTES = 32 * 1024 * 1024
MAX_NPZ_ENTRIES = 64
MAX_ENTRY_UNCOMPRESSED_BYTES = 32 * 1024 * 1024
MAX_TOTAL_UNCOMPRESSED_BYTES = 64 * 1024 * 1024
MAX_NPY_HEADER_BYTES = 4096
MAX_NPY_RANK = 4
MAX_NPY_CONTAINERS = 1_000_000

_DTYPE_TO_STRUCT: Dict[str, Tuple[str, int]] = {
    "<f4": ("<f", 4),
    "=f4": ("<f", 4),
    "f4": ("<f", 4),
    "<f8": ("<d", 8),
    "=f8": ("<d", 8),
    "f8": ("<d", 8),
    "<i4": ("<i", 4),
    "=i4": ("<i", 4),
    "i4": ("<i", 4),
    "<i8": ("<q", 8),
    "=i8": ("<q", 8),
    "i8": ("<q", 8),
    "|u1": ("<B", 1),
    "u1": ("<B", 1),
}

_INT_LIMITS: Dict[str, Tuple[int, int]] = {
    "<i": (-(2**31), 2**31 - 1),
    "<q": (-(2**63), 2**63 - 1),
    "<B": (0, 255),
}


def _flatten_and_shape(data: Any, is_int: bool = False) -> Tuple[Tuple[int, ...], List[Union[int, float]]]:
    if isinstance(data, bool):
        raise ValueError(f"Boolean values are not valid numeric array elements: {data!r}")
    if isinstance(data, int):
        return (), [int(data) if is_int else float(data)]
    if isinstance(data, float):
        if not math.isfinite(data):
            raise ValueError(f"Array contains non-finite value: {data!r}")
        if is_int:
            raise ValueError(f"Integer dtype cannot accept float element: {data!r}")
        return (), [data]
    if not isinstance(data, (list, tuple)):
        raise ValueError(f"Unsupported array data type: {type(data).__name__}")
    if len(data) == 0:
        return (0,), []
    first = data[0]
    if isinstance(first, (list, tuple)):
        sub_shape: Tuple[int, ...] | None = None
        flat: List[Union[int, float]] = []
        for row in data:
            sh, vals = _flatten_and_shape(row, is_int=is_int)
            if sub_shape is None:
                sub_shape = sh
            elif sh != sub_shape:
                raise ValueError(f"Ragged array rows: expected shape {sub_shape}, got {sh}")
            flat.extend(vals)
        return (len(data),) + (sub_shape or ()), flat
    flat = []
    for v in data:
        if isinstance(v, bool):
            raise ValueError(f"Array contains boolean value: {v!r}")
        if is_int:
            if not isinstance(v, int):
                raise ValueError(f"Integer dtype requires exact int elements, got {type(v).__name__}: {v!r}")
            flat.append(v)
        else:
            if not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                raise ValueError(f"Array contains non-finite value: {v!r}")
            flat.append(float(v))
    return (len(data),), flat


def _unflatten(flat: Sequence[Union[float, int]], shape: Tuple[int, ...]) -> Any:
    if len(shape) == 0:
        return flat[0]
    if len(shape) == 1:
        return list(flat)
    stride = 1
    for dim in shape[1:]:
        stride *= dim
    return [_unflatten(flat[i * stride : (i + 1) * stride], shape[1:]) for i in range(shape[0])]


def encode_npy(data: Any, dtype: str = "<f4") -> bytes:
    """Encode a scalar or nested Python list into a spec-compliant NumPy .npy v1.0 byte stream."""
    if dtype not in _DTYPE_TO_STRUCT:
        raise ValueError(f"Unsupported dtype {dtype!r}; supported: {sorted(_DTYPE_TO_STRUCT)}")
    fmt_char, _ = _DTYPE_TO_STRUCT[dtype]
    is_int = fmt_char in _INT_LIMITS
    shape, flat = _flatten_and_shape(data, is_int=is_int)
    if len(shape) > MAX_NPY_RANK:
        raise ValueError(f"Array rank {len(shape)} exceeds max supported rank {MAX_NPY_RANK}.")

    header_dict = f"{{'descr': '{dtype}', 'fortran_order': False, 'shape': {shape!r}, }}"
    header_bytes = header_dict.encode("latin1")
    preamble = 10 + len(header_bytes) + 1
    pad = (64 - (preamble % 64)) % 64
    padded_header = header_bytes + (b" " * pad) + b"\n"
    if len(padded_header) > MAX_NPY_HEADER_BYTES:
        raise ValueError(f"NPY header exceeds {MAX_NPY_HEADER_BYTES} bytes.")

    count = len(flat)
    if is_int:
        lo, hi = _INT_LIMITS[fmt_char]
        int_vals = []
        for v in flat:
            iv = int(v)
            if iv < lo or iv > hi:
                raise ValueError(f"Integer value {iv} out of range for dtype {dtype} [{lo}, {hi}].")
            int_vals.append(iv)
        packed = struct.pack(f"{fmt_char[0]}{count}{fmt_char[1]}", *int_vals)
    else:
        packed = struct.pack(f"{fmt_char[0]}{count}{fmt_char[1]}", *flat)
    return NPY_MAGIC + b"\x01\x00" + struct.pack("<H", len(padded_header)) + padded_header + packed


def decode_npy(raw: bytes) -> Tuple[Tuple[int, ...], str, Any]:
    """Decode a NumPy .npy v1.0/v2.0 byte stream into (shape, dtype, nested Python list/scalar)."""
    if len(raw) < 10 or not raw.startswith(NPY_MAGIC):
        raise ValueError("Not a valid .npy binary stream (missing NUMPY magic).")
    major, minor = raw[6], raw[7]
    if major == 1:
        header_len = struct.unpack("<H", raw[8:10])[0]
        offset = 10
    elif major == 2:
        if len(raw) < 12:
            raise ValueError("Truncated .npy v2.0 header.")
        header_len = struct.unpack("<I", raw[8:12])[0]
        offset = 12
    else:
        raise ValueError(f"Unsupported .npy format version {major}.{minor}")

    if header_len > MAX_NPY_HEADER_BYTES:
        raise ValueError(f".npy header exceeds safety limit ({header_len} > {MAX_NPY_HEADER_BYTES} bytes).")
    if offset + header_len > len(raw):
        raise ValueError("Truncated .npy header payload.")
    header_str = raw[offset : offset + header_len].decode("latin1").strip()
    meta = ast.literal_eval(header_str)
    if not isinstance(meta, dict):
        raise ValueError("Malformed .npy header dictionary.")
    dtype = str(meta.get("descr", ""))
    if meta.get("fortran_order") is True:
        raise ValueError("Fortran-order .npy arrays are not supported.")
    raw_shape = meta.get("shape", ())
    if not isinstance(raw_shape, tuple) or len(raw_shape) > MAX_NPY_RANK:
        raise ValueError(f"Invalid or excessive .npy shape rank: {raw_shape!r}")
    shape = tuple(int(d) for d in raw_shape)
    if any(isinstance(d, bool) or d < 0 for d in raw_shape):
        raise ValueError(f"Invalid dimension in .npy shape: {shape}")

    if dtype not in _DTYPE_TO_STRUCT:
        raise ValueError(f"Unsupported .npy dtype {dtype!r}")
    fmt_char, itemsize = _DTYPE_TO_STRUCT[dtype]

    # Bound BOTH numeric elements AND container list allocations (prevents zero-sized dim DoS like (1000000, 0))
    containers = 1
    for dim in shape[:-1]:
        containers *= dim
        if containers > MAX_NPY_CONTAINERS:
            raise ValueError(f".npy container count exceeds safety bound ({MAX_NPY_CONTAINERS}).")

    total_elems = 1
    for d in shape:
        total_elems *= d
        if total_elems > 8_000_000:
            raise ValueError(f".npy element count exceeds safety bound: {total_elems}")

    payload = raw[offset + header_len :]
    expected_bytes = total_elems * itemsize
    if len(payload) < expected_bytes:
        raise ValueError(f"Truncated .npy data: expected {expected_bytes} bytes, got {len(payload)}")

    vals = struct.unpack(f"{fmt_char[0]}{total_elems}{fmt_char[1]}", payload[:expected_bytes]) if total_elems > 0 else ()
    if fmt_char in ("<f", "<d"):
        for v in vals:
            if not math.isfinite(v):
                raise ValueError("Decoded .npy array contains non-finite NaN/Inf values.")
    return shape, dtype, _unflatten(vals, shape)


def save_npz(path: Union[str, Path], arrays: Mapping[str, Tuple[Any, str]]) -> Dict[str, Any]:
    """Write a standard compressed .npz archive atomically using a unique temporary file."""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(dir=str(out_path.parent), prefix=".npz_tmp_", suffix=".npz")
    os.close(fd)
    tmp_path = Path(tmp_name)
    shapes: Dict[str, List[int]] = {}
    try:
        with zipfile.ZipFile(tmp_path, mode="w", compression=zipfile.ZIP_DEFLATED) as zf:
            for key, (data, dtype) in arrays.items():
                if not key or "/" in key or "\\" in key or ".." in key:
                    raise ValueError(f"Invalid .npz array key: {key!r}")
                encoded = encode_npy(data, dtype=dtype)
                sh, _ = _flatten_and_shape(data, is_int=(_DTYPE_TO_STRUCT[dtype][0] in _INT_LIMITS))
                shapes[key] = list(sh)
                zf.writestr(f"{key}.npy", encoded)
        tmp_path.replace(out_path)
    except BaseException:
        tmp_path.unlink(missing_ok=True)
        raise
    return {"output_npz": str(out_path), "bytes": out_path.stat().st_size, "arrays": shapes}


def load_npz(path: Union[str, Path]) -> Dict[str, Any]:
    """Load a standard .npz archive with aggregate zip-bomb, duplicate-entry & bounded read protections."""
    in_path = Path(path)
    if not in_path.is_file():
        raise FileNotFoundError(f"NPZ file not found: {in_path}")
    if in_path.stat().st_size > MAX_NPZ_FILE_BYTES:
        raise ValueError(f"NPZ file exceeds {MAX_NPZ_FILE_BYTES} byte safety cap.")

    result: Dict[str, Any] = {}
    seen_names: set[str] = set()
    total_read = 0
    with zipfile.ZipFile(in_path, mode="r") as zf:
        infos = zf.infolist()
        if len(infos) > MAX_NPZ_ENTRIES:
            raise ValueError(f"NPZ archive has too many entries ({len(infos)} > {MAX_NPZ_ENTRIES}).")
        for info in infos:
            if info.filename in seen_names:
                raise ValueError(f"Duplicate entry in NPZ archive: {info.filename!r}")
            seen_names.add(info.filename)
            if not info.filename.endswith(".npy"):
                continue
            if "/" in info.filename or "\\" in info.filename or ".." in info.filename:
                raise ValueError(f"Unsafe entry name in NPZ archive: {info.filename!r}")
            if info.file_size > MAX_ENTRY_UNCOMPRESSED_BYTES:
                raise ValueError(f"NPZ entry {info.filename!r} exceeds uncompressed safety cap.")
            if total_read + info.file_size > MAX_TOTAL_UNCOMPRESSED_BYTES:
                raise ValueError("Aggregate NPZ uncompressed size exceeds safety budget.")
            with zf.open(info, mode="r") as fp:
                remaining = min(MAX_ENTRY_UNCOMPRESSED_BYTES, MAX_TOTAL_UNCOMPRESSED_BYTES - total_read)
                raw = fp.read(remaining + 1)
            if len(raw) > remaining:
                raise ValueError(f"NPZ entry {info.filename!r} exceeded aggregate safety budget on read.")
            total_read += len(raw)
            key = info.filename[:-4]
            _, _, arr = decode_npy(raw)
            result[key] = arr
    if not result:
        raise ValueError(f"NPZ archive contains no .npy arrays: {in_path}")
    return result
