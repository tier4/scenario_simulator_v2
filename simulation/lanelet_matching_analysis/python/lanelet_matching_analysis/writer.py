# Copyright 2015 TIER IV, Inc. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Writer for the ``LMMATCH`` container, mirroring the C++ one in ``src/binary_format.cpp``.

Used for derived products (``diff.bin``); the primary dumps are always written by ``lm_dump``.
"""

from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np

from .reader import MAGIC, PREAMBLE_SIZE

HEADER_REGION_SIZE = 65536
SCHEMA_VERSION = 1


def build_dtype(columns: list[tuple[str, str]]) -> np.dtype:
    """
    Lay columns out with natural alignment, matching ``RecordLayout::add``.

    Keeping the two layout rules identical is what lets a Python-written diff file be read back
    by the same reader as a C++-written samples file.
    """
    names, formats, offsets = [], [], []
    offset = 0
    max_alignment = 1
    for name, code in columns:
        alignment = int(code[1:])
        offset = -(-offset // alignment) * alignment
        names.append(name)
        formats.append(f"<{code}")
        offsets.append(offset)
        offset += alignment
        max_alignment = max(max_alignment, alignment)
    itemsize = -(-offset // max_alignment) * max_alignment
    return np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": itemsize})


def write(path: Path | str, kind: str, arrays: dict[str, np.ndarray], meta: dict) -> Path:
    """Write ``arrays`` (name -> 1-D array) as a container file, columns in ``arrays`` order."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)

    lengths = {len(array) for array in arrays.values()}
    if len(lengths) > 1:
        raise ValueError(f"columns have differing lengths: {lengths}")
    count = lengths.pop() if lengths else 0

    columns = [(name, array.dtype.str.lstrip("<>|=")) for name, array in arrays.items()]
    dtype = build_dtype(columns)

    records = np.zeros(count, dtype=dtype)
    for name, array in arrays.items():
        records[name] = array

    header = {
        "schema_version": SCHEMA_VERSION,
        "kind": kind,
        "record_count": int(count),
        "record_size": int(dtype.itemsize),
        "byte_order": "little",
        # numpy reports single-byte types as "|i1" (byte order not applicable); the header always
        # stores the bare code, and the reader supplies the byte order from `byte_order`.
        "columns": [
            {
                "name": name,
                "dtype": dtype.fields[name][0].str.lstrip("<>|="),
                "offset": dtype.fields[name][1],
            }
            for name in dtype.names
        ],
        "meta": meta,
    }
    serialized = json.dumps(header).encode("utf-8")
    if len(serialized) > HEADER_REGION_SIZE:
        raise ValueError("JSON header exceeds the fixed header region")

    with path.open("wb") as stream:
        stream.write(MAGIC)
        stream.write(struct.pack("<Q", HEADER_REGION_SIZE))
        stream.write(serialized)
        stream.write(b"\x00" * (HEADER_REGION_SIZE - len(serialized)))
        stream.write(records.tobytes())

    assert path.stat().st_size == PREAMBLE_SIZE + HEADER_REGION_SIZE + count * dtype.itemsize
    return path
