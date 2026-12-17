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
Reader for the ``LMMATCH`` self-describing record container.

The file carries its own column layout, so this module never needs to know which columns a
particular dump happens to contain. That is the entire point: a dump written by one revision of
scenario_simulator_v2 is read by tooling living beside a different one, and neither has to agree
on a struct definition ahead of time.

Depends on numpy only.
"""

from __future__ import annotations

import json
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np

MAGIC = b"LMMATCH\x01"
PREAMBLE_SIZE = 16


@dataclass(frozen=True)
class Dump:
    """A parsed samples/diff file: its JSON header plus a zero-copy view of the records."""

    path: Path
    header: dict
    records: np.ndarray

    @property
    def meta(self) -> dict:
        return self.header.get("meta", {})

    @property
    def kind(self) -> str:
        return self.header.get("kind", "")

    @property
    def columns(self) -> list[str]:
        return [column["name"] for column in self.header["columns"]]

    def has(self, *names: str) -> bool:
        """Return True when every named column is present; use it instead of assuming a schema."""
        available = set(self.columns)
        return all(name in available for name in names)

    def __len__(self) -> int:
        return int(self.records.shape[0])


def _read_header(path: Path) -> tuple[dict, int]:
    """Return the JSON header and the byte offset the records start at."""
    with path.open("rb") as stream:
        preamble = stream.read(PREAMBLE_SIZE)
        if len(preamble) < PREAMBLE_SIZE or preamble[:8] != MAGIC:
            raise ValueError(f"{path} is not an LMMATCH file")
        (header_len,) = struct.unpack("<Q", preamble[8:16])
        raw = stream.read(header_len)
    # The header region is a fixed size so the record count can be patched in on close; the
    # unused tail is zero padding.
    return json.loads(raw.rstrip(b"\x00").decode("utf-8")), PREAMBLE_SIZE + header_len


def read_header(path: Path | str) -> dict:
    """Read just the JSON header. Cheap enough to call on every shard before a full load."""
    return _read_header(Path(path))[0]


def _dtype_of(header: dict) -> np.dtype:
    if header.get("byte_order", "little") != "little":
        raise ValueError("only little-endian files are supported")
    columns = header["columns"]
    return np.dtype(
        {
            "names": [column["name"] for column in columns],
            "formats": [f"<{column['dtype']}" for column in columns],
            "offsets": [column["offset"] for column in columns],
            "itemsize": header["record_size"],
        }
    )


def read(path: Path | str, mmap: bool = True) -> Dump:
    """Read one file. ``mmap`` keeps a 200 MB dump off the heap; pass False to force a copy."""
    path = Path(path)
    header, offset = _read_header(path)
    dtype = _dtype_of(header)
    count = int(header["record_count"])

    if count == 0:
        records = np.zeros(0, dtype=dtype)
    elif mmap:
        records = np.memmap(path, dtype=dtype, mode="r", offset=offset, shape=(count,))
    else:
        with path.open("rb") as stream:
            stream.seek(offset)
            records = np.frombuffer(stream.read(count * dtype.itemsize), dtype=dtype)

    return Dump(path=path, header=header, records=records)


def read_dump(target: Path | str) -> Dump:
    """
    Read a dump given a single file, or the directory ``lm_dump`` or ``compare`` wrote it to.

    Shards are stitched back together and re-sorted by ``sample_id``, which restores the exact
    order a single-process run would have produced. Sharding is therefore invisible downstream:
    ``lm_dump --shard i/N`` for all i and ``lm_dump`` alone yield the same records here.
    """
    target = Path(target)

    if target.is_file():
        return read(target)

    if not target.is_dir():
        raise FileNotFoundError(target)

    for name in ("samples.bin", "diff.bin"):
        if (target / name).exists():
            return read(target / name)

    shards = sorted(target.glob("samples.part-*.bin"))
    if not shards:
        raise FileNotFoundError(f"no samples.bin, samples.part-*.bin or diff.bin under {target}")

    dumps = [read(shard) for shard in shards]

    reference = dumps[0].header
    for dump in dumps[1:]:
        for key in ("grid_config_sha256", "run_config_sha256", "map_file_sha256"):
            if dump.meta.get(key) != reference["meta"].get(key):
                raise ValueError(
                    f"shard {dump.path.name} disagrees with {shards[0].name} on {key}; "
                    "they are not parts of the same run"
                )
        if dump.header["record_size"] != reference["record_size"]:
            raise ValueError(f"shard {dump.path.name} has a different record layout")

    records = np.concatenate([np.asarray(dump.records) for dump in dumps])
    records = records[np.argsort(records["sample_id"], kind="stable")]

    header = dict(reference)
    header["record_count"] = int(records.shape[0])
    meta = dict(header.get("meta", {}))
    meta["shard"] = {"index": 0, "count": 1, "merged_from": [shard.name for shard in shards]}
    header["meta"] = meta

    return Dump(path=target, header=header, records=records)


def load_map_json(path: Path | str) -> dict:
    """Load the ``map.json`` sidecar produced by ``lm_map_export``, keyed by lanelet id."""
    path = Path(path)
    if path.is_dir():
        path = path / "map.json"
    with path.open("r", encoding="utf-8") as stream:
        document = json.load(stream)
    document["by_id"] = {int(lanelet["id"]): lanelet for lanelet in document["lanelets"]}
    return document
