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
The container contract: what the writer emits, the reader must recover exactly.

    python3 -m pytest test/test_binary_roundtrip.py

The C++ writer and the Python writer lay records out by the same alignment rule, and the Python
reader is the only reader either of them has. If these two ever drift apart, every dump written
by one revision becomes unreadable by the next - which is the one failure this whole design
exists to prevent.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from lanelet_matching_analysis import reader, writer  # noqa: E402


def test_alignment_matches_the_cpp_rule():
    # Same rule as RecordLayout::add: each column starts at a multiple of its own size, and the
    # record is padded up to the widest member.
    dtype = writer.build_dtype([("a", "u1"), ("b", "f8"), ("c", "u2"), ("d", "i4")])
    assert dtype.fields["a"][1] == 0
    assert dtype.fields["b"][1] == 8, "an 8-byte column must not start at offset 1"
    assert dtype.fields["c"][1] == 16
    assert dtype.fields["d"][1] == 20
    assert dtype.itemsize == 24, "record size must be padded to the widest member"


@pytest.mark.parametrize("count", [0, 1, 1000])
def test_write_then_read_recovers_every_value(tmp_path, count):
    rng = np.random.default_rng(20260810)
    arrays = {
        "sample_id": np.arange(count, dtype=np.uint64),
        "x": rng.uniform(-1e5, 1e5, count).astype(np.float64),
        "status": rng.integers(0, 7, count).astype(np.uint8),
        "graph_hops": rng.integers(-1, 4, count).astype(np.int8),
        "d_norm": rng.uniform(0, 10, count).astype(np.float32),
        "lanelet_id": rng.integers(1, 4_000_000, count).astype(np.int64),
    }
    meta = {"tool": "test", "grid_config_sha256": "deadbeef"}

    path = writer.write(tmp_path / "sample.bin", "samples", arrays, meta)
    dump = reader.read(path)

    assert dump.header["kind"] == "samples"
    assert len(dump) == count
    assert dump.meta["grid_config_sha256"] == "deadbeef"
    assert dump.has(*arrays)
    assert not dump.has("no_such_column")
    for name, expected in arrays.items():
        np.testing.assert_array_equal(np.asarray(dump.records[name]), expected)


def test_single_byte_columns_survive_the_header(tmp_path):
    # numpy spells single-byte dtypes "|i1"; if that byte-order marker leaks into the header the
    # reader builds "<|i1" and the file becomes unreadable.
    path = writer.write(
        tmp_path / "bytes.bin", "diff",
        {"a": np.array([-1, 0, 3], dtype=np.int8), "b": np.array([1, 2, 3], dtype=np.uint8)},
        {},
    )
    for column in reader.read(path).header["columns"]:
        assert column["dtype"] in ("i1", "u1"), column

    dump = reader.read(path)
    np.testing.assert_array_equal(np.asarray(dump.records["a"]), [-1, 0, 3])


def test_rejects_a_foreign_file(tmp_path):
    alien = tmp_path / "alien.bin"
    alien.write_bytes(b"not an LMMATCH file at all, not even close")
    with pytest.raises(ValueError, match="not an LMMATCH file"):
        reader.read(alien)


def test_read_dump_stitches_and_reorders_shards(tmp_path):
    # lm_dump --shard i/N writes interleaved subsets; read_dump must reconstruct exactly the
    # order a single-process run would have produced.
    total, shard_count = 50, 4
    meta = {"grid_config_sha256": "g", "run_config_sha256": "r", "map_file_sha256": "m"}
    for shard in range(shard_count):
        ids = np.arange(shard, total, shard_count, dtype=np.uint64)
        writer.write(
            tmp_path / f"samples.part-{shard}.bin", "samples",
            {"sample_id": ids, "x": ids.astype(np.float64) * 2.0}, meta,
        )

    dump = reader.read_dump(tmp_path)
    assert len(dump) == total
    np.testing.assert_array_equal(np.asarray(dump.records["sample_id"]), np.arange(total))
    np.testing.assert_array_equal(
        np.asarray(dump.records["x"]), np.arange(total, dtype=np.float64) * 2.0
    )


def test_read_dump_refuses_mismatched_shards(tmp_path):
    writer.write(tmp_path / "samples.part-0.bin", "samples",
                 {"sample_id": np.array([0], dtype=np.uint64)}, {"grid_config_sha256": "a"})
    writer.write(tmp_path / "samples.part-1.bin", "samples",
                 {"sample_id": np.array([1], dtype=np.uint64)}, {"grid_config_sha256": "b"})
    with pytest.raises(ValueError, match="not parts of the same run"):
        reader.read_dump(tmp_path)
