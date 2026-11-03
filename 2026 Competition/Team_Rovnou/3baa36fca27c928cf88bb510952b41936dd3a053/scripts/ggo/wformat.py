"""LoRR .w guidance-field artifact writer (GGO-G1, docs/GGO_G1_IMPL.md).

Byte-exact mirror of src/dp_fork/static_guidance.h save_artifact/encode_body:
  magic[8]="LORRW001" | u32 rows | u32 cols | u32 cells | u32 bucket
  | u32 endian=0x01020304 | u32 flags=0 | u8 int4width=16
  | body (cell-major int32x4, little-endian)
  | u64 fnv1a64(body)   # NON-STANDARD offset (see FNV_OFFSET)
Direction order per default_planner/utils.cpp get_d: 0=E 1=S 2=W 3=N.
A malformed .w makes the C++ loader emit [GUIDE_BAKE] load=fail -> incumbent.
"""
import struct

MAGIC = b"LORRW001"
ENDIAN_MARKER = 0x01020304
FLAGS = 0
INT4_WIDTH = 16
FNV_OFFSET = 1469598103934665603  # 0x14650fb0739d0383 (NON-standard; std=0xcbf29ce484222325)
FNV_PRIME = 1099511628211
_U64 = (1 << 64) - 1
_I32MIN, _I32MAX = -(1 << 31), (1 << 31) - 1


def fnv1a64(body: bytes) -> int:
    h = FNV_OFFSET
    for b in body:
        h ^= b
        h = (h * FNV_PRIME) & _U64
    return h


def _clamp_i32(v: int) -> int:
    return _I32MIN if v < _I32MIN else _I32MAX if v > _I32MAX else int(v)


def encode_body(field) -> bytes:
    """field: list of cells, each a 4-tuple/list (d0..d3). -> little-endian int32x4."""
    out = bytearray()
    for cell in field:
        for d in range(4):
            out += struct.pack("<i", _clamp_i32(cell[d]))
    return bytes(out)


def save_artifact(path, rows: int, cols: int, cells: int, field, bucket: int = 0) -> None:
    if len(field) != cells:
        raise ValueError(f"field size {len(field)} != cells {cells}")
    body = encode_body(field)
    out = bytearray()
    out += MAGIC
    out += struct.pack("<IIII", rows, cols, cells, bucket)
    out += struct.pack("<II", ENDIAN_MARKER, FLAGS)
    out += struct.pack("<B", INT4_WIDTH)
    out += body
    out += struct.pack("<Q", fnv1a64(body))
    with open(path, "wb") as f:
        f.write(out)


def total_size(cells: int) -> int:
    return 41 + 16 * cells  # header 33 + body 16*cells + checksum 8


def read_artifact(path):
    """Read a .w -> (rows, cols, cells, bucket, field[list of [d0,d1,d2,d3]]).
    Raises on magic/size/checksum mismatch (same rejections as the C++ loader)."""
    with open(path, "rb") as f:
        raw = f.read()
    if raw[:8] != MAGIC:
        raise ValueError("bad magic")
    rows, cols, cells, bucket = struct.unpack_from("<IIII", raw, 8)
    endian, flags = struct.unpack_from("<II", raw, 24)
    if endian != ENDIAN_MARKER:
        raise ValueError("bad endian marker")
    width = raw[32]
    if width != INT4_WIDTH:
        raise ValueError("bad int4 width")
    body_off = 33
    body_len = 16 * cells
    body = raw[body_off:body_off + body_len]
    if len(body) != body_len:
        raise ValueError("truncated body")
    chk = struct.unpack_from("<Q", raw, body_off + body_len)[0]
    if chk != fnv1a64(body):
        raise ValueError("checksum mismatch")
    field = []
    for c in range(cells):
        field.append(list(struct.unpack_from("<iiii", body, c * 16)))
    return rows, cols, cells, bucket, field
