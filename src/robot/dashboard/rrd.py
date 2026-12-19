"""Adapt Rerun 0.44's local gRPC-Web messages to incremental web viewer RRD.

ReadMessagesResponse contains a LogMsg oneof. Its field numbers are the RRF2
record types and its payloads already have the right encoding. Keep the SDK's
original bytes, row IDs and timestamps. Only inspect Arrow to index updates.
"""

import struct
from collections.abc import Iterator
from dataclasses import dataclass
from http.client import HTTPConnection

import pyarrow as pa

HEADER = b"RRF2\x00\x2c\x00\x00\x01\x02\x00\x00"
READ = "/rerun.sdk_comms.v1alpha1.MessageProxyService/ReadMessages"
STORE, ARROW, ACTIVATE = 1, 2, 3
BLUEPRINT = 2


def varint(data: bytes, offset: int) -> tuple[int, int]:
    value = 0
    for shift in range(0, 70, 7):
        byte = data[offset]
        offset += 1
        value |= (byte & 127) << shift
        if byte < 128:
            return value, offset
    raise ValueError("invalid protobuf varint")


def fields(data: bytes) -> dict:
    """The outer Rerun protobufs use varints and length-delimited fields."""
    result: dict = {}
    offset = 0
    while offset < len(data):
        tag, offset = varint(data, offset)
        value, offset = varint(data, offset)
        if tag & 7 == 2:
            result[tag >> 3] = data[offset : offset + value]
            offset += value
        elif tag & 7 == 0:
            result[tag >> 3] = value
        else:
            raise ValueError("unexpected Rerun wire type")
    return result


@dataclass(frozen=True)
class Record:
    kind: int
    store: bytes
    blueprint: bool
    wire: bytes
    path: str = ""
    static: pa.Table | None = None
    chart: bool = False


def decode(response: bytes) -> Record:
    ((kind, payload),) = fields(fields(response)[1]).items()
    msg = fields(payload)
    store = fields(msg[2])[2] if kind == STORE else msg[1]
    blueprint = fields(store)[1] == BLUEPRINT
    wire = struct.pack("<QQ", kind, len(payload)) + payload
    if blueprint or kind != ARROW:
        return Record(kind, store, blueprint, wire)
    data = msg[5]
    if msg[2] == 2:
        data = pa.decompress(data, decompressed_size=msg[3], codec="lz4_raw")
    reader = pa.ipc.open_stream(data)
    path = reader.schema.metadata[b"rerun:entity_path"].decode()
    names = reader.schema.names
    static = None
    if "log_time" not in names:
        static = reader.read_all().drop_columns(["rerun.controls.RowId"])
    return Record(kind, store, False, wire, path, static, "Scalars:scalars" in names)


def records(connection: HTTPConnection) -> Iterator[Record]:
    connection.request(
        "POST", READ, bytes(5), {"Content-Type": "application/grpc-web+proto"}
    )
    with connection.getresponse() as response:
        if response.status != 200:
            raise OSError(f"Rerun read failed with HTTP {response.status}")
        while header := response.read(5):
            if len(header) != 5:
                raise OSError("truncated gRPC header")
            flags, size = struct.unpack(">BI", header)
            if flags:
                return  # trailers
            yield decode(response.read(size))
