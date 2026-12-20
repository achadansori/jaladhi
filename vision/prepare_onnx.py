#!/usr/bin/env python3
"""Cuts the last block (decoding of the boxes) out of the ONNX file from Colab, because OpenCV 4.6
of Ubuntu 24.04 cannot read it.

What is left ends in the raw outputs of YOLOv8n, boxes and classes on three grids;
jaladhi_control/vision.py decodes them. The weights are not touched. No packages needed: an ONNX
file is a protobuf message, and only the lists of nodes and outputs change.

Reads vision/model/jaladhi_yolov8n.onnx and writes the file with the same name in
ros2_ws/src/jaladhi_control/config.
"""

import pathlib
import re

HERE = pathlib.Path(__file__).resolve().parent
HEIGHT, WIDTH = 384, 640  # as exported in the notebook


def varint(b, i):
    r = s = 0
    while True:
        c = b[i]
        i, r, s = i + 1, r | (c & 127) << s, s + 7
        if c < 128:
            return r, i


def number(v):
    out = bytearray()
    while v > 127:
        out.append(v & 127 | 128)
        v >>= 7
    out.append(v)
    return bytes(out)


def fields(b):
    """Yields field number, wire type, value and the bytes of the whole field."""
    i = 0
    while i < len(b):
        start = i
        k, i = varint(b, i)
        if k & 7 == 0:
            v, i = varint(b, i)
        elif k & 7 == 2:
            n, i = varint(b, i)
            v, i = b[i:i + n], i + n
        else:
            n = {5: 4, 1: 8}[k & 7]
            v, i = b[i:i + n], i + n
        yield k >> 3, k & 7, v, b[start:i]


def block(field, body):
    return number(field << 3 | 2) + number(len(body)) + body


def node(b):
    q = dict(inputs=[], outputs=[], name="", kind="")
    for f, _, v, _ in fields(b):
        if f in (1, 2, 3, 4):
            v = bytes(v).decode()
            if f == 1:
                q["inputs"].append(v)
            elif f == 2:
                q["outputs"].append(v)
            else:
                q["name" if f == 3 else "kind"] = v
    return q


def output(name, shape):
    """ValueInfoProto of a float tensor."""
    dims = b"".join(block(1, number(1 << 3) + number(n)) for n in shape)
    return block(
        12,
        block(1, name.encode()) + block(2, block(1, number(1 << 3) + number(1) + block(2, dims))),
    )


def cut(source, target):
    model = source.read_bytes()
    graph = next(v for f, _, v, _ in fields(model) if f == 7)
    nodes = [(node(v), raw) for f, _, v, raw in fields(graph) if f == 1]
    # the last convolutions, whose results go into a Reshape: 64 numbers for the box and 3 for the
    # classes in every cell
    made = {o: q for q, _ in nodes for o in q["outputs"]}
    ends = [
        q["inputs"][0]
        for q, _ in nodes
        if (
            q["kind"] == "Reshape"
            and made.get(q["inputs"][0], {}).get("kind") == "Conv"
            and "/dfl/" not in q["name"]
        )
    ]
    assert len(ends) == 6, ends
    need, todo = set(), list(ends)
    while todo:
        o = todo.pop()
        q = made.get(o)
        if q and q["name"] not in need:
            need.add(q["name"])
            todo += q["inputs"]
    used = {i for q, _ in nodes if q["name"] in need for i in q["inputs"]}
    out = bytearray()
    for f, _, v, raw in fields(graph):
        if f == 1:
            if node(v)["name"] in need:
                out += raw
        elif f == 5:
            name = next(bytes(w).decode() for g, _, w, _ in fields(v) if g == 8)
            if name in used:
                out += raw
        elif f != 12 and f != 13:  # old outputs and shape notes go
            out += raw
    for e in ends:
        part, grid = re.search(r"/cv([23])\.([012])/", e).groups()
        stride = 8 << int(grid)
        out += output(e, (1, 64 if part == "2" else 3, HEIGHT // stride, WIDTH // stride))
    whole = b"".join(raw if f != 7 else block(7, bytes(out)) for f, _, _, raw in fields(model))
    target.write_bytes(whole)
    print(
        f"{target.name}: {len(need)} of {len(nodes)} nodes, {len(ends)} outputs, "
        f"{len(whole) / 1e6:.1f} MB"
    )


if __name__ == "__main__":
    cut(
        HERE / "model" / "jaladhi_yolov8n.onnx",
        HERE.parent / "ros2_ws" / "src" / "jaladhi_control" / "config" / "jaladhi_yolov8n.onnx",
    )
