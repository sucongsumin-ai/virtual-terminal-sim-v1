"""Export the exterior shells of the audited UMR 20251226 AP203 STEP.

Run with Python 3.11 and cadquery-ocp-novtk: python tools/export_umr_glb.py INPUT.step OUTPUT.glb
Shell numbers are the one-based children of the flattened OCCT root for this revision.
"""
import argparse
from array import array
import json
from pathlib import Path
import struct

from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Iterator
from OCP.TopLoc import TopLoc_Location


# Curated exterior only. In particular, R.216/227/421/432 are complete fixed wheel assemblies.
PARTS = (
    ("WhiteBody", (156, 182, 342, 348, 371, 395, 399, 400, 403, 405), (0.83, .86, .89), .08, .34),
    ("CharcoalBase", (5, 189, 192, 210, 321, 329, 334, 341), (.028, .037, .047), .16, .59),
    ("SensorWindows", (2, 250, 352, 358, 396, 397), (.014, .025, .037), .25, .22),
    ("FactoryDeck", (366, 367, 492), (.29, .34, .40), .68, .44),
    ("Interfaces", (3, 4, *range(493, 501)), (.11, .15, .17), .53, .34),
)


def triangulate(shape):
    BRepMesh_IncrementalMesh(shape, 0.65, False, 0.44, False)
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh and mesh.NbTriangles():
            mesh.ComputeNormals()
            reverse = face.Orientation() == TopAbs_REVERSED
            transform = location.Transformation()
            vertices = []
            for i in range(1, mesh.NbNodes() + 1):
                x, y, z = mesh.Node(i).Transformed(transform).Coord()
                nx, ny, nz = mesh.Normal(i).Transformed(transform).Coord()
                sign = -1 if reverse else 1
                # Wheel midpoint in CAD X/Z; top of the ground reference slab in CAD Y.
                vertices.append(((z - 740) / 1000, (y + 264.43013677) / 1000,
                                 -(x + 1.87531333) / 1000, sign * nz, sign * ny, -sign * nx))
            for i in range(1, mesh.NbTriangles() + 1):
                a, b, c = mesh.Triangle(i).Get()
                yield [vertices[j - 1] for j in ((a, c, b) if reverse else (a, b, c))]
        faces.Next()


def export(source, output):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(source)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(f"Cannot open STEP: {source}")
    root = TopoDS_Iterator(reader.OneShape())
    shells = []
    while root.More():
        shells.append(root.Value())
        root.Next()
    if len(shells) != 509:
        raise ValueError(f"Expected 509 root shells from the audited revision, found {len(shells)}")

    blob = bytearray()
    gltf = dict(asset=dict(version="2.0", generator="OCCT UMR exterior export"), scene=0,
                scenes=[dict(nodes=[0])], nodes=[dict(name="UMR_Official_Chassis", children=[])],
                meshes=[], materials=[], bufferViews=[], accessors=[])

    def add_buffer(data, target, accessor):
        blob.extend(b"\0" * (-len(blob) % 4))
        accessor["bufferView"] = len(gltf["bufferViews"])
        gltf["bufferViews"].append(dict(buffer=0, byteOffset=len(blob), byteLength=len(data), target=target))
        blob.extend(data)
        gltf["accessors"].append(accessor)
        return len(gltf["accessors"]) - 1

    for name, ids, color, metallic, roughness in PARTS:
        vertices, lookup, indices = [], {}, array("I")
        for shell in ids:
            for triangle in triangulate(shells[shell - 1]):
                for vertex in triangle:
                    key = tuple(round(v, 6) for v in vertex)
                    index = lookup.get(key)
                    if index is None:
                        index = lookup[key] = len(vertices)
                        vertices.append(key)
                    indices.append(index)
        if not indices:
            raise ValueError(f"No triangles for {name}")
        axes = list(zip(*vertices))
        position = add_buffer(array("f", (v for vertex in vertices for v in vertex[:3])).tobytes(),
                              34962, dict(componentType=5126, count=len(vertices), type="VEC3",
                                          min=[min(a) for a in axes[:3]], max=[max(a) for a in axes[:3]]))
        normal = add_buffer(array("f", (v for vertex in vertices for v in vertex[3:])).tobytes(),
                            34962, dict(componentType=5126, count=len(vertices), type="VEC3"))
        if len(vertices) <= 65535:
            indices = array("H", indices)
        index = add_buffer(indices.tobytes(), 34963, dict(
            componentType=5123 if indices.typecode == "H" else 5125, count=len(indices), type="SCALAR"))
        mesh_index = len(gltf["meshes"])
        gltf["materials"].append(dict(name=name, doubleSided=True, pbrMetallicRoughness=dict(
            baseColorFactor=[*color, 1], metallicFactor=metallic, roughnessFactor=roughness)))
        gltf["meshes"].append(dict(primitives=[dict(attributes=dict(POSITION=position, NORMAL=normal),
                                                   indices=index, material=mesh_index)]))
        gltf["nodes"][0]["children"].append(len(gltf["nodes"]))
        gltf["nodes"].append(dict(name=name, mesh=mesh_index, extras=dict(stepShells=list(ids))))
        print(name, len(indices) // 3, gltf["accessors"][position]["min"], gltf["accessors"][position]["max"])

    blob.extend(b"\0" * (-len(blob) % 4))
    gltf["buffers"] = [dict(byteLength=len(blob))]
    header = json.dumps(gltf, separators=(",", ":")).encode()
    header += b" " * (-len(header) % 4)
    payload = struct.pack("<I4s", len(header), b"JSON") + header + struct.pack("<I4s", len(blob), b"BIN\0") + blob
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(struct.pack("<4sII", b"glTF", 2, 12 + len(payload)) + payload)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    export(args.source, args.output)
