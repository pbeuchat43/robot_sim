"""Convert a Slash USD model to a coloured STEP assembly (cadquery-ocp-novtk 8.0.1.1.0, usd-core 25.11).

Analytic primitives become solids. Surface meshes retain their original thickness
and use sewn planar faces; nonplanar USD polygons are triangulated for STEP.
"""
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import argparse
from pathlib import Path

from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_Sewing
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf
from pxr import Gf, Usd, UsdGeom


def name(label, text):
    TDataStd_Name.Set_s(label, TCollection_ExtendedString(text))


def placement(prim, mm):
    local = UsdGeom.Xformable(prim)
    matrix = local.GetLocalTransformation() if local else Gf.Matrix4d(1)
    axes = [matrix.TransformDir(Gf.Vec3d.Axis(i)) for i in range(3)]
    scale = [v.GetLength() for v in axes]
    directions = [v.GetNormalized() for v in axes]
    offset = matrix.ExtractTranslation() * mm
    transform = gp_Trsf()
    transform.SetValues(*(value for i in range(3) for value in
                          (*[v[i] for v in directions], offset[i])))
    return TopLoc_Location(transform), scale


def polygon_face(vertices):
    wire = BRepBuilderAPI_MakePolygon()
    for p in vertices:
        wire.Add(gp_Pnt(*p))
    wire.Close()
    return BRepBuilderAPI_MakeFace(wire.Wire(), True)


def surface(mesh, scale, mm):
    points = [tuple(p[i] * scale[i] * mm for i in range(3)) for p in mesh.GetPointsAttr().Get()]
    indices = iter(mesh.GetFaceVertexIndicesAttr().Get())
    sewing = BRepBuilderAPI_Sewing(1e-5)
    for count in mesh.GetFaceVertexCountsAttr().Get():
        vertices = [points[next(indices)] for _ in range(count)]
        face = polygon_face(vertices)
        if face.IsDone() and BRepCheck_Analyzer(face.Face()).IsValid():
            sewing.Add(face.Face())
        else:
            # The source's nonplanar quads require explicit planar facets.
            for i in range(1, count - 1):
                facet = polygon_face([vertices[0], vertices[i], vertices[i + 1]])
                if not facet.IsDone() or not BRepCheck_Analyzer(facet.Face()).IsValid():
                    raise ValueError(f"Degenerate polygon in {mesh.GetPath()}")
                sewing.Add(facet.Face())
    sewing.Perform()
    return sewing.SewedShape()


def geometry(prim, scale, mm):
    if prim.IsA(UsdGeom.Cube):
        size = UsdGeom.Cube(prim).GetSizeAttr().Get() * mm
        dims = [s * size for s in scale]
        return BRepPrimAPI_MakeBox(gp_Pnt(*[-d / 2 for d in dims]), *dims).Shape()
    if prim.IsA(UsdGeom.Cylinder):
        cylinder = UsdGeom.Cylinder(prim)
        axis = "XYZ".index(cylinder.GetAxisAttr().Get())
        component = Gf.Vec3d.Axis(axis)
        radial = [s for i, s in enumerate(scale) if i != axis]
        if abs(radial[0] - radial[1]) > 1e-8:
            raise ValueError(f"Anisotropic cylinder in {prim.GetPath()}")
        length = cylinder.GetHeightAttr().Get() * scale[axis] * mm
        radius = cylinder.GetRadiusAttr().Get() * radial[0] * mm
        base = gp_Ax2(gp_Pnt(*(-length / 2 * component)), gp_Dir(*component))
        return BRepPrimAPI_MakeCylinder(base, radius, length).Shape()
    if prim.IsA(UsdGeom.Mesh):
        return surface(UsdGeom.Mesh(prim), scale, mm)
    raise ValueError(f"Unhandled geometry {prim.GetPath()}")


def export(source, output):
    scene = Usd.Stage.Open(str(source))
    mm = UsdGeom.GetStageMetersPerUnit(scene) * 1000
    document = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(document.Main())
    definitions = {}

    def part(prim):
        # The three USD wheel references share one definition in the CAD assembly.
        path = prim.GetPath()
        if prim.HasAuthoredReferences():
            refs = prim.GetMetadata("references").GetAppliedItems()
            if len(refs) != 1 or refs[0].assetPath:
                raise ValueError(f"Unsupported reference in {path}")
            return part(scene.GetPrimAtPath(refs[0].primPath))
        if path in definitions:
            return definitions[path]
        if prim.IsA(UsdGeom.Gprim):
            _, scale = placement(prim, mm)
            body = geometry(prim, scale, mm)
            if body.IsNull() or not BRepCheck_Analyzer(body).IsValid():
                raise ValueError(f"Invalid CAD shape {path}")
            label = shapes.AddShape(body, False)
            rgb = UsdGeom.Gprim(prim).GetDisplayColorAttr().Get()[0]
            colors.SetColor(label, Quantity_Color(*rgb, Quantity_TOC_RGB), XCAFDoc_ColorGen)
        else:
            if prim.IsA(UsdGeom.Camera) or prim.GetName() == "Looks":
                return None
            children = [(child, part(child)) for child in prim.GetChildren()]
            children = [(child, label) for child, label in children if label is not None]
            if not children:
                return None
            label = shapes.NewShape()
            for child, child_label in children:
                location, _ = placement(child, mm)
                occurrence = shapes.AddComponent(label, child_label, location)
                name(occurrence, child.GetName())
        name(label, prim.GetName())
        definitions[path] = label
        return label

    part(scene.GetDefaultPrim())
    shapes.UpdateAssemblies()
    writer = STEPCAFControl_Writer()
    writer.SetColorMode(True)
    writer.SetNameMode(True)
    if not writer.Transfer(document, STEPControl_AsIs) or writer.Write(str(output)) != IFSelect_RetDone:
        raise RuntimeError("Could not write the STEP assembly")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("usd", type=Path, nargs="?", default=Path(__file__).with_name("slash.usda"))
    usd = parser.parse_args().usd
    export(usd, usd.with_suffix(".step"))
