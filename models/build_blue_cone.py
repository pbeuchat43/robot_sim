#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Build the watertight STEP solid and tessellated metric USD from one millimetre CAD profile.

Requires cadquery-ocp-novtk 8.0.1.1.0 and usd-core 25.11, like models/export_step.py.
"""
import argparse
import math
from pathlib import Path

from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

BLUE = (.004, .073, .445)  # approximate linear RGB of the opaque blue plastic


def build_solid():
    # User measurements constrain the 80-mm height, 12-mm flat top and
    # 70/85-mm body/flange diameters. Edge breaks, shell and holes are estimates.
    profile = [
        (42.20, 0.0), (42.50, .25), (42.50, 1.05), (42.20, 1.30),
        (36.4, 1.30), (35.6, 1.55), (35.0, 2.0),
        (6.58, 79.38), (6.35, 79.78), (6.0, 80.0), (0, 80.0),
        (0, 78.8), (5.45, 78.8), (33.6, 2.0), (34.1, .7), (34.8, 0.0),
    ]
    wire = BRepBuilderAPI_MakePolygon()
    for radius, z in profile:
        wire.Add(gp_Pnt(radius, 0, z))
    wire.Close()
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    axis = gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))
    solid = BRepPrimAPI_MakeRevol(face, axis).Shape()
    # Two holes are visible in the photo. Three equally spaced, 3-mm-diameter
    # flange holes approximate the visible spacing; the third is behind the body.
    for degrees in (30, 150, 270):
        a = math.radians(degrees)
        center = gp_Pnt(39.4 * math.cos(a), 39.4 * math.sin(a), -1.0)
        hole = BRepPrimAPI_MakeCylinder(gp_Ax2(center, gp_Dir(0, 0, 1)), 1.5, 4.0)
        solid = BRepAlgoAPI_Cut(solid, hole.Shape()).Shape()
    if solid.IsNull() or not BRepCheck_Analyzer(solid).IsValid():
        raise RuntimeError("Cone B-rep is invalid")
    return solid


def write_step(solid, path):
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    shape = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()).AddShape(solid, False)
    TDataStd_Name.Set_s(shape, TCollection_ExtendedString("Blue training cone"))
    XCAFDoc_DocumentTool.ColorTool_s(doc.Main()).SetColor(
        shape, Quantity_Color(*BLUE, Quantity_TOC_RGB), XCAFDoc_ColorGen)
    writer = STEPCAFControl_Writer()
    if not writer.Transfer(doc, STEPControl_AsIs) or writer.Write(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"Could not write {path}")


def write_usd(solid, path):
    # Tessellate the final perforated solid. Face normals retain the smooth
    # conical side, cap edge and real through holes in the renderable model.
    BRepMesh_IncrementalMesh(solid, .08, False, .15, False)
    vertices, normals, indices = [], [], []
    faces = TopExp_Explorer(solid, TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face(faces.Current())
        loc = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, loc)
        reversed_face = face.Orientation() == TopAbs_REVERSED
        BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, mesh)
        start = len(vertices)
        for i in range(1, mesh.NbNodes() + 1):
            p = mesh.Node(i).Transformed(loc.Transformation())
            n = mesh.Normal(i).Transformed(loc.Transformation())
            vertices.append(tuple(round(v / 1000, 8) for v in p.Coord()))
            sign = -1 if reversed_face else 1
            normals.append(tuple(round(sign * v, 6) for v in n.Coord()))
        for i in range(1, mesh.NbTriangles() + 1):
            a, b, c = mesh.Triangle(i).Get()
            indices.extend(start + j - 1 for j in ((a, c, b) if reversed_face else (a, b, c)))
        faces.Next()

    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/BlueCone")
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetDocumentation("Blue training cone. Measured overall height 80 mm, flat tip diameter 12 mm, "
                                    "body diameter 70 mm, circular flange diameter 85 mm. Flange and shell "
                                    "thickness, edge profile, hole pattern and color estimated from photograph.")
    surface = UsdGeom.Mesh.Define(stage, "/BlueCone/Moulding")
    surface.CreatePointsAttr(vertices)
    surface.CreateFaceVertexCountsAttr([3] * (len(indices) // 3))
    surface.CreateFaceVertexIndicesAttr(indices)
    surface.CreateSubdivisionSchemeAttr("none")
    surface.CreateNormalsAttr(normals)
    surface.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    surface.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(surface.GetPointsAttr().Get()))
    surface.CreateDisplayColorAttr([BLUE])
    mat = UsdShade.Material.Define(stage, "/BlueCone/Looks/BluePlastic")
    shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*BLUE))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.32)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(surface.GetPrim()).Bind(mat)
    stage.GetRootLayer().Save()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    cone = build_solid()
    write_step(cone, args.output_dir / "blue_cone.step")
    write_usd(cone, args.output_dir / "blue_cone.usda")
