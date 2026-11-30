# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""OpenUSD shapes and materials shared by the Slash model generators."""
from pxr import Gf, Sdf, UsdGeom, UsdShade


class ModelGeometry:
    def __init__(self, stage):
        self.stage = stage
        self.materials = {}

    def material(self, name, color, metallic=0, roughness=.38):
        material = UsdShade.Material.Define(self.stage, "/Robot/Looks/" + name)
        shader = UsdShade.Shader.Define(self.stage, material.GetPath().AppendChild("Surface"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        self.materials[name] = (material, color)

    def _finish(self, shape, mat):
        material, color = self.materials[mat]
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material)
        shape.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        return shape

    def mesh(self, path, faces, mat):
        shape = UsdGeom.Mesh.Define(self.stage, path)
        points, indices, lookup = [], [], {}
        for face in faces:
            for xyz in face:
                p = tuple(round(v, 6) for v in xyz)
                if p not in lookup:
                    lookup[p] = len(points)
                    points.append(p)
                indices.append(lookup[p])
        shape.CreatePointsAttr(points)
        shape.CreateFaceVertexCountsAttr([len(face) for face in faces])
        shape.CreateFaceVertexIndicesAttr(indices)
        shape.CreateSubdivisionSchemeAttr("none")
        shape.CreateDoubleSidedAttr(True)
        return self._finish(shape, mat)

    def box(self, path, centre, size, mat):
        shape = UsdGeom.Cube.Define(self.stage, path)
        shape.CreateSizeAttr(1)
        shape.AddTranslateOp().Set(Gf.Vec3d(*centre))
        shape.AddScaleOp().Set(Gf.Vec3f(*size))
        return self._finish(shape, mat)

    def cylinder(self, path, centre, radius, height, axis, mat):
        shape = UsdGeom.Cylinder.Define(self.stage, path)
        shape.CreateRadiusAttr(radius)
        shape.CreateHeightAttr(height)
        shape.CreateAxisAttr(axis)
        shape.AddTranslateOp().Set(Gf.Vec3d(*centre))
        return self._finish(shape, mat)

    def rod(self, path, start, end, radius, mat):
        a, b = Gf.Vec3d(*start), Gf.Vec3d(*end)
        shape = self.cylinder(path, (a + b) / 2, radius, (b - a).GetLength(), "Z", mat)
        quat = Gf.Rotation(Gf.Vec3d(0, 0, 1), (b - a).GetNormalized()).GetQuat()
        shape.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat)
        return shape
