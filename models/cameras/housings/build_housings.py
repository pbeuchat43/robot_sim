#!/usr/bin/env python3
"""Build the three portable visual housings from the pinned manufacturer STEP/STL files."""
import argparse
from collections import defaultdict
import hashlib
import math
from pathlib import Path
import struct

from OCP.BRep import BRep_Tool
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

HERE = Path(__file__).resolve().parent
SOURCES = {
    "d455": ("d455.stl", "47e8321db7cb42291810c69329ab10b601108d651dfcac28bfc12469fa142fa6"),
    "oak-d-pro": ("DM9098Pro_enclosure.stp", "9440c72a8e5abdb9737ff7add4ad45f3571cfb69c0341570c093dbcaeb5137f4"),
    "zed-2i": ("ZED 2i.step", "8189d0325a88c7b1d986bed46da7f0263a67eb33403e67a8b7ffb40a9ac6513d"),
}
# Each entry gives a representative sRGB appearance, roughness and metallic fraction.
FINISHES = {
    "Silver": ((.74,.755,.77), .33,.74), "Graphite": ((.195,.205,.215),.59,.34),
    "CastBlack": ((.16,.162,.164),.75,.13), "FrontGlass": ((.07,.072,.079),.18,.12),
    "TintedWindow": ((.065,.061,.084),.24,.13), "LensBlack": ((.081,.087,.10),.33,.15),
    "SteelRing": ((.33,.36,.38),.27,.66), "SmokedRing": ((.18,.195,.22),.29,.52),
    "LensGlass": ((.095,.15,.18),.12,.28), "PolarizedGlass": ((.135,.126,.15),.15,.26),
    "Aperture": ((.032,.037,.046),.18,.14), "Denim": ((.11,.17,.215),.44,.17),
    "Amber": ((.66,.52,.25),.29,.45), "Ceramic": ((.81,.82,.75),.35,.12),
    "LabelPaper": ((.87,.856,.80),.76,.0),
    "Print": ((.84,.85,.85),.55,.08), "BlueIndicator": ((.135,.42,.68),.32,.16),
}

def linear(value):
    return value/12.92 if value <= .04045 else ((value+.055)/1.055)**2.4


class Geometry:
    """Index common face vertices, keeping separate smooth normals across CAD edges."""
    def __init__(self):
        self.point_map = {}
        self.points = []
        self.normals = []
        self.indices = []

    def index(self, point, normal):
        key = (tuple(round(x, 5) for x in point), tuple(round(x, 4) for x in normal))
        if key not in self.point_map:
            self.point_map[key] = len(self.points)
            self.points.append(tuple(x*.001 for x in key[0]))
            self.normals.append(key[1])
        return self.point_map[key]

    def add_triangle(self, points, normals):
        inds = [self.index(p,n) for p,n in zip(points,normals)]
        if len(set(inds)) == 3:
            self.indices.extend(inds)


def subshapes(shape, kind):
    iterator = TopExp_Explorer(shape,kind)
    while iterator.More():
        yield iterator.Current()
        iterator.Next()


def rotate(kind, point):
    a,b,c = point
    return (-b,a,c) if kind=="zed-2i" else (c,a,b)


def to_housing(kind, point):
    # X,Y,Z datum in the source's native millimetres; see README for depth assumptions.
    origin = {"d455":(0,0,-4.65), "oak-d-pro":(44.5,-6.986,6.1),
              "zed-2i":(-36.654,-24.293638,6.39)}[kind]
    return rotate(kind,[p-o for p,o in zip(point,origin)])


def zed_cad_material(points):
    min_y, max_y = min(p[1] for p in points), max(p[1] for p in points)
    if abs(min_y+32.293638)<.015 and max_y-min_y<.015:
        lo,hi = min(p[0] for p in points), max(p[0] for p in points)
        if -7.8<lo and hi<-5.9:
            return "BlueIndicator"
        if -3<lo and hi<6.5:
            # The right-hand letter D has a separate enclosed counter.
            return "FrontGlass" if lo>3.7 and hi<5.8 else "Print"
        return "FrontGlass"
    return "CastBlack"


def oak_solid_finish(index):
    if index in (0, 3):
        return "Graphite"
    return "TintedWindow" if index == 2 else "LensBlack"


def step_geometry(kind, filename, meshes):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(filename)) != IFSelect_RetDone:
        raise ValueError(f"Could not read {filename}")
    reader.SetSystemLengthUnit(1.)
    reader.TransferRoots()
    shape = reader.OneShape()
    BRepMesh_IncrementalMesh(shape, .09, False, .30, False)
    for i,solid in enumerate(subshapes(shape,TopAbs_SOLID)):
        for native_face in subshapes(solid,TopAbs_FACE):
            face = TopoDS.Face(native_face)
            loc = TopLoc_Location()
            poly = BRep_Tool.Triangulation_s(face, loc)
            if poly is None or not poly.NbTriangles():
                continue
            BRepLib_ToolTriangulatedShape.ComputeNormals_s(face,poly)
            transform = loc.Transformation()
            xyz = [poly.Node(j).Transformed(transform).Coord() for j in range(1,poly.NbNodes()+1)]
            reversed_face = face.Orientation()==TopAbs_REVERSED
            normal_sign = -1 if reversed_face else 1
            ns = [rotate(kind, [v*normal_sign for v in poly.Normal(j).Transformed(transform).Coord()])
                  for j in range(1,poly.NbNodes()+1)]
            mat = zed_cad_material(xyz) if kind=="zed-2i" else oak_solid_finish(i)
            dest = meshes["Shell_"+mat,mat]
            ids = [dest.index(to_housing(kind,p),n) for p,n in zip(xyz,ns)]
            for j in range(1,poly.NbTriangles()+1):
                a,b,c = [ids[x-1] for x in poly.Triangle(j).Get()]
                if a!=b and b!=c and a!=c:
                    dest.indices.extend((a,c,b) if reversed_face else (a,b,c))


def smooth_stl_normals(records):
    """Average normals on curved surface patches, preserving the STL's sharp creases."""
    around = defaultdict(set)
    for normal, vertices in records:
        for point in vertices:
            around[point].add(normal)
    groups = {}
    for point, normals in around.items():
        normals = sorted(normals)
        for normal in normals:
            nearby = [n for n in normals if sum(a*b for a,b in zip(n,normal))>.80]
            vector = [sum(channel) for channel in zip(*nearby)] if nearby else normal
            magnitude = math.hypot(*vector)
            groups[point,normal] = tuple(x/magnitude for x in vector) if magnitude else normal
    return groups


def d455_geometry(filename, meshes):
    data = filename.read_bytes()
    count, = struct.unpack_from("<I",data,80)
    if len(data)!=84+count*50:
        raise ValueError("Unexpected RealSense binary STL layout")
    records = [(tuple(round(c,5) for c in row[:3]), [tuple(round(v,5) for v in row[i:i+3]) for i in (3,6,9)])
               for row in struct.iter_unpack("<12fH", data[84:])]
    smooth = smooth_stl_normals(records)
    for normal, native in records:
        x,y,z = [sum(p[i] for p in native)/3 for i in range(3)]
        # The one-piece supplier mesh's front glass plane is 0.805 mm behind the rim.
        # Its two-dimensional outline is a stadium; retain the silver perimeter and sidewalls.
        on_window = -.15>z>-2.1 and math.hypot(max(0.,abs(x)-47.5),y)<10.15
        material = "FrontGlass" if on_window else "Silver"
        dest = meshes["Shell_"+material,material]
        dest.add_triangle([to_housing("d455",v) for v in native],[rotate("d455",smooth[v,normal]) for v in native])


def annulus(meshes, name, center, rings, segments=80):
    """Revolve a piecewise front profile around the X axis. Input millimetres; one finish per band."""
    x0,y0,z0=center
    for (r0,h0,mat),(r1,h1,_) in zip(rings,rings[1:]):
        dest=meshes[name+"_"+mat,mat]
        band=[]
        length=math.hypot(r0-r1,h1-h0)
        for j in range(segments):
            angle=2*math.pi*j/segments
            c,s=math.cos(angle),math.sin(angle)
            normal=((r0-r1)/length,(h1-h0)/length*c,(h1-h0)/length*s)
            band.append(tuple(dest.index((x0+h,y0+r*c,z0+r*s),normal) for r,h in ((r0,h0),(r1,h1))))
        for j,(outer,inner) in enumerate(band):
            outer1,inner1=band[(j+1)%segments]
            dest.indices.extend((outer,outer1,inner))
            if r1>0:
                dest.indices.extend((inner,outer1,inner1))


def identification_label(meshes):
    # A blank rear label is located against the two rear M3 centres, 14 mm apart.
    x,y,z = -28.73,65.9,-.65
    width,height,radius = 9.3,16.8,1.9
    normal = (-1,0,0)
    rim = []
    for cy,cz,a0 in ((1,1,0),(-1,1,90),(-1,-1,180),(1,-1,270)):
        for j in range(10):
            angle=math.radians(a0+j*10)
            rim.append((x,y+cy*(width/2-radius)+radius*math.cos(angle),
                        z+cz*(height/2-radius)+radius*math.sin(angle)))
    paper=meshes["IdentificationLabel","LabelPaper"]
    for i,point in enumerate(rim):
        paper.add_triangle([(x,y,z),rim[(i+1)%len(rim)],point],[normal]*3)


def lens(meshes,name,center,radius,style):
    if style=="zed":
        layers=[(1,0,"LensBlack"),(.94,.05,"SmokedRing"),(.82,.11,"LensBlack"),(.73,.06,"SmokedRing"),
                (.64,.11,"PolarizedGlass"),(.45,.18,"SmokedRing"),(.35,.22,"PolarizedGlass"),(.20,.23,"Aperture"),
                (.11,.26,"PolarizedGlass"),(0,.30,"PolarizedGlass")]
    else:
        trim="SteelRing" if style=="oak" else "SmokedRing"
        layers=[(1,0,"LensBlack"),(.90,.05,trim),(.81,.1,"LensBlack"),(.67,.08,"SmokedRing"),
                (.48,.10,"LensGlass"),(.32,.19,"Aperture"),(.18,.22,"LensGlass"),(0,.26,"LensGlass")]
    relief = .55 if style=="oak" else 1.0
    annulus(meshes,name,center,[(a*radius,b*relief,c) for a,b,c in layers])


def capsule(meshes,name,center,half_span,radius,mat):
    """Rounded flat front for the emitter window, with a small raised dark rim."""
    x,y,z=center
    points=[]
    for end,angle0 in ((1,-math.pi/2),(-1,math.pi/2)):
        for j in range(25):
            a=angle0+j*math.pi/24
            points.append((x,y+end*half_span+radius*math.cos(a),z+radius*math.sin(a)))
    dest=meshes[name+"_"+mat,mat]
    for i,p in enumerate(points):
        dest.add_triangle([center,p,points[(i+1)%len(points)]],[(1,0,0)]*3)


def optical_surfaces(kind, meshes):
    # These opaque visual layers depict what is seen THROUGH the protective window.
    # Their dimensions are read from CAD apertures and scaled against the vendor front photographs.
    if kind=="d455":
        x=3.87
        for name,y in (("LeftIR",47.5),("RightIR",-47.5),("Color",-11.5)):
            lens(meshes,name,(x,y,0),5.35 if name!="Color" else 5.4,"d455")
        # The generic STL includes a fifth recessed circle under the production mask.
        annulus(meshes,"MaskInfill",(3.85,-29.5,0),[(6.15,0,"FrontGlass"),(0,0,"FrontGlass")])
        capsule(meshes,"ProjectorWindow",(x,10,0),4.3,4.9,"LensBlack")
        lens(meshes,"Projector",(x+.02,10,0),3.15,"d455")
    elif kind=="oak-d-pro":
        x=3.85
        for name,y in (("LeftMono",37.5),("RightMono",-37.5),("Color",0)):
            lens(meshes,name,(x,y,0),3.96,"oak")
        capsule(meshes,"IlluminationWindow",(x,18.75,0),3.1,4.15,"LensBlack")
        for name,y,mat in (("DotProjector",15.6,"Amber"),("FloodLED",21.9,"Ceramic")):
            capsule(meshes,name+"Socket",(x+.02,y,0),.23,1.95,"Denim")
            annulus(meshes,name,(x+.05,y,0),[(1.58,0,"SteelRing"),(1.32,.04,mat),(.88,.08,mat),(0,.12,mat)],40)
    else:
        identification_label(meshes)
        for name,y in (("LeftPolarized",60.),("RightPolarized",-60.)):
            lens(meshes,name,(8.015,y,0),9.4,"zed")


def write_asset(kind, source, out):
    meshes=defaultdict(Geometry)
    if kind=="d455":
        d455_geometry(source,meshes)
    else:
        step_geometry(kind,source,meshes)
    optical_surfaces(kind,meshes)
    stage=Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    root=UsdGeom.Xform.Define(stage,"/Housing").GetPrim()
    root.SetDocumentation("Stock camera exterior. Stereo midpoint origin, +X forward, +Y left, +Z up. Geometry is in metres.")
    root.SetCustomDataByKey("sourceFile",source.name)
    root.SetCustomDataByKey("sourceSHA256",SOURCES[kind][1])
    stage.SetDefaultPrim(root)
    UsdGeom.Scope.Define(stage,"/Housing/Looks")
    materials={}
    for name in sorted({mat for _,mat in meshes}):
        srgb,roughness,metallic=FINISHES[name]
        rgb=Gf.Vec3f(*(linear(x) for x in srgb))
        material=UsdShade.Material.Define(stage,"/Housing/Looks/"+name)
        shader=UsdShade.Shader.Define(stage,material.GetPath().AppendChild("Surface"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(rgb)
        shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(roughness)
        shader.CreateInput("metallic",Sdf.ValueTypeNames.Float).Set(metallic)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
        materials[name]=material,rgb
    for (name,mat),data in sorted(meshes.items()):
        mesh=UsdGeom.Mesh.Define(stage,"/Housing/"+name)
        points=Vt.Vec3fArray(data.points)
        mesh.CreatePointsAttr(points)
        mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(points))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(data.indices))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3]*(len(data.indices)//3)))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateNormalsAttr(Vt.Vec3fArray(data.normals))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        material,rgb=materials[mat]
        mesh.CreateDisplayColorAttr([rgb])
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    stage.GetRootLayer().Save()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cad-dir",type=Path,default=HERE.parents[2]/".local"/"camera-cad")
    parser.add_argument("--output",type=Path,default=HERE)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    for kind,(name,sha) in SOURCES.items():
        source=args.cad_dir/name
        if hashlib.sha256(source.read_bytes()).hexdigest()!=sha:
            raise ValueError(f"Expected manufacturer asset SHA-256 {sha}: {source}")
        path=args.output/(kind+".usdc")
        write_asset(kind,source,path)
        print(path,flush=True)

if __name__=="__main__":
    main()
