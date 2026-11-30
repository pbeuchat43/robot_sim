# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Photo-based campus vehicle instruments. Lengths are in metres."""
from math import cos, pi, sin

from pxr import Gf, UsdGeom

from campus_chassis import FRONT_AXLE_X
from campus_camera_mount import camera_adapter, mast, pan_head
from camera_rig import author_variants


def prism(g, path, outline, thickness, mat):
    """Extrude one planar perimeter, retaining closed faces for STEP export."""
    low = [Gf.Vec3d(*p) for p in outline]
    delta = Gf.Vec3d(*thickness)
    normal = sum((Gf.Cross(p, low[(i+1) % len(low)]) for i, p in enumerate(low)), Gf.Vec3d(0))
    if Gf.Dot(normal, delta) < 0:
        low.reverse()
    high = [p + delta for p in low]
    sides = [[p, low[(i+1) % len(low)], high[(i+1) % len(low)], high[i]] for i, p in enumerate(low)]
    return g.mesh(path, [low[::-1], high] + sides, mat)


def materials(g):
    g.material("SensorBirch", (.61, .368, .147), 0, .59)
    g.material("SensorPlyEdge", (.265, .118, .035), 0, .70)
    g.material("SensorAluminium", (.56, .61, .62), .75, .31)
    g.material("SensorChrome", (.72, .74, .73), .88, .21)
    g.material("SensorBlack", (.024, .027, .030), .08, .41)
    g.material("SensorGraphite", (.051, .055, .060), .23, .39)
    g.material("SensorScanWindow", (.025, .032, .034), .42, .12)
    g.material("SensorOpticalGlass", (.035, .083, .114), .57, .12)
    g.material("SensorPCB", (.027, .088, .057), .12, .46)
    g.material("SensorGold", (.48, .31, .077), .72, .32)
    g.material("SensorWhipBlue", (.013, .205, .64), .08, .42)


def stereo_camera(g, output_dir):
    mount = UsdGeom.Xform.Define(g.stage, "/Robot/front_camera_mount")
    head = pan_head(g, mount)
    p = str(mount.GetPath())

    def generic_housing():
        g.box(p+"/Housing", (-.011,0,0), (.0162,.093,.030), "SensorBlack")
        g.box(p+"/FrontBezel", (-.0034,0,0), (.002,.090,.026), "SensorGraphite")
        for i in range(14):
            g.box(p+f"/CoolingRib{i:02d}", (-.011,(i-6.5)*.0059,.0158), (.015,.0017,.0016), "SensorBlack")
        for name, y in (("Left", .0325), ("Right", -.0325)):
            g.cylinder(p+"/"+name+"LensRing", (-.0011,y,0), .0084, .003, "X", "SensorBlack")
            g.cylinder(p+"/"+name+"Lens", (0,y,0), .0059, .001, "X", "SensorOpticalGlass")
        for i, y in enumerate((-.042,.042)):
            g.cylinder(p+f"/BezelScrew{i}", (-.0020,y,.0085), .0015, .001, "X", "SensorChrome")

    author_variants(g.stage, mount.GetPrim(), generic_housing, output_dir)
    variants = mount.GetPrim().GetVariantSet("cameraModel")
    for model in variants.GetVariantNames():
        variants.SetVariantSelection(model)
        with variants.GetVariantEditContext():
            camera_adapter(g, head, model)
    variants.SetVariantSelection("generic")


def fan(g, path, x, y, z):
    # Square frame around an open circular bore. Fins show through the discrete
    # swept blades, as on the photo's active cooler.
    outer, inner = [], []
    for i in range(32):
        a = i*2*pi/32
        u, v = cos(a), sin(a)
        dist = .020/max(abs(u), abs(v))
        outer.append((x+dist*u, y+dist*v))
        inner.append((x+.0177*u, y+.0177*v))
    faces = []
    for i in range(32):
        j = (i+1) % 32
        quad = [outer[i], outer[j], inner[j], inner[i]]
        faces.append([(u,v,z) for u,v in reversed(quad)])
        faces.append([(u,v,z+.008) for u,v in quad])
        for a,b in ((outer[i],outer[j]), (inner[j],inner[i])):
            faces.append([(*a,z), (*b,z), (*b,z+.008), (*a,z+.008)])
    g.mesh(path+"/Shroud", faces, "SensorBlack")
    g.cylinder(path+"/Hub", (x,y,z+.005), .0068, .007, "Z", "SensorGraphite")
    for i in range(7):
        a = i*2*pi/7
        outline = [(x+r*cos(a+d), y+r*sin(a+d), z+.003)
                   for r,d in ((.005,-.17),(.010,-.13),(.0162,.10),(.0166,.37),
                               (.012,.40),(.007,.18),(.005,.10))]
        prism(g, path+f"/Blade{i}", outline, (0,0,.0022), "SensorGraphite")
    for i, (sx,sy) in enumerate(((1,1),(1,-1),(-1,1),(-1,-1))):
        g.cylinder(path+f"/Screw{i}", (x+sx*.0171,y+sy*.0171,z+.0082), .0015, .001, "Z", "SensorChrome")


def computer(g):
    p = "/Robot/JetsonOrin"
    cx = .075
    g.box(p+"/Tray", (cx,0,.1135), (.092,.084,.005), "SensorBlack")
    for i, (sx,sy) in enumerate(((1,1),(1,-1),(-1,1),(-1,-1))):
        x,y = cx+sx*.036, sy*.032
        g.cylinder(p+f"/TrayFoot{i}", (x,y,.110), .004, .003, "Z", "SensorBlack")
        g.cylinder(p+f"/Standoff{i}", (x,y,.1205), .0031,.011,"Z","SensorGold")
        g.cylinder(p+f"/BoardScrew{i}", (x,y,.129), .0025,.002,"Z","SensorChrome")
    g.box(p+"/CarrierPCB", (cx,0,.127), (.084,.075,.002), "SensorPCB")
    g.box(p+"/Module", (cx-.009,-.003,.130), (.055,.055,.003), "SensorBlack")
    g.box(p+"/HeatSinkBase", (cx-.009,-.003,.133), (.052,.050,.004), "SensorGraphite")
    for i in range(12):
        g.box(p+f"/Fin{i:02d}", (cx-.009,-.003+(i-5.5)*.0041,.1405), (.052,.0018,.011), "SensorBlack")
    fan(g, p+"/ActiveCooler", cx-.009, -.003, .146)
    # Front-edge shielded connectors, the pin header and passives are cosmetic.
    for label,y,width,height in (("Ethernet",-.022,.016,.014),("DualUSB",0,.016,.015),("Video",.023,.015,.007)):
        outer_x = cx+.041
        g.box(p+"/"+label+"Shell", (outer_x-.005,y,.128+height/2), (.013,width,height), "SensorAluminium")
        g.box(p+"/"+label+"Opening", (outer_x+.0017,y,.128+height/2), (.0008,width-.003,height-.003), "SensorBlack")
    g.box(p+"/Header", (cx-.004,.028,.131), (.040,.005,.006), "SensorBlack")
    for i in range(13):
        g.box(p+f"/HeaderPin{i:02d}", (cx-.022+i*.003,.028,.135), (.0008,.0008,.003), "SensorGold")
    for i in range(5):
        g.box(p+f"/Capacitor{i}", (cx+.023,(i-2)*.009,.130), (.004,.003,.0035), "SensorGraphite")


def lidar(g):
    # SLAMTEC RPLIDAR C1M1-R2 datasheet rev. 1.0, Fig. 4-1: 55.6 mm base,
    # 41.3 mm overall height, and 29.8 mm from base to horizontal laser plane.
    scan = UsdGeom.Xform.Define(g.stage, "/Robot/lidar_link")
    scan.AddTranslateOp().Set(Gf.Vec3d(FRONT_AXLE_X + .040, 0, .140))
    scan.GetPrim().SetDocumentation("Chassis-aligned frame at the nominal horizontal C1 scan plane.")
    p = str(scan.GetPath())
    for label, x in (("Fore", .0215), ("Aft", -.0215)):
        g.box(p+"/"+label+"CrossStrap", (x,0,-.033), (.009,.121,.004), "SensorBlack")
        for side,y in (("Left",.0215),("Right",-.0215)):
            g.cylinder(p+"/"+label+side+"Pad", (x,y,-.0304), .0045,.0012,"Z","SensorGraphite")
    a, c = .0278, .0048
    perimeter = [(a,a-c),(a-c,a),(-a+c,a),(-a,a-c),(-a,-a+c),(-a+c,-a),(a-c,-a),(a,-a+c)]
    prism(g, p+"/Base", [(x,y,-.0298) for x,y in perimeter], (0,0,.019), "SensorBlack")
    prism(g, p+"/CoverFlange", [(x,y,-.0108) for x,y in perimeter], (0,0,.002), "SensorGraphite")
    g.cylinder(p+"/RotorShoulder", (0,0,-.0079), .0236,.003,"Z","SensorBlack")
    g.cylinder(p+"/ScanWindow", (0,0,.0001), .0225,.0148,"Z","SensorScanWindow")
    g.cylinder(p+"/RotorCap", (0,0,.0088), .0236,.0038,"Z","SensorBlack")
    g.cylinder(p+"/CapInset", (0,0,.0109), .0176,.0012,"Z","SensorGraphite")
    for i, (sx,sy) in enumerate(((1,1),(1,-1),(-1,1),(-1,-1))):
        g.cylinder(p+f"/CoverScrew{i}", (sx*.0215,sy*.0215,-.0086), .002,.001,"Z","SensorBlack")


def antenna(g):
    p = "/Robot/RadioAntenna"
    g.rod(p+"/AntennaFoot", (.018,-.049,.109), (.017,-.049,.119), .0038, "SensorBlack")
    g.rod(p+"/AntennaWhip", (.017,-.049,.119), (.011,-.048,.237), .00145, "SensorWhipBlue")
    g.rod(p+"/AntennaCap", (.011,-.048,.237), (.0105,-.048,.247), .00225, "SensorBlack")


def build_instruments(g, output_dir):
    materials(g)
    mast(g)
    stereo_camera(g, output_dir)
    computer(g)
    lidar(g)
    antenna(g)
