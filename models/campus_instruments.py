# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Photo-based campus vehicle instruments. Lengths are in metres."""
from math import cos, pi, sin

from pxr import Gf, UsdGeom

from campus_chassis import FRONT_AXLE_X, REAR_AXLE_X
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
    g.material("SensorWireRed", (.48, .025, .012), 0, .55)
    g.material("SensorCable", (.015, .017, .019), 0, .61)
    g.material("SensorWhipBlue", (.013, .205, .64), .08, .42)


def plywood_mast(g):
    mast = "/Robot/CameraMast"
    # The camera sits above and forward of the cheeks' rear edge. Their long
    # stepped cut-out leaves the wiring and the bay between the rails visible.
    profile = [(-.066,.112), (-.122,.112), (-.148,.126), (-.152,.210),
               (-.150,.221), (-.131,.269), (-.125,.281), (-.118,.285),
               (-.110,.284), (-.102,.278), (-.100,.266), (-.120,.215),
               (-.118,.165), (-.113,.155), (-.076,.138), (-.066,.128)]
    for side, sign in (("Left", 1), ("Right", -1)):
        y = sign * .047
        path = mast + "/" + side
        for name, dy, width, mat in (("PlyCore", -.003, .006, "SensorPlyEdge"),
                                     ("VeneerA", -.0036, .0006, "SensorBirch"),
                                     ("VeneerB", .003, .0006, "SensorBirch")):
            prism(g, path+"/"+name, [(x, y+dy, z) for x,z in profile], (0, width, 0), mat)
        g.box(path+"/HingeLeaf", (-.085, y, .1105), (.043, .018, .003), "SensorAluminium")
        g.cylinder(path+"/HingePin", (-.088, y+sign*.004, .119), .0036, .045, "X", "SensorChrome")
        for i, x in enumerate((-.103, -.073)):
            g.cylinder(path+f"/FootScrew{i}", (x, y+sign*.006, .113), .0026, .002, "Z", "SensorChrome")
        for i, (x,z) in enumerate(((-.140,.141),(-.141,.171),(-.143,.206),
                                   (-.123,.210),(-.124,.268),(-.114,.278),(-.110,.264))):
            g.cylinder(path+f"/Fastener{i}", (x,y+sign*.0044,z), .0032, .002, "Y", "SensorChrome")
        g.cylinder(path+"/PivotWasher", (-.118, y+sign*.0039, .271), .008, .0018, "Y", "SensorAluminium")
        g.cylinder(path+"/PivotBolt", (-.118, y+sign*.0057, .271), .0041, .003, "Y", "SensorChrome")
    g.box(mast+"/LowerCrossTie", (-.136, 0, .146), (.009, .089, .011), "SensorPlyEdge")
    g.box(mast+"/UpperCrossTie", (-.143, 0, .208), (.008, .089, .012), "SensorBirch")
    g.cylinder(mast+"/TiltSpindle", (-.118, 0, .271), .0075, .094, "Y", "SensorChrome")
    for side, s in (("Left", 1), ("Right", -1)):
        # Zinc-coloured tilt links and the transverse clamp connect the mast
        # spindle to the back of the pitched camera carrier.
        arm = [(-.125,.269),(-.123,.305),(-.113,.331),(-.106,.334),
               (-.102,.330),(-.111,.301),(-.111,.270),(-.117,.263)]
        prism(g, mast+"/"+side+"TiltLink", [(x,s*.035-.0025,z) for x,z in arm],
              (0,.005,0), "SensorAluminium")
        g.cylinder(mast+"/"+side+"ClampScrew", (-.112,s*.039,.314), .0038, .005, "Y", "SensorChrome")
    g.box(mast+"/ClampBridge", (-.111, 0, .323), (.018,.074,.009), "SensorAluminium")


def stereo_camera(g, output_dir):
    mount = UsdGeom.Xform.Define(g.stage, "/Robot/front_camera_mount")
    mount.AddTranslateOp().Set(Gf.Vec3d(REAR_AXLE_X + .080, 0, .340))
    mount.AddRotateYOp().Set(20)
    mount.GetPrim().SetDocumentation("Optical midpoint. Positive vehicle-Y pitch aims the lenses down.")
    p = str(mount.GetPath())
    # Generic enclosure proportions and 65 mm stereo baseline are visual estimates.
    g.box(p+"/TiltBackplate", (-.028,0,-.001), (.005,.081,.041), "SensorBirch")
    g.box(p+"/LowerAngle", (-.029,0,-.019), (.013,.073,.005), "SensorAluminium")
    def generic_housing():
        g.box(p+"/Housing", (-.015,0,0), (.022,.093,.030), "SensorBlack")
        g.box(p+"/FrontBezel", (-.0034,0,0), (.002,.090,.026), "SensorGraphite")
        for i in range(14):
            g.box(p+f"/CoolingRib{i:02d}", (-.017,(i-6.5)*.0059,.0158), (.016,.0017,.0016), "SensorBlack")
        for name, y in (("Left", .0325), ("Right", -.0325)):
            g.cylinder(p+"/"+name+"LensRing", (-.0011,y,0), .0084, .003, "X", "SensorBlack")
            g.cylinder(p+"/"+name+"Lens", (0,y,0), .0059, .001, "X", "SensorOpticalGlass")
        for i, y in enumerate((-.042,.042)):
            g.cylinder(p+f"/BezelScrew{i}", (-.0020,y,.0085), .0015, .001, "X", "SensorChrome")
            g.cylinder(p+f"/BackingScrew{i}", (-.0308,y*.78,.013), .0026, .0016, "X", "SensorChrome")

    author_variants(g.stage, mount.GetPrim(), generic_housing, output_dir)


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


def wiring(g):
    p = "/Robot/InstrumentWiring"
    runs = [
        ("CameraUSB", .0024, "SensorCable",
         [(-.102,-.035,.333),(-.095,-.033,.308),(-.088,-.036,.275),(-.081,-.039,.230),
          (-.069,-.037,.199),(-.048,-.031,.175),(-.015,-.024,.156),(.018,-.017,.137),(.036,-.015,.132)]),
        ("LidarData", .0018, "SensorCable",
         [(.173,.017,.122),(.157,.019,.120),(.146,.033,.114),(.112,.042,.115),(.084,.041,.123),(.079,.034,.130)]),
        ("ComputePowerRed", .0022, "SensorWireRed",
         [(-.116,.024,.149),(-.093,.028,.154),(-.072,.028,.154),(-.043,.023,.146),
          (-.018,.018,.135),(.018,.021,.128),(.034,.021,.130)]),
        ("ComputePowerBlack", .0021, "SensorCable",
         [(-.116,.020,.149),(-.094,.024,.150),(-.072,.024,.150),(-.043,.020,.142),
          (-.018,.015,.132),(.018,.018,.125),(.034,.017,.130)]),
    ]
    for name, radius, mat, points in runs:
        for i, (a,b) in enumerate(zip(points, points[1:])):
            g.rod(p+f"/{name}/Segment{i}", a, b, radius, mat)
    g.box(p+"/CameraStrainRelief", (-.103,-.035,.334), (.010,.009,.011), "SensorBlack")
    g.box(p+"/DCConnector", (.036,.019,.131), (.008,.013,.009), "SensorBlack")
    g.rod(p+"/AntennaFoot", (.018,-.049,.109), (.017,-.049,.119), .0038, "SensorBlack")
    g.rod(p+"/AntennaWhip", (.017,-.049,.119), (.011,-.048,.237), .00145, "SensorWhipBlue")
    g.rod(p+"/AntennaCap", (.011,-.048,.237), (.0105,-.048,.247), .00225, "SensorBlack")


def build_instruments(g, output_dir):
    materials(g)
    plywood_mast(g)
    stereo_camera(g, output_dir)
    computer(g)
    lidar(g)
    wiring(g)
