"""Rebuild the editable nominal short-course truck using Python with OpenUSD bindings.

Run from any directory. This writes slash.usda beside this script.
"""
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from math import cos, pi, sin, sqrt
from pathlib import Path

from pxr import Gf, Usd, UsdGeom

from model_geometry import ModelGeometry

stage = Usd.Stage.CreateInMemory()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1)
root = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
stage.SetDefaultPrim(root)
root.SetDocumentation("Nominal, uncalibrated 1:10 short-course research truck. +X forward, +Y left, +Z up. Footprint centre is on the ground.")
geometry = ModelGeometry(stage)
material, mesh = geometry.material, geometry.mesh
box, cylinder, rod = geometry.box, geometry.cylinder, geometry.rod


def strips(path, stations, mat):
    """Join parallel section polylines to form a surface."""
    faces = [[a[j], b[j], b[j + 1], a[j + 1]] for a, b in zip(stations, stations[1:])
             for j in range(len(a) - 1)]
    mesh(path, faces, mat)


def interp(x, samples):
    for (x1, y1), (x2, y2) in zip(samples, samples[1:]):
        if x <= x2:
            return y1 + (y2 - y1) * (x - x1) / (x2 - x1)
    return samples[-1][1]


material("PacificBlue", (.016, .125, .34), .24, .23)
material("SafetyOrange", (.91, .135, .015), .17, .25)
material("Ivory", (.86, .85, .71), .12)
material("Window", (.015, .042, .058), .37, .16)
material("Nylon", (.028, .036, .043), .10, .54)
material("Rubber", (.017, .02, .022), 0, .82)
material("Tread", (.031, .036, .037), 0, .74)
material("Alloy", (.39, .45, .47), .72, .31)
material("Bronze", (.54, .29, .09), .65, .29)
material("Lens", (.021, .13, .18), .62, .11)
material("Lamp", (.82, .84, .63), .35, .16)
material("StatusGreen", (.14, .49, .096), .12)
material("TailRed", (.54, .013, .016), .24)

body = "/Robot/Body"
box(body + "/Tub", (0, 0, .055), (.404, .159, .045), "Nylon")
crest = [(-.238, .094), (-.208, .112), (-.16, .122), (-.09, .117), (0, .119),
         (.085, .130), (.16, .132), (.20, .124), (.237, .104)]
widths = [(-.238, .120), (-.209, .142), (-.160, .149), (-.09, .134),
          (.04, .132), (.13, .149), (.182, .149), (.22, .137), (.237, .120)]
xs = sorted({*[x for x, _ in crest], *[x for x, _ in widths],
             *[round(hub + .057 * cos(i*pi/18), 6) for hub in (-.16, .16) for i in range(19)]})
for side, sign in (("Left", 1), ("Right", -1)):
    outer, shoulder = [], []
    for x in xs:
        w, z = interp(x, widths), interp(x, crest)
        arch = min(abs(x - .16), abs(x + .16))
        bottom = .05 + sqrt(max(0, .057**2 - arch**2))
        outer.append([(x, sign*w, bottom), (x, sign*w, z-.006),
                      (x, sign*(w-.009), z)])
        shoulder.append([(x, sign*(w-.009), z), (x, sign*.072, z+.002)])
    strips(body + "/" + side + "ArchPanels", outer, "PacificBlue")
    strips(body + "/" + side + "FenderCrowns", shoulder, "SafetyOrange")
    for index, hub in enumerate((-.16, .16)):
        band = []
        for i in range(23):
            angle = i*pi/22
            x, z = hub + .057*cos(angle), .05 + .057*sin(angle)
            y = sign*(interp(x, widths) + .0006)
            band.append([(x, y, z), (x+.004*cos(angle), y, z+.004*sin(angle))])
        strips(body + f"/{side}ArchTrim{index}", band, "Nylon")
    def side_decal(name, outline, mat):
        mesh(body + "/" + side + name, [[(x, sign*(interp(x, widths)+.001), z)
                                          for x, z in outline]], mat)
    side_decal("SillFlash", [(-.093,.054), (.063,.054), (.097,.085), (.032,.069), (-.089,.060)], "Ivory")
    side_decal("DoorFlash", [(-.068,.069), (.025,.086), (.078,.117), (.042,.116), (-.017,.084)], "SafetyOrange")
    rod(body + "/" + side + "NerfRail", (-.088,sign*.138,.050), (.087,sign*.138,.050), .004, "Nylon")

hood_x = [x for x in xs if x >= .085]
strips(body + "/Hood", [[(x, -.074, interp(x,crest)+.002), (x, .074, interp(x,crest)+.002)]
                        for x in hood_x], "PacificBlue")
for side, sign in (("Left",1), ("Right",-1)):
    strips(body + "/" + side + "HoodFlash",
           [[(x, sign*(.027 + (x-.085)*.16), interp(x,crest)+.0026),
             (x, sign*(.033 + (x-.085)*.24), interp(x,crest)+.0026)] for x in hood_x], "Ivory")
box(body + "/RearLoadDeck", (-.158, 0, .09), (.143,.149,.012), "Nylon")
box(body + "/FrontFascia", (.233,0,.087), (.012,.233,.028), "PacificBlue")
box(body + "/Radiator", (.240,0,.085), (.002,.122,.018), "Nylon")
for i in range(4):
    box(body + f"/GrilleBlade{i}", (.2415,0,.078+i*.0042), (.0018,.108,.0012), "Alloy")
for side, sign in (("Left",1), ("Right",-1)):
    box(body + "/" + side + "LampHousing", (.240,sign*.090,.09), (.003,.047,.016), "Nylon")
    box(body + "/" + side + "Lamp", (.242,sign*.090,.0915), (.002,.040,.009), "Lamp")
    box(body + "/" + side + "TailLamp", (-.240,sign*.10,.085), (.004,.030,.013), "TailRed")
    for name, end in (("Front",1), ("Rear",-1)):
        rod(body + f"/{name}{side}BumperReturn", (end*.245,sign*.104,.061),
            (end*.218,sign*.128,.066), .005, "Nylon")
for name, end in (("Front",1), ("Rear",-1)):
    rod(body + f"/{name}Bumper", (end*.245,-.104,.061), (end*.245,.104,.061), .005, "Nylon")

# Cab silhouette, sloped windscreen and rear glass; windows are inset from the painted pillars.
cab = [( .093,-.093,.119), (.093,.093,.119), (-.097,.093,.116), (-.097,-.093,.116),
       (.034,-.070,.165), (.034,.070,.165), (-.049,.070,.165), (-.049,-.070,.165)]
faces = [[cab[i] for i in idx] for idx in ((0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7),(4,5,6,7))]
mesh(body + "/Cab", faces, "PacificBlue")
def panel(name, ids, u0, u1, v0, v1, offset):
    a,b,c,d = (Gf.Vec3d(*cab[i]) for i in ids)
    def point(u,v): return tuple((1-v)*((1-u)*a+u*b) + v*((1-u)*d+u*c) + Gf.Vec3d(*offset))
    mesh(body + "/" + name, [[point(u0,v0), point(u1,v0), point(u1,v1), point(u0,v1)]], "Window")

panel("Windshield",(0,1,5,4),.043,.957,.075,.90,(.0007,0,.0006))
panel("Backlight",(2,3,7,6),.07,.93,.12,.88,(-.0007,0,.0006))
for side, ids, s in (("Left",(1,2,6,5),1), ("Right",(3,0,4,7),-1)):
    for i,(lo,hi) in enumerate(((.055,.52),(.55,.94))):
        panel(side+f"Window{i}",ids,lo,hi,.095,.90,(0,s*.0008,.0004))

wheel_path = "/Robot/Wheels/FrontLeft"
def tire_point(a, y, r):
    return (r*cos(a), y, r*sin(a))
rings = [(-.022,.027),(-.023,.038),(-.020,.046),(-.015,.048),(.015,.048),
         (.020,.046),(.023,.038),(.022,.027)]
circles = [[tire_point(i*2*pi/40, y,r) for y,r in rings] for i in range(41)]
strips(wheel_path + "/Sidewall", circles, "Rubber")
lugs = []
for i in range(40):
    for hand in (-1,1):
        a = i*2*pi/40
        corners = [(a-.050,hand*.001), (a+.025,hand*.001),
                   (a+.074,hand*.016), (a+.000,hand*.019)]
        base = [tire_point(t,y,.0470) for t,y in corners]
        top = [tire_point(t,y,.050) for t,y in corners]
        lugs.append(top)
        lugs.extend([base[j],base[(j+1)%4],top[(j+1)%4],top[j]] for j in range(4))
mesh(wheel_path + "/ChevronTread", lugs, "Tread")
cylinder(wheel_path + "/Wheel", (0,.001,0), .0275,.043,"Y","Bronze")
cylinder(wheel_path + "/Recess", (0,.0228,0), .0238,.003,"Y","Nylon")
for i in range(8):
    a = i*2*pi/8
    rod(wheel_path + f"/Spoke{i}", tire_point(a,.024,.007),
        tire_point(a+.12,.024,.024), .0027, "Bronze")
cylinder(wheel_path + "/Hub", (0,.024,0), .009,.005,"Y","Alloy")

for axle,x in (("Front",.16), ("Rear",-.16)):
    rod(body + f"/{axle}Axle", (x,-.115,.05), (x,.115,.05), .0065,"Alloy")
    for side,s in (("Left",1), ("Right",-1)):
        path = "/Robot/Wheels/" + axle + side
        wheel = UsdGeom.Xform.Define(stage,path)
        wheel.AddTranslateOp().Set(Gf.Vec3d(x,s*.1235,.05))
        wheel.AddRotateZOp().Set(0 if s==1 else 180)
        if path != wheel_path:
            wheel.GetPrim().GetReferences().AddInternalReference(wheel_path)

# Rear-deck embedded computer: circuit board, cast enclosure, individual
# cooling fins and the two shielded I/O connectors on the aft-facing panel.
jet = "/Robot/JetsonOrin"
box(jet+"/Carrier",(-.160,0,.098),(.093,.075,.004),"StatusGreen")
box(jet+"/Enclosure",(-.160,0,.108),(.089,.071,.016),"Alloy")
box(jet+"/HeatSink",(-.16,0,.119),(.081,.064,.008),"Nylon")
for i in range(11):
    box(jet+f"/Fin{i:02d}",(-.16,(i-5)*.0057,.129),(.078,.0022,.015),"Nylon")
for label,y in (("Ethernet",-.019),("Usb",.010)):
    box(jet+"/"+label,(-.208,y,.111),(.011,.018,.013),"Alloy")
    box(jet+"/"+label+"Opening",(-.214,y,.111),(.001,.014,.008),"Nylon")

lid = UsdGeom.Xform.Define(stage, "/Robot/lidar_link")
lid.AddTranslateOp().Set(Gf.Vec3d(-.015,0,.205))
lidar="/Robot/lidar_link/"
cylinder(lidar+"Pedestal",(0,0,-.032),.022,.022,"Z","Nylon")
cylinder(lidar+"Base",(0,0,-.017),.030,.010,"Z","Alloy")
cylinder(lidar+"ScanWindow",(0,0,-.002),.028,.020,"Z","Window")
cylinder(lidar+"TopCap",(0,0,.010),.031,.005,"Z","Nylon")
cylinder(lidar+"CapInset",(0,0,.0135),.025,.002,"Z","Alloy")
cylinder(lidar+"StatusLight",(.014,0,.015),.002,.001,"Z","StatusGreen")

mount=UsdGeom.Xform.Define(stage,"/Robot/front_camera_mount")
mount.AddTranslateOp().Set(Gf.Vec3d(.12,0,.18))
cam="/Robot/front_camera_mount/"
for side,s in (("Left",1),("Right",-1)):
    box(cam+side+"Bracket",(-.013,s*.029,-.031),(.009,.005,.047),"Alloy")
box(cam+"Body",(-.012,0,0),(.019,.081,.023),"Nylon")
box(cam+"Face",(-.002,0,0),(.002,.078,.019),"Alloy")
for i,y in enumerate((-.028,0,.028)):
    cylinder(cam+f"LensBezel{i}",(-.0008,y,0),.0072,.003,"X","Nylon")
    cylinder(cam+f"LensGlass{i}",(.0007,y,0),.0050,.001,"X","Lens")
optical = UsdGeom.Xform.Define(stage,cam+"front_camera_optical")
optical.AddRotateXYZOp().Set(Gf.Vec3f(-90,0,-90))
camera=UsdGeom.Camera.Define(stage,cam+"front_camera_optical/Camera")
camera.AddRotateXOp().Set(180)
camera.CreateFocalLengthAttr(.29)
camera.CreateHorizontalApertureAttr(.32)
camera.CreateVerticalApertureAttr(.24)
camera.CreateProjectionAttr("perspective")
camera.CreateClippingRangeAttr(Gf.Vec2f(.025, 60))
# OpenUSD camera length attributes are tenths of a stage unit (0.1 m here).
# Therefore .29 denotes 29 mm and .32 by .24 denotes the 32 x 24 mm sensor.
stage.GetRootLayer().Export(str(Path(__file__).with_name("slash.usda")))
