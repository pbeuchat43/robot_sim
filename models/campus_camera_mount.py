# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Camera mast and pan head. Fabrication profiles below use millimetres."""
from math import cos, pi, radians, sin

from pxr import Gf, UsdGeom

from campus_chassis import REAR_AXLE_X


OPTICAL_MIDPOINT = (REAR_AXLE_X + .080, 0., .340)
PAN_PIVOT = (-.055, 0., 0.)  # From the optical midpoint to the shaft at neutral yaw.
PITCH = 20.
# Coordinates for the mechanical model are relative to the shaft centre, with
# z = 0 at the underside of the L-bracket. Camera and chassis datums are metres.
BRACKET_BASE_Z = .321
SHAFT_X = OPTICAL_MIDPOINT[0] + PAN_PIVOT[0]
ALUMINIUM = "SensorAluminium"
STEEL = "SensorChrome"
BLACK = "SensorBlack"
WOOD = "SensorBirch"
EDGE = "SensorPlyEdge"


def circle(x, y, radius, n=16):
    return [(x + radius*cos(2*pi*i/n), y + radius*sin(2*pi*i/n)) for i in range(n)]


def rounded_box(x0, y0, x1, y1, r):
    outline = []
    for x, y, start in ((x1-r,y1-r,0), (x0+r,y1-r,90),
                         (x0+r,y0+r,180), (x1-r,y0+r,270)):
        for i in range(5):
            a = radians(start + i*22.5)
            outline.append((x+r*cos(a), y+r*sin(a)))
    return outline


def plate(g, path, perimeter, holes, thickness, place, mat):
    """Extrude a profile with through holes, sewing matching edges at each X station."""
    loops = [[(round(x, 3), round(y, 3)) for x,y in loop] for loop in [perimeter, *holes]]
    edges = [(p,q) for loop in loops for p,q in zip(loop, loop[1:]+loop[:1]) if p[0] != q[0]]
    xs = sorted({x for loop in loops for x,_ in loop})

    def ordinate(edge, x):
        (ax,ay),(bx,by) = edge
        return round(ay + (by-ay)*(x-ax)/(bx-ax), 3)

    # Split both neighbours at all contour vertices along the common seam.
    slices = {x: sorted({ordinate(e,x) for e in edges if min(e[0][0],e[1][0]) <= x
                         <= max(e[0][0],e[1][0])}) for x in xs}
    caps, boundary = [], set()
    for left,right in zip(xs,xs[1:]):
        crossing = sorted((e for e in edges if min(e[0][0],e[1][0]) <= left
                           and right <= max(e[0][0],e[1][0])),
                          key=lambda e: ordinate(e,(left+right)/2))
        for low,high in zip(crossing[::2], crossing[1::2]):
            a,b = ordinate(low,left), ordinate(high,left)
            c,d = ordinate(low,right), ordinate(high,right)
            poly = ([(left,a)] + [(right,y) for y in slices[right] if c <= y <= d]
                    + [(left,y) for y in reversed(slices[left]) if a < y <= b])
            caps.append(poly)
            for p,q in zip(poly, poly[1:]+poly[:1]):
                if (q,p) in boundary:
                    boundary.remove((q,p))
                else:
                    boundary.add((p,q))

    def point(p, h):
        return tuple(mm*.001 for mm in place(*p,h))

    faces = []
    for poly in caps:
        faces.extend(([point(p,0) for p in reversed(poly)], [point(p,thickness) for p in poly]))
    for p,q in sorted(boundary):
        faces.append([point(p,0), point(q,0), point(q,thickness), point(p,thickness)])
    mesh = g.mesh(path, faces, mat)
    mesh.GetPrim().SetCustomDataByKey("cadClosedPlate", True)
    return mesh


def node(g, path, xyz):
    group = UsdGeom.Xform.Define(g.stage, path)
    group.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    return group


def cyl(g, path, x, y, z, r, height, axis, mat):
    return g.cylinder(path, (x*.001,y*.001,z*.001), r*.001,height*.001,axis,mat)


def box(g, path, x,y,z, dx,dy,dz, mat):
    return g.box(path,(x*.001,y*.001,z*.001),(dx*.001,dy*.001,dz*.001),mat)


def xy(z):
    return lambda u,v,h: (u,v,z+h)


def bolt(g,path,x,y,z,axis="Z",radius=3.5,length=2.5):
    # Faceted cap with a recessed-looking dark hex on its exposed end.
    cyl(g,path+"/Head",x,y,z,radius,length,axis,STEEL)
    if axis == "X":
        place = lambda u,v,h: (x-length/2-h,y-u,z+v)
    elif axis == "Y":
        sign = 1 if y >= 0 else -1
        place = lambda u,v,h: (x-sign*u,y+sign*(length/2+h),z+v)
    else:
        place = lambda u,v,h: (x+u,y+v,z+length/2+h)
    plate(g,path+"/Socket",circle(0,0,radius*.46,6),[],.12,place,BLACK)


def mast(g):
    p = "/Robot/CameraMast"
    node(g,p,(SHAFT_X,0,BRACKET_BASE_Z))
    # Side-view outline digitised from the new mast photo. +X points towards the nose.
    profile = [(-46,-196),(-48,-192),(-49,-97),(-48,-88),(-17,-24),
               (-14,-18),(-10,-14),(-4,-12),(3,-12),(9,-14),(14,-18),
               (18,-24),(20,-31),(20,-38),(18,-45),(14,-51),(-3,-87),
               (-6,-96),(-6,-133),(-5,-139),(-3,-143),(28,-162),
               (32,-167),(33,-172),(33,-194),(31,-208),(27,-211),
               (2,-211),(-5,-209),(-28,-197)]
    for label,sgn in (("Left",1), ("Right",-1)):
        side = p+"/"+label
        y = sgn*24.5
        # u = -x keeps the XZ profile's positive normal along +Y.
        for name,offset,width,mat in (("Core",-2.75,5.5,EDGE),("OuterFace",2.75,.25,WOOD),
                                      ("InnerFace",-3.,.25,WOOD)):
            plate(g,side+"/"+name,[(-x,z) for x,z in profile],[circle(0,-33,4.3)],width,
                  lambda u,v,h: (-u,y+offset+h,v),mat)
        for i,(x,z) in enumerate(((11.314,-33),(-11.314,-33),(0,-21.686),(0,-44.314),
                                   (-42,-95),(-16,-95),(-27,-145),(-27,-159),(-27,-173),(23,-176))):
            bolt(g,side+f"/Fixing{i}",x,y+sgn*3.9,z,"Y",3.1,1.8)
        box(g,side+"/FootFlange",29,y+sgn*15,-210.7,36,30,2.6,ALUMINIUM)
        box(g,side+"/FootAngle",23,y+sgn*3.7,-205.0,22,1.4,12.0,ALUMINIUM)
        for i,x in enumerate((20,42)):
            bolt(g,side+f"/DeckScrew{i}",x,y+sgn*26,-208.8,radius=2.8,length=1.2)
    for i,(x,z) in enumerate(((-42,-95),(-16,-95),(-27,-145),(-27,-173))):
        cyl(g,p+f"/CrossSpacer{i}",x,0,z,3.0,43,"Y",ALUMINIUM)

    # goBILDA 3202-0001-2503. Both transverse side pattern mounts anchor
    # the bearing and the lower servo plate to the stationary MDF cheeks.
    fixed = p+"/ServoBlock"
    fixed_prim = UsdGeom.Xform.Define(g.stage,fixed).GetPrim()
    fixed_prim.SetDocumentation("goBILDA 3202-0001-2503 standard ServoBlock with an 8 mm output shaft.")
    for side,sgn in (("Left",1),("Right",-1)):
        for i,x in enumerate((-16,16)):
            box(g,fixed+f"/{side}Post{i}",x,sgn*16,-33,6,6,32,ALUMINIUM)
        holes = [circle(0,0,7)] + [circle(11.314*cos(i*pi/4),11.314*sin(i*pi/4),2) for i in range(8)]
        plate(g,fixed+"/"+side+"PatternMount",circle(0,0,16,32),holes,2.5,
              lambda u,v,h: (-u,sgn*20.25-1.25+h,v-33),ALUMINIUM)
        for x in (-16,16):
            for z in (-49,-17):
                box(g,fixed+f"/{side}Lug{int(x+17)}_{int(-z)}",
                    x,sgn*16,z,7.5,6,5,ALUMINIUM)

    # Pillow block, 32 mm square bolt pattern, with the output bearing in its centre.
    cross = [(20,18),(18,20),(13,20),(3,10),(-3,10),(-13,20),(-18,20),(-20,18),
             (-20,13),(-10,3),(-10,-3),(-20,-13),(-20,-18),(-18,-20),(-13,-20),
             (-3,-10),(3,-10),(13,-20),(18,-20),(20,-18),(20,-13),(10,-3),(10,3),(20,13)]
    plate(g,fixed+"/PillowBlock",cross,[circle(0,0,8)],3,xy(-17),ALUMINIUM)
    plate(g,fixed+"/BearingOuterRace",circle(0,0,9,32),[circle(0,0,4.1,24)],4,xy(-17),STEEL)
    for i,(x,y) in enumerate(((-16,-16),(-16,16),(16,-16),(16,16))):
        bolt(g,fixed+f"/PillowBlockScrew{i}",x,y,-12.5,radius=3.25,length=3.)
    lower_plate = rounded_box(-42,-20,21,20,2)
    opening = rounded_box(-32,-10.1,9,10.1,1)
    plate(g,fixed+"/ServoPlate",lower_plate,[opening],2.5,xy(-51),ALUMINIUM)
    box(g,fixed+"/ServoCase",-11.5,0,-57.5,40,19.8,36,BLACK)
    box(g,fixed+"/ServoFlange",-11.5,0,-52.5,54,21,2.8,BLACK)
    cyl(g,fixed+"/ServoSplineBoss",0,0,-38,8,3,"Z","SensorGraphite")
    for i,x in enumerate((-34,12)):
        for j,y in enumerate((-6,6)):
            bolt(g,fixed+f"/ServoScrew{i}_{j}",x,y,-47.6,radius=2.7,length=1.8)

    # Three stacked laser-cut spacers over the projecting rear of the servo
    # plate. The bottom two clear the case. The top slot exposes the clamp screws.
    shelf = fixed+"/RearSpacerStack"
    lower = [(-42,-18),(-40,-20),(-16,-20),(-14,-18),(-14,-11),(-38.5,-11),
             (-39,-10.5),(-39,10.5),(-38.5,11),(-14,11),(-14,18),(-16,20),
             (-40,20),(-42,18)]
    upper = rounded_box(-42,-20,-14,20,2)
    access = rounded_box(-39,-10.5,-27,10.5,2)
    screws = [circle(-36,y,1.65) for y in (-15,15)]
    nose = [circle(-18,y,2) for y in (-15,15)]
    for i in range(3):
        contour = upper if i == 2 else lower
        holes = screws + nose + ([access] if i == 2 else [])
        z = -48.5 + 5*i
        plate(g,shelf+f"/Layer{i+1}",contour,holes,4.7,xy(z),EDGE)
        plate(g,shelf+f"/Layer{i+1}Face",contour,holes,.3,xy(z+4.7),WOOD)
    for i,y in enumerate((-15,15)):
        bolt(g,shelf+f"/RearScrew{i}",-36,y,-32.45,radius=3.3,length=2.1)


def pan_head(g, mount):
    mount.AddTranslateOp().Set(Gf.Vec3d(*OPTICAL_MIDPOINT))
    mount.AddTranslateOp(opSuffix="panPivot").Set(Gf.Vec3d(*PAN_PIVOT))
    mount.AddRotateZOp(opSuffix="pan").Set(0.)
    mount.AddTranslateOp(opSuffix="panPivot",isInverseOp=True)
    mount.AddRotateYOp().Set(PITCH)
    mount.GetPrim().SetDocumentation(
        "Stereo midpoint, pitched down 20 degrees. Positive pan turns the head left about the vertical servo shaft.")
    p = str(mount.GetPath())+"/PanHardware"
    # Re-express the hardware in the level bearing frame. The bracket stays
    # square to the shaft while the two end spacers set the camera's pitch.
    head = UsdGeom.Xform.Define(g.stage,p)
    head.AddRotateYOp().Set(-PITCH)
    head.AddTranslateOp().Set(Gf.Vec3d(PAN_PIVOT[0],0,BRACKET_BASE_Z-OPTICAL_MIDPOINT[2]))
    cyl(g,p+"/Shaft",0,0,-18,4,36,"Z",STEEL)

    # 1309-0016-0008, 8 mm bore and paired pinch bolts, clocked so the four
    # tapped holes align with the cardinal holes of the bracket.
    hub_outline = [(0,16),(5,15.2),(10,12.9),(12.4,10),(12.8,7.7),
                   (12.2,6.1),(7.3,1.3),(7.3,-1.3),(12.2,-6.1),
                   (12.8,-7.7),(12.4,-10),(10,-12.9),(5,-15.2),(0,-16)]
    hub_outline += [(-x,y) for x,y in reversed(hub_outline[1:-1])]
    angle = pi/4
    outline = [(x*cos(angle)-y*sin(angle),x*sin(angle)+y*cos(angle)) for x,y in hub_outline]
    hole_r = 8*2**.5
    holes = [circle(0,0,4.05,24)] + [circle(hole_r*cos(i*pi/2),hole_r*sin(i*pi/2),1.65) for i in range(4)]
    plate(g,p+"/SonicHub",outline,holes,8,xy(-8),ALUMINIUM)
    plate(g,p+"/HubBoss",circle(0,0,7,24),[circle(0,0,4.05,24)],2,xy(-10),ALUMINIUM)
    for i,sign in enumerate((-1,1)):
        x,y = sign*8.7*cos(angle),sign*8.7*sin(angle)
        g.rod(p+f"/PinchBolt{i}",((x-2.5)*.001,(y+2.5)*.001,-.004),
              ((x+2.5)*.001,(y-2.5)*.001,-.004),.0026,STEEL)
    for i in range(4):
        bolt(g,p+f"/BracketScrew{i}",hole_r*cos(i*pi/2),hole_r*sin(i*pi/2),
             3.7,radius=3.7,length=2.4)
    return p


def camera_adapter(g, p, model):
    """OAK rear mount, or a nominal fit for the other sensor enclosures."""
    # Reversing the bracket for the deeper ZED leaves clearance for its fins.
    sign = -1 if model == "zed-2i" else 1
    part = p+"/RoundEndBracket"
    bracket = UsdGeom.Xform.Define(g.stage,part)
    if sign < 0:
        bracket.AddRotateZOp().Set(180)
    bracket.GetPrim().SetDocumentation("goBILDA 1141-0001-0001 zinc-plated steel L-bracket.")
    pitch_radius = 8*2**.5
    pattern = [circle(0,0,7,24)] + [circle(pitch_radius*cos(i*pi/4),pitch_radius*sin(i*pi/4),2.25)
                                     for i in range(8)]
    # A pair of perpendicular 32 mm wide round-ended leaves joined by the bend.
    # Pattern centres are 24 mm from the outside of the bend on both leaves.
    tip = [(16*cos(i*pi/20),16*sin(i*pi/20)) for i in range(21)]
    outline = [(-16,-19),(16,-19)] + tip
    plate(g,part+"/Foot",outline,pattern,2.5,lambda u,v,h: (-v,u,h),STEEL)
    plate(g,part+"/Upright",outline,pattern,2.5,lambda u,v,h: (21.5+h,u,24+v),STEEL)
    # Quarter-annulus between the tangent lines of the two leaves.
    bend = [(19+r*cos(a*pi/16),5+r*sin(a*pi/16))
            for r,indices in ((5,range(-8,1)),(2.5,range(0,-9,-1))) for a in indices]
    plate(g,part+"/Bend",bend,[],32,lambda u,v,h: (u,16-h,v),STEEL)

    back = 24 if sign>0 else -21.5
    front = back+6
    adapter_holes = [circle(0,0,5.2,20)] + pattern[1:] + [circle(y,0,2.1) for y in (-37.5,37.5)]
    shape = rounded_box(-44,-16,44,16,2)
    for name,start,depth,mat in (("RearFace",0,.3,WOOD),("Core",.3,5.4,EDGE),("FrontFace",5.7,.3,WOOD)):
        plate(g,p+"/MDFAdapter/"+name,shape,adapter_holes,depth,
              lambda u,v,h: (back+start+h,u,24+v),mat)
    # Three locknuts on the photographed upright. Bottom pair on diagonals.
    nut_x = 18.3 if sign > 0 else 24
    for i,(y,z) in enumerate(((0,pitch_radius),(-8,-8),(8,-8))):
        plate(g,part+f"/Locknut{i}",circle(0,0,3.9,6),[circle(0,0,1.8)],3.2,
              lambda u,v,h: (nut_x+h,y+u,24+z+v),STEEL)

    # The OAK enclosure's two rear M4 bosses in the published Luxonis CAD are
    # 75 mm apart, 19.1 mm aft of and 4.764 mm below the optical midpoint.
    # Other sensors have illustrative mounting pads and retain calibrated optics.
    rear_x, z_local = {"d455":(-21.35,-3), "zed-2i":(-34.5,-3)}.get(model,(-19.1,-4.764))
    angle = radians(PITCH)
    lens_height = 1000*(OPTICAL_MIDPOINT[2]-BRACKET_BASE_Z)
    for label,y in (("Left",37.5),("Right",-37.5)):
        support = p+"/"+label+"TiltSpacer"
        # A flat rear on the MDF and an inclined front against the camera.
        contact = [(-1000*PAN_PIVOT[0]+rear_x*cos(angle)+z*sin(angle), lens_height-rear_x*sin(angle)+z*cos(angle))
                   for z in (z_local-6,z_local+6)]
        (x1,z1),(x2,z2) = contact
        plate(g,support+"/Wedge",[(front,z1),(x1,z1),(x2,z2),(front,z2)],[],10,
              lambda u,v,h: (u,y+5-h,v),BLACK)
        cyl(g,support+"/Sleeve",front-3,y,24,2.0,6,"X",BLACK)
        plate(g,support+"/RearPad",rounded_box(-5.5,-11,5.5,11,4),[circle(0,0,2)],3.2,
              lambda u,v,h: (back-3.2+h,y+u,24+v),BLACK)
        bolt(g,support+"/Screw",back-4.3,y,24,"X",3.2,2.2)
