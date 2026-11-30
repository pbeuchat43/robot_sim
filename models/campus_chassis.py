"""Bodywork, running gear and plywood equipment deck for the open campus truck."""
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from math import cos, pi, sin

from pxr import Gf, UsdGeom


FRONT_AXLE_X = .160
REAR_AXLE_X = -.160
WHEEL_WIDTH = .045
WHEEL_CENTRE_Y = (.290 - WHEEL_WIDTH) / 2
WHEEL_RADIUS = .105 / 2

ROOT = "/Robot/Chassis"
DARK = "ChassisNylon"
BLACK = "ChassisBlack"
STEEL = "ChassisSteel"
SILVER = "ChassisSilver"
RED = "ChassisRed"


def prism(outline, z0, z1):
    """Closed plate extruded from a counterclockwise XY outline."""
    lower = [(x, y, z0) for x, y in outline]
    upper = [(x, y, z1) for x, y in outline]
    return [lower[::-1], upper, *[[lower[i-1], lower[i], upper[i], upper[i-1]]
                                 for i in range(len(outline))]]


def path_rods(g, path, points, radius, material):
    for i, (a, b) in enumerate(zip(points, points[1:])):
        g.rod(f"{path}/Bend{i:02d}", a, b, radius, material)


def ring_point(angle, y, radius):
    return (radius * cos(angle), y, radius * sin(angle))


def turned_ring(profile, sections=40):
    """Closed radial cross-section turned around the wheel's local Y axle."""
    circles = [[ring_point(2 * pi * i / sections, y, r) for y, r in profile]
               for i in range(sections)]
    return [[circles[i][j-1], circles[i][j], circles[(i+1) % sections][j],
             circles[(i+1) % sections][j-1]] for i in range(sections) for j in range(len(profile))]


def tire_lugs():
    """Staggered rows of individually bevelled rubber blocks on the tread and shoulders."""
    faces = []
    for row in range(-2, 3):
        shoulder = abs(row) == 2
        half_length = .0042 if shoulder else .0048
        half_width = .0040 if shoulder else .0039
        clip = .0012
        outline = [(-half_length + clip, -half_width), (half_length, -half_width),
                   (half_length, half_width - clip), (half_length - clip, half_width),
                   (-half_length, half_width), (-half_length, -half_width + clip)]
        for i in range(24):
            a = (i + .5 * (row % 2)) * 2 * pi / 24
            axial = row * .0085
            slope = (.28 if row > 0 else -.28) * (1 if i % 2 else .72)
            corners = []
            crown_radius = WHEEL_RADIUS if not shoulder else .0501
            for radius, scale in ((.0472 if shoulder else .0486, 1.0), (crown_radius, .91)):
                ring = []
                for t, v in outline:
                    t = (t + slope * v) * scale
                    y = axial + v * scale
                    r = radius - (.50 * (abs(y) - abs(axial)) if shoulder else 0)
                    ring.append(ring_point(a + t/r, y, r))
                corners.append(ring)
            base, top = corners
            # Facet the curved crown to its central contact point. Four crown
            # centres lie on the cardinal axes, including the ground contact.
            crown = ring_point(a, axial, crown_radius)
            faces.append(base)
            faces.extend([top[k], top[k-1], crown] for k in range(len(top)))
            faces += [[base[k], base[k-1], top[k-1], top[k]] for k in range(len(base))]
    return faces


def build_wheels(g):
    proto = "/Robot/Wheels/FrontLeft"
    for axle, x in (("Front", FRONT_AXLE_X), ("Rear", REAR_AXLE_X)):
        for side, s in (("Left", 1), ("Right", -1)):
            path = f"/Robot/Wheels/{axle}{side}"
            wheel = UsdGeom.Xform.Define(g.stage, path)
            wheel.AddTranslateOp().Set(Gf.Vec3d(x, s * WHEEL_CENTRE_Y, WHEEL_RADIUS))
            wheel.AddRotateZOp().Set(0 if s == 1 else 180)
            if path != proto:
                wheel.GetPrim().GetReferences().AddInternalReference(proto)

    half_width = WHEEL_WIDTH / 2
    profile = [(-.0200, .0254), (-.0221, .0290), (-half_width, .0365), (-.0213, .0426),
               (-.0185, .0465), (-.0125, .0493), (.0125, .0493), (.0185, .0465),
               (.0213, .0426), (half_width, .0365), (.0221, .0290), (.0200, .0254)]
    g.mesh(proto + "/TireCarcass", turned_ring(profile), "ChassisRubber")
    g.mesh(proto + "/StaggeredKnobs", tire_lugs(), "ChassisTread")
    # Recessed black barrel behind five silver spokes, red anodised outer rim.
    g.cylinder(proto + "/Barrel", (0, -.0045, 0), .0262, .033, "Y", BLACK)
    g.mesh(proto + "/Beadlock",
           turned_ring([(.0105,.0247), (.0125,.0274), (.0183,.0275), (.0200,.0260),
                        (.0200,.0236), (.0183,.0226), (.0165,.0233), (.0115,.0233)]), RED)
    g.mesh(proto + "/RimLip",
           turned_ring([(.0157,.0205), (.0175,.0233), (.0186,.0233),
                        (.0183,.0215), (.0163,.0204)]), SILVER)
    spokes = []
    for index in range(5):
        angle = 2*pi*index/5
        # The broad tapered spokes have a shallow dish toward the axle nut.
        outline = [(.006, -.0035), (.015, -.0038), (.022, -.0050), (.023, -.0034),
                   (.021, .0052), (.016, .0043), (.007, .0035)]
        sides = []
        for offset in (0, .0024):
            sides.append([(r*cos(angle) - t*sin(angle), .0125 + .19*r + offset,
                           r*sin(angle) + t*cos(angle)) for r, t in outline])
        low, high = sides
        spokes += [low, high[::-1]]
        spokes += [[low[k], low[k-1], high[k-1], high[k]] for k in range(len(low))]
    g.mesh(proto + "/FiveSpokeFace", spokes, SILVER)
    g.cylinder(proto + "/AxleBoss", (0,.0155,0), .0085,.0065,"Y",SILVER)
    g.mesh(proto + "/HexNut", turned_ring([(.0175,.002),(.0175,.0048),(.0215,.0048),(.0215,.002)], 6),
           "ChassisBrass")
    g.cylinder(proto + "/AxleTip",(0,.0210,0),.0021,.0025,"Y",STEEL)
    for i in range(8):
        g.cylinder(proto + f"/BeadScrew{i}",ring_point(i*pi/4 + .13,.0201,.0251),
                   .00085,.00065,"Y",STEEL)


def spring(g, path, lower, upper):
    """One continuous closed, round-wire helical spring around the damper rod."""
    bottom, top = Gf.Vec3d(*lower), Gf.Vec3d(*upper)
    direction = (top - bottom).GetNormalized()
    u = Gf.Cross(direction, Gf.Vec3d(1,0,0)).GetNormalized()
    v = Gf.Cross(direction, u)
    turns, segments, sides = 5.5, 55, 6
    rings = []
    for j in range(segments + 1):
        f = j / segments
        angle = 2*pi*turns*f
        outward = u*cos(angle) + v*sin(angle)
        center = bottom + (top-bottom)*f + outward*.0072
        rings.append([tuple(center + .00115 * (outward*cos(2*pi*k/sides) +
                                               direction*sin(2*pi*k/sides))) for k in range(sides)])
    faces = [rings[0], rings[-1][::-1]]
    for a, b in zip(rings, rings[1:]):
        for k in range(sides):
            # Split warped facets explicitly for the editable CAD surface.
            faces.extend(([a[k-1], a[k], b[k]], [a[k-1], b[k], b[k-1]]))
    g.mesh(path, faces, SILVER)


def build_suspension(g):
    for axle, x, offset in (("Front", FRONT_AXLE_X, .008), ("Rear", REAR_AXLE_X, -.008)):
        assembly = ROOT + "/RunningGear/" + axle
        g.box(assembly + "/Differential", (x,0,WHEEL_RADIUS), (.044,.063,.038), BLACK)
        g.rod(assembly + "/TowerBrace", (x+offset,-.064,.090), (x+offset,.064,.090), .004, DARK)
        for side, s in (("Left", 1), ("Right", -1)):
            path = assembly + "/" + side
            lower = (x-offset, s*.096, .036)
            upper = (x+offset, s*.058, .097)
            a, b = Gf.Vec3d(*lower), Gf.Vec3d(*upper)
            along = lambda f: tuple(a + (b-a)*f)
            g.rod(path + "/HalfShaft", (x,s*.031,WHEEL_RADIUS), (x,s*WHEEL_CENTRE_Y,WHEEL_RADIUS), .0028, STEEL)
            for k, dx in enumerate((-.019,.019)):
                g.rod(path + f"/LowerWishbone{k}",(x+dx,s*.032,.036),lower,.0035,DARK)
                g.rod(path + f"/TowerStrut{k}",(x+dx,s*.034,.052),upper,.0036,BLACK)
            g.rod(path + "/HubCarrier", (x,s*.101,WHEEL_RADIUS-.020), (x,s*.102,WHEEL_RADIUS+.020), .0050, DARK)
            g.rod(path + "/UpperLink", (x+.006,s*.041,.068), (x,s*.102,WHEEL_RADIUS+.020), .0028, STEEL)
            g.rod(path + "/Piston", lower, upper, .0024, SILVER)
            g.rod(path + "/DamperCylinder", along(.40), along(.94), .0049, DARK)
            g.rod(path + "/UpperCap", along(.81), along(.97), .0086, BLACK)
            g.rod(path + "/SpringSeat", along(.10), along(.15), .0082, "ChassisIvory")
            spring(g, path + "/CoilSpring", along(.16), along(.81))


def build_tub(g):
    path = ROOT + "/MouldedTub"
    # Flat belly pan with tapered ends. Each side is a thin structural wall,
    # leaving the equipment and wiring visible between the chassis and plywood.
    stations = [(-.201,.030,.047,.061),(-.140,.057,.032,.062),
                (-.099,.077,.031,.071),(-.067,.085,.030,.068),
                (.064,.085,.030,.060),(.104,.072,.032,.065),
                (.148,.052,.035,.059),(.198,.031,.045,.062)]
    floor = [(x,-w+.006) for x,w,_,_ in stations]
    floor += [(x,w-.006) for x,w,_,_ in reversed(stations)]
    g.mesh(path + "/Belly", prism(floor,.031,.036), DARK)
    for name, s in (("Left",1),("Right",-1)):
        sections = []
        for x,w,z0,z1 in stations:
            sections.append([(x,s*(w-.008),z0),(x,s*w,z1),(x,s*(w-.003),z1),
                             (x,s*(w-.012),z0+.003)])
        faces = [sections[0][::-1],sections[-1]]
        for a,b in zip(sections,sections[1:]):
            faces.extend([a[i-1],b[i-1],b[i],a[i]] for i in range(4))
        g.mesh(path + "/" + name + "Wall", faces, DARK)
        guard = [(-.079,s*.077,.046),(-.063,s*.101,.033),(-.047,s*.105,.030),
                 (.043,s*.105,.030),(.062,s*.101,.035),(.076,s*.077,.049)]
        path_rods(g, path + "/" + name + "NerfRail", guard, .0030, BLACK)
        for x in (-.045,.041):
            g.rod(path + f"/{name}GuardStay{'Rear' if x < 0 else 'Front'}",
                  (x,s*.074,.036),(x,s*.105,.030),.0025,BLACK)


def deck_layer(stations, z0, z1):
    """Join the plywood rails and bridges into a single perforated plate."""
    cells = []
    for (xa, wa, ga, bridged), (xb, wb, gb, _) in zip(stations, stations[1:]):
        a, b = [-wa,-ga,ga,wa], [-wb,-gb,gb,wb]
        for j in (range(3) if bridged else (0,2)):
            cells.append([(xa,a[j]),(xb,b[j]),(xb,b[j+1]),(xa,a[j+1])])
    boundary = set()
    faces = []
    for cell in cells:
        faces += [[(x,y,z1) for x,y in cell], [(x,y,z0) for x,y in reversed(cell)]]
        for a, b in zip(cell,cell[1:] + cell[:1]):
            if (b,a) in boundary:
                boundary.remove((b,a))
            else:
                boundary.add((a,b))
    for (xa,ya),(xb,yb) in sorted(boundary):
        faces.append([(xa,ya,z0),(xb,yb,z0),(xb,yb,z1),(xa,ya,z1)])
    return faces


def build_deck(g):
    path = ROOT + "/EquipmentDeck"
    # Each station gives the two rail edges and whether the interval ahead
    # contains a crosspiece. The forward bay and long central window remain open.
    stations = [(-.119,.059,.038,True),(-.112,.066,.040,True),
                (-.100,.066,.040,False),(-.090,.066,.044,False),
                (.036,.063,.044,False),(.049,.063,.038,True),
                (.106,.064,.038,True),(.127,.080,.039,True),(.145,.080,.041,False),
                (.153,.080,.046,False),(.218,.080,.046,False),
                (.227,.080,.041,True),(.234,.080,.039,True),(.240,.074,.037,True)]
    g.mesh(path + "/LaserCutCore", deck_layer(stations,.103,.1076), "ChassisBurntPly")
    g.mesh(path + "/BirchVeneer", deck_layer(stations,.1076,.109), "ChassisBirch")
    for i,x in enumerate((-.108,.058,.137,.232)):
        for label,s in (("Left",1),("Right",-1)):
            y = s*(.054 if x < .1 else .061)
            stem = path + f"/{label}Fixing{i}"
            g.cylinder(stem + "/Standoff", (x,y,.078), .0048,.050,"Z",BLACK)
            g.cylinder(stem + "/Washer", (x,y,.10935), .0035,.0007,"Z",STEEL)
            g.cylinder(stem + "/Cap", (x,y,.11000), .00235,.0010,"Z",SILVER)
    for i,x in enumerate((-.045,.008,.163,.213)):
        for label,s in (("Left",1),("Right",-1)):
            y = s*(.054 if x < .12 else .065)
            g.cylinder(path + f"/{label}Insert{i}",(x,y,.10915),.0017,.00030,"Z",BLACK)


def build_bumpers(g):
    front = ROOT + "/Bumpers/Front"
    for i,z in enumerate((.056,.091)):
        path_rods(g,front + f"/Hoop{i}",[(.190,-.087,z+.006),(.226,-.088,z+.003),
                    (.251,-.070,z),(.255,-.056,z),(.255,.056,z),(.251,.070,z),
                    (.226,.088,z+.003),(.190,.087,z+.006)],.0039,BLACK)
    for i,y in enumerate((-.066,-.033,.033,.066)):
        path_rods(g,front + f"/FaceRib{i}",[(.250,y,.039),(.253,y,.058),(.253,y,.089)],
                  .0030,DARK)
    rear = ROOT + "/Bumpers/Rear"
    for label,s in (("Left",1),("Right",-1)):
        cage = [(-.183,s*.049,.044),(-.242,s*.074,.049),(-.270,s*.094,.066),
                (-.264,s*.095,.079),(-.244,s*.083,.120),(-.232,s*.076,.126),
                (-.208,s*.055,.080),(-.191,s*.050,.060)]
        path_rods(g,rear + "/" + label + "Loop",cage,.0041,BLACK)
        g.rod(rear + "/" + label + "Diagonal",(-.253,s*.085,.061),
              (-.216,s*.061,.100),.0033,DARK)
    for i,(x,y,z) in enumerate(((-.270,.094,.066),(-.263,.094,.078),
                                (-.248,.084,.108),(-.232,.076,.126),(-.222,.066,.101))):
        g.rod(rear + f"/Crossbar{i}",(x,-y,z),(x,y,z),.0041,BLACK)


def build_drivetrain(g):
    path = ROOT + "/Electrics"
    g.box(path + "/DriveBattery",(0,-.018,.058),(.151,.046,.037),BLACK)
    g.box(path + "/BatteryLabel",(.008,-.018,.0770),(.109,.040,.0014),RED)
    g.box(path + "/BatteryLabelStripe",(.008,-.023,.0780),(.084,.0034,.0008),"ChassisIvory")
    for i,x in enumerate((-.052,.048)):
        g.box(path + f"/BatteryStrap{i}",(x,-.018,.060),(.009,.049,.040),DARK)
    g.box(path + "/ReceiverTray",(-.016,.051,.053),(.114,.033,.014),BLACK)
    g.box(path + "/RadioReceiver",(-.018,.050,.065),(.048,.026,.018),DARK)
    for i,x in enumerate((-.086,-.070)):
        g.box(path + f"/IvoryPlug{i}",(x,.060,.078),(.014,.029,.028),"ChassisIvory")
    # Parallel servo leads loop around the tub alongside the pan and receiver.
    for i,mat in enumerate(("ChassisCopper","ChassisIvory",BLACK)):
        d = i*.0021
        cable = [(-.077,.060+d,.078),(-.050,.058+d,.072),(-.003,.053+d,.070),
                 (.023,.058+d,.065),(.052,.065+d,.059),(.058,.071+d,.057),
                 (.048,.074+d,.056),(.015,.069+d,.057),(-.016,.063+d,.071)]
        path_rods(g,path + f"/ServoLead{i}",cable,.00095,mat)
    motor = ROOT + "/RunningGear/Rear/Motor"
    g.cylinder(motor + "/EndBell",(-.195,.037,.064),.0195,.018,"Y",BLACK)
    g.cylinder(motor + "/BrushedCan",(-.195,.059,.064),.0190,.033,"Y",SILVER)
    for i,y in enumerate((.045,.059,.072)):
        g.cylinder(motor + f"/StampedBand{i}",(-.195,y,.064),.0193,.0020,"Y",STEEL)
    g.cylinder(motor + "/Insulator",(-.195,.078,.064),.0165,.005,"Y",BLACK)
    g.cylinder(motor + "/Bearing",(-.195,.081,.064),.0060,.002,"Y","ChassisBrass")
    for i, (offset, mat) in enumerate(((0.0,RED),(.011,"ChassisCopper"))):
        lead = [(-.200+offset,.080,.068),(-.208+offset,.083,.084),(-.196+offset,.084,.096),
                (-.174+offset,.079,.099),(-.146+offset,.070,.087),(-.112+offset,.063,.077)]
        path_rods(g,path + f"/MotorLead{i}",lead,.0021,mat)


def build_chassis(g):
    for name, rgb, metal, roughness in (
        (DARK,(.076,.081,.077),.08,.57), (BLACK,(.021,.023,.024),.07,.48),
        ("ChassisRubber",(.024,.025,.025),0,.82),("ChassisTread",(.041,.042,.041),0,.78),
        (RED,(.55,.038,.015),.36,.31),(SILVER,(.65,.68,.69),.78,.26),
        (STEEL,(.21,.23,.24),.66,.38),("ChassisBrass",(.47,.33,.12),.68,.30),
        ("ChassisBirch",(.71,.49,.24),.01,.58),("ChassisBurntPly",(.21,.113,.040),.01,.67),
        ("ChassisIvory",(.68,.57,.37),.03,.51),("ChassisCopper",(.64,.14,.034),.12,.46)
    ):
        g.material(name,rgb,metal,roughness)
    build_wheels(g)
    build_tub(g)
    build_suspension(g)
    build_bumpers(g)
    build_deck(g)
    build_drivetrain(g)
