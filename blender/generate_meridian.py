"""Build the original Kessler Meridian in Blender.

Coordinates are specified in metres in Roadframe's X-forward, Y-up system.
Run with blender -b --factory-startup -t 4 --python blender/generate_meridian.py -- --render
"""
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets"
ASSETS.mkdir(exist_ok=True)
RENDER = "--render" in sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else False

bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete(use_global=False)

vehicle = bpy.data.collections.new("Meridian | production surfaces")
bpy.context.scene.collection.children.link(vehicle)
studio = bpy.data.collections.new("Studio | rendering only")
bpy.context.scene.collection.children.link(studio)


def coords(point):
    x, y, z = point
    return (x, -z, y)


def transfer(obj, owner):
    for current in list(obj.users_collection):
        current.objects.unlink(obj)
    owner.objects.link(obj)
    return obj


def shade(name, color, rough=.42, metal=0, alpha=1, emission=0):
    material = bpy.data.materials.new(name)
    material.diffuse_color = (*color, alpha)
    material.use_nodes = True
    node = material.node_tree.nodes.get("Principled BSDF")
    node.inputs["Base Color"].default_value = (*color, 1)
    node.inputs["Metallic"].default_value = metal
    node.inputs["Roughness"].default_value = rough
    node.inputs["Alpha"].default_value = alpha
    node.inputs["Emission Color"].default_value = (*color, 1)
    node.inputs["Emission Strength"].default_value = emission
    return material


paint = shade("Graphite metallic", (.076, .094, .115), .31, .55)
paint.node_tree.nodes.get("Principled BSDF").inputs["Coat Weight"].default_value = .38
paint.node_tree.nodes.get("Principled BSDF").inputs["Coat Roughness"].default_value = .24
rubber = shade("Tyre rubber", (.017, .021, .023), .84)
trim = shade("Satin polymer trim", (.024, .029, .032), .59)
alloy = shade("Machined alloy", (.52, .57, .62), .27, .84)
chrome = shade("Satin brightwork", (.42, .48, .53), .30, .86)
smoke = shade("Thin grey-green safety glass", (.10, .17, .16), .19, .08, .25)
headlamp = shade("Ribbed headlamp lens", (.73, .82, .80), .20, .22, 1, .22)
indicator = shade("Amber reflector", (.66, .22, .033), .27, .12, 1, .1)
signal = shade("Ruby rear lens", (.41, .035, .042), .28, .16, 1, .12)
reverse = shade("Clear rear lens", (.64, .69, .64), .24, .11)
cloth = shade("Graphite woven cloth", (.055, .062, .066), .89)
dash = shade("Moulded soft touch trim", (.032, .038, .042), .67)
gauge = shade("Printed instrument markings", (.77, .81, .78), .60, 0, 1, .12)
plate = shade("Ivory registration plate", (.78, .76, .66), .49)


def mesh(name, vertices, faces, material, smooth=True, thickness=0, bevel=0):
    data = bpy.data.meshes.new(name)
    data.from_pydata([coords(p) for p in vertices], [], faces)
    data.update()
    obj = bpy.data.objects.new(name, data)
    vehicle.objects.link(obj)
    data.materials.append(material)
    for face in data.polygons:
        face.use_smooth = smooth
    if thickness:
        modifier = obj.modifiers.new("Formed sheet thickness", "SOLIDIFY")
        modifier.thickness = thickness
    if bevel:
        modifier = obj.modifiers.new("Edge radii", "BEVEL")
        modifier.width = bevel
        modifier.segments = 3
    return obj


def grid(name, rows, material, thickness=.009, reverse_faces=False):
    count = len(rows[0])
    faces = []
    for i in range(len(rows) - 1):
        for j in range(count - 1):
            q = (i * count + j, (i + 1) * count + j, (i + 1) * count + j + 1, i * count + j + 1)
            faces.append(q[::-1] if reverse_faces else q)
    return mesh(name, [p for row in rows for p in row], faces, material, thickness=thickness)


def pipe(name, points, radius, material, cyclic=False):
    curve = bpy.data.curves.new(name, "CURVE")
    curve.dimensions = "3D"
    curve.resolution_u = 2
    curve.bevel_depth = radius
    curve.bevel_resolution = 2
    path = curve.splines.new("POLY")
    path.points.add(len(points) - 1)
    for target, point in zip(path.points, points):
        target.co = (*coords(point), 1)
    path.use_cyclic_u = cyclic
    obj = bpy.data.objects.new(name, curve)
    vehicle.objects.link(obj)
    curve.materials.append(material)
    return obj


def block(name, location, size, material, bevel=.035, angle=0):
    bpy.ops.mesh.primitive_cube_add(size=1, location=coords(location))
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = (size[0], size[2], size[1])
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.rotation_euler.y = angle
    obj.data.materials.append(material)
    if bevel:
        edge = obj.modifiers.new("Production fillets", "BEVEL")
        edge.width = bevel
        edge.segments = 4
        normals = obj.modifiers.new("Weighted surface normals", "WEIGHTED_NORMAL")
        normals.keep_sharp = True
    return transfer(obj, vehicle)


def ring(name, profile, center, material, axis="wheel", sides=64):
    x, y, z = center
    vertices = []
    for depth, radius in profile:
        for i in range(sides):
            t = math.tau * i / sides
            if axis == "wheel":
                vertices.append((x + math.cos(t) * radius, y + math.sin(t) * radius, z + depth))
            else:
                vertices.append((x + depth, y + math.sin(t) * radius, z + math.cos(t) * radius))
    faces = []
    for k in range(len(profile) - 1):
        for i in range(sides):
            j = (i + 1) % sides
            faces.append((k * sides + i, k * sides + j, (k + 1) * sides + j, (k + 1) * sides + i))
    return mesh(name, vertices, faces, material)


def sampled(x0, x1, spacing=.036):
    steps = max(1, math.ceil((x1 - x0) / spacing))
    return [x0 + (x1 - x0) * i / steps for i in range(steps + 1)]


# x, shoulder height, shoulder half-width, nose taper and side sill height.
stations = [
    (-2.275, .676, .755, .265), (-2.18, .761, .815, .203), (-1.95, .808, .858, .191),
    (-1.40, .813, .873, .181), (-1.04, .812, .867, .178), (-.38, .805, .866, .177),
    (.34, .819, .864, .178), (.85, .826, .857, .181), (1.36, .820, .876, .181),
    (1.83, .787, .862, .183), (2.13, .753, .821, .205), (2.275, .695, .753, .253),
]


def body(x):
    def slope(index, col):
        if index == 0 or index == len(stations) - 1:
            return 0
        p, q, r = stations[index - 1:index + 2]
        left = (q[col] - p[col]) / (q[0] - p[0])
        right = (r[col] - q[col]) / (r[0] - q[0])
        return 2 * left * right / (left + right) if left * right > 0 else 0

    for i, (a, b) in enumerate(zip(stations, stations[1:])):
        if x <= b[0]:
            width = b[0] - a[0]
            t = (x - a[0]) / width
            t2, t3 = t * t, t * t * t
            return [(2 * t3 - 3 * t2 + 1) * a[j] + (t3 - 2 * t2 + t) * width * slope(i, j)
                    + (-2 * t3 + 3 * t2) * b[j] + (t3 - t2) * width * slope(i + 1, j)
                    for j in range(1, 4)]
    return list(stations[-1][1:])

def lower_edge(x):
    _, _, sill = body(x)
    d = min(abs(x - 1.36), abs(x + 1.36))
    if d >= .369:
        return sill
    return max(sill, .318 + math.sqrt(.369 ** 2 - d ** 2))


def shoulder(x, side):
    h, w, _ = body(x)
    return x, h, w * side


def side_strip(name, start, end, side):
    xs = sorted(set(sampled(start, end) +
                    [k for c in (-1.36, 1.36) for k in (c - .369, c - .355, c + .355, c + .369)
                     if start < k < end]))
    rows = []
    for x in xs:
        high, width, _ = body(x)
        low = lower_edge(x)
        row = []
        for i in range(9):
            t = i / 8
            bulge = .026 * math.sin(t * math.pi) - .063 * (1 - t) ** 3
            row.append((x, low + (high - low) * t, (width + bulge) * side))
        rows.append(row)
    return grid(name, rows, paint, .014, side < 0)


def deck(name, a, b, width_scale, lift):
    rows = []
    for x in sampled(a, b, .049):
        h, width, _ = body(x)
        row = []
        for i in range(19):
            lateral = i / 9 - 1
            crown = lift * max(0, 1 - lateral ** 2) + .013 * math.cos(x * 1.25)
            row.append((x, h + crown, lateral * width * width_scale))
        rows.append(row)
    return grid(name, rows, paint, .013)


for suffix, side in [("L", -1), ("R", 1)]:
    for name, x0, x1 in [
        ("Rear quarter", -2.275, -1.19), ("Rear door", -1.183, -.139),
        ("Front door", -.132, .898), ("Front wing", .906, 2.275)
    ]:
        side_strip(name + " " + suffix, x0, x1, side)
    for axle in (-1.36, 1.36):
        arch = []
        for j in range(39):
            a = .08 + (math.pi - .16) * j / 38
            x = axle + .373 * math.cos(a)
            high, width, sill = body(x)
            y = max(sill, .318 + .369 * math.sin(a))
            arch.append((x, min(y + .004, high), side * (width - .056)))
        pipe("Pressed arch return " + suffix, arch, .008, trim)
    belt = []
    for x in sampled(-2.12, 2.13, .08):
        height, width, base = body(x)
        belt.append((x, height - .15, side * (width + .025)))
    pipe("Protective bodyside moulding " + suffix, belt, .017, trim)
    for x in (-1.187, -.135, .902):
        top, width, _ = body(x)
        bottom = lower_edge(x)
        points = []
        for step in range(11):
            t = step / 10
            curve = .026 * math.sin(t * math.pi) - .063 * (1 - t) ** 3
            points.append((x, bottom + (top - bottom) * t, (width + curve - .004) * side))
        pipe("Door aperture seal " + suffix, points, .0037, trim)
    for door in (-.92, .17):
        _, width, _ = body(door)
        block("Flush door handle " + suffix, (door, .724, side * (width + .024)), (.157, .026, .026), trim, .011)
        block("Inset pull " + suffix, (door, .719, side * (width + .039)), (.084, .012, .010), chrome, .004)
    block("Mirror arm " + suffix, (.665, .878, .78 * side), (.105, .043, .21), trim, .018)
    block("Door mirror shell " + suffix, (.65, .916, .903 * side), (.221, .109, .153), paint, .046)
    block("Mirror reflective element " + suffix, (.541, .915, .91 * side), (.012, .069, .104), alloy, .010)
    if side > 0:
        pipe("Fuel door seal", [(-1.72 + .081 * math.cos(i * math.tau / 18),
                                .713 + .055 * math.sin(i * math.tau / 18), .875)
                               for i in range(18)], .003, trim, True)

deck("Bonnet | outer skin", .92, 2.207, .99, .062)
deck("Boot lid | outer skin", -2.189, -1.21, .985, .032)
deck("Rear screen base flange", -1.203, -1.054, .99, .021)
deck("Front cowl panel", .705, .917, .99, .021)

# Three-dimensional curved window openings. The belt-line widens towards the shell.
glass_stations = [
    (-1.205, .815, .707, .778, .825), (-.708, 1.345, .584, .787, .822),
    (-.417, 1.387, .585, .782, .823), (.214, 1.384, .590, .776, .829),
    (.469, 1.345, .575, .756, .832), (.915, .836, .703, .72, .837)
]


def span(a, b, n=13):
    return [tuple(x + (y - x) * i / n for x, y in zip(a, b)) for i in range(n + 1)]


def cross_section(station, fraction):
    x, y, width, _, _ = station
    return (x, y + .023 * (1 - fraction ** 2), width * fraction)


def glazing(name, a, b, material, width=1):
    rows = [[cross_section(s, (j / 9 - 1) * width) for j in range(19)] for s in span(a, b)]
    grid(name, rows, material, .005)
    pipe(name + " upper seal", rows[-1], .012, trim)
    pipe(name + " lower seal", rows[0], .012, trim)


glazing("Rear screen", glass_stations[0], glass_stations[1], smoke)
glazing("Windscreen", glass_stations[-2], glass_stations[-1], smoke)
roof_stations = glass_stations[1:-1]
roof_rows = []
for a, b in zip(roof_stations, roof_stations[1:]):
    roof_rows.extend([[cross_section(s, j / 9 - 1) for j in range(19)] for s in span(a, b, 11)[:-1]])
roof_rows.append([cross_section(roof_stations[-1], j / 9 - 1) for j in range(19)])
grid("Crowned sheet-metal roof", roof_rows, paint, .014)

for suffix, side in [("L", -1), ("R", 1)]:
    def window(s):
        return [(s[0], s[4] + (s[1] - s[4]) * i / 9, side * (s[3] + (s[2] - s[3]) * i / 9))
                for i in range(10)]
    for j, (a, b) in enumerate(zip(glass_stations, glass_stations[1:])):
        rows = [window(s) for s in span(a, b)]
        grid("Door glazing %d %s" % (j, suffix), rows, smoke, .004, side < 0)
        pipe("Window belt seal " + suffix, [row[0] for row in rows], .012, trim)
        pipe("Window roof seal " + suffix, [row[-1] for row in rows], .013, trim)
    for index, width in [(0, .023), (1, .031), (2, .026), (4, .031), (5, .019)]:
        row = window(glass_stations[index])
        pipe("Glazing pillar " + suffix, row, width, paint if index != 2 else trim)
    wiper = [(x, .854 + (x - .81) * -1.05, side * z) for x, z in [( .868, .09), (.835, .26), (.791, .51)]]
    pipe("Windscreen wiper " + suffix, wiper, .008, trim)

# Front and rear bumper lofts follow the curved shoulders instead of planar plates.
for front in (True, False):
    direction = 1 if front else -1
    name = "Front" if front else "Rear"
    rows = []
    for i in range(8):
        t = i / 7
        row = []
        for j in range(35):
            s = j / 17 - 1
            row.append((direction * (2.27 - .127 * abs(s) ** 3 - .048 * (1 - t) ** 2),
                        .245 + .29 * t + .026 * s * s, s * (.79 + .053 * math.sin(t * math.pi))))
        rows.append(row)
    grid(name + " formed bumper fascia", rows, paint, .022, front)
    pipe(name + " bumper rubbing strip",
         [(direction * (2.268 - .126 * abs(s) ** 3), .477 + .017 * s * s, .829 * s)
          for s in [j / 17 - 1 for j in range(35)]], .019, trim)
    block(name + " registration recess", (direction * 2.251, .446, 0), (.043, .13, .38), trim, .014)
    block(name + " plate", (direction * 2.278, .446, 0), (.019, .088, .28), plate, .006)


def backing_panel(front):
    direction = 1 if front else -1
    height = .747 if front else .783
    rows = []
    for k in range(8):
        t = k / 7
        row = []
        for i in range(35):
            u = i / 17 - 1
            depth = 2.192 - .18 * (abs(u) * .94) ** 3 - .05 * t
            row.append((direction * depth, .515 + (height - .515) * t + .008 * u * u, .813 * u))
        rows.append(row)
    grid("Front lamp backing" if front else "Boot vertical fascia", rows,
         trim if front else paint, .029, front)


backing_panel(True)
backing_panel(False)


def lens(name, side, front, low, high, y1, y2, material):
    sign = 1 if front else -1
    x0 = 2.222 if front else 2.216
    rows = []
    for i in range(6):
        y = y1 + (y2 - y1) * i / 5
        row = []
        for j in range(17):
            w = low + (high - low) * j / 16
            x = x0 - .18 * (w / .86) ** 3 - .07 * (y - y1)
            row.append((sign * x, y + .018 * (w / .86) ** 2, side * w))
        rows.append(row)
    return grid(name, rows, material, .028, front != (side > 0))


for suffix, side in [("L", -1), ("R", 1)]:
    lens("Headlamp main " + suffix, side, True, .275, .689, .563, .716, headlamp)
    lens("Front corner marker " + suffix, side, True, .695, .814, .566, .702, indicator)
    for i in range(6):
        z = side * (.33 + .055 * i)
        x = 2.226 - .18 * (abs(z) / .86) ** 3
        pipe("Lens fluting", [(x, .578, z), (x - .011, .695, z)], .0025, chrome)
    lens("Rear tail and stop " + suffix, side, False, .285, .809, .554, .649, signal)
    lens("Rear indicator " + suffix, side, False, .583, .81, .655, .718, indicator)
    lens("Rear reversing lens " + suffix, side, False, .285, .577, .655, .718, reverse)

block("Inset single-opening grille", (2.203, .639, 0), (.060, .161, .537), trim, .028)
pipe("Thin grille surround", [(2.238, .57, -.241), (2.238, .711, -.228), (2.238, .723, .226),
                              (2.238, .568, .239)], .008, chrome, True)
for i in range(7):
    block("Satin horizontal grille louvre", (2.234, .582 + .020 * i, 0), (.018, .007, .46), chrome, .002)
block("Lower cooling intake", (2.236, .376, 0), (.044, .076, .63), trim, .018)
block("Radiator behind grille", (1.976, .487, 0), (.103, .43, 1.10), dash, .024)
for z in (-.249, .249):
    ring("Cooling fan surround", [(0, .162), (.038, .162), (.039, .142), (0, .142), (0, .162)],
         (1.895, .50, z), trim, axis="exhaust", sides=32)

for x, axle in [(-1.36, "rear"), (1.36, "front")]:
    for sign, side in [(-1, "L"), (1, "R")]:
        wheel = f"Wheel {axle} {side}"
        hub = (x, .318, sign * .785)
        ring(wheel + " | tyre",
             [(-.107, .213), (-.11, .272), (-.102, .295), (-.076, .315), (-.051, .318),
              (.051, .318), (.076, .315), (.102, .295), (.110, .272), (.107, .213),
              (-.107, .213)], hub, rubber)
        front = sign * .103
        ring(wheel + " | rim", [(sign * .055, .201), (front, .207), (front + sign * .012, .2),
                                 (front + sign * .012, .184), (sign * .071, .173)],
             hub, alloy)
        ring(wheel + " | hub", [(front - sign * .020, .006), (front - sign * .020, .062),
                                 (front + sign * .010, .064), (front + sign * .011, .002)],
             hub, chrome)
        for k in range(9):
            a = k * math.tau / 9
            shape = []
            for offset, radius in [(-.16, .052), (.21, .053), (.102, .188), (-.063, .190)]:
                t = a + offset
                shape.append((x + radius * math.cos(t), .318 + radius * math.sin(t), sign * .89))
            mesh(wheel + " | radial spoke", shape, [(0, 1, 2, 3)], alloy, thickness=.014, bevel=.004)
        for groove in (-.048, -.016, .016, .048):
            ring(wheel + " | longitudinal tread channel",
                 [(groove - .002, .3181), (groove + .002, .3181)], hub, trim, sides=64)

ring("Single tailpipe", [(0, .037), (-.15, .037), (-.17, .034), (-.17, .028), (-.04, .028)],
     (-2.15, .253, -.59), chrome, axis="exhaust", sides=36)

# The cabin remains populated behind the windows and through the separated door seams.
block("Cabin floor", (-.13, .263, 0), (2.53, .08, 1.48), cloth, .045)
block("Sculpted dashboard", (.684, .762, 0), (.49, .155, 1.42), dash, .074, -.10)
block("Dashboard crash bar", (.61, .653, 0), (.42, .12, 1.40), trim, .034)
block("Rear parcel shelf", (-1.103, .784, 0), (.32, .035, 1.26), cloth, .025)
block("Rear bench cushion", (-.825, .393, 0), (.54, .19, 1.25), cloth, .079)
block("Rear backrest", (-1.077, .617, 0), (.175, .438, 1.24), cloth, .076, -.17)
for z in (-.392, .392):
    tag = "Driver" if z < 0 else "Passenger"
    block(tag + " front bottom", (.12, .388, z), (.51, .152, .50), cloth, .068, -.06)
    block(tag + " front backrest", (-.145, .639, z), (.146, .51, .478), cloth, .066, -.20)
    block(tag + " cloth headrest", (-.202, .951, z), (.120, .157, .225), cloth, .051, -.16)
    block("Rear headrest", (-1.126, .925, z), (.111, .149, .198), cloth, .046, -.12)
    for j in (-1, 1):
        pipe(tag + " upholstery seam", [(.365, .456, z + j * .153), (.16, .469, z + j * .160),
                                         (-.095, .456, z + j * .156)], .003, trim)
    for x in (-.71, .235):
        block("Interior door card", (x, .589, z * 1.96), (.88, .235, .074), dash, .041)
        block("Door armrest", (x, .578, z * 1.81), (.485, .054, .092), cloth, .022)
block("Centre console", (.122, .435, 0), (.994, .30, .235), dash, .044)
block("Cassette radio", (.42, .671, 0), (.064, .064, .196), trim, .012)
block("Radio display", (.384, .682, 0), (.007, .019, .093), shade("Radio LCD", (.24, .32, .15), emission=.15), .003)
for i in range(8):
    block("Air vent slat", (.434, .753, -.11 + i * .031), (.028, .028, .023), trim, .004)
pipe("Five-speed lever", [(.249, .54, 0), (.183, .672, 0)], .012, chrome)
block("Five-speed shift knob", (.179, .675, 0), (.056, .062, .057), trim, .027)
pipe("Handbrake lever", [(-.257, .537, .014), (-.124, .591, .014)], .017, trim)
for z in (-.45, -.36, -.27):
    block("Rubber pedal pad", (.572, .389, z), (.033, .088, .049), trim, .009, .26)
ring("Steering rim", [(0, .141), (.026, .141), (.044, .158), (.03, .178), (0, .181), (-.011, .162), (0, .141)],
     (.437, .784, -.391), trim, axis="column")
block("Steering wheel hub", (.448, .784, -.391), (.052, .094, .23), dash, .028)
for z in (-.46, -.33):
    ring("Analogue instrument surround", [(.027, .061), (0, .061), (0, .005)],
         (.571, .852, z), dash, axis="column", sides=32)
    pipe("Analogue needle", [(.567, .853, z), (.566, .877, z + .024)], .0026, indicator)
    for i in range(11):
        a = .21 + i * math.radians(26)
        pipe("Gauge graduation", [(.566, .852 + r * math.sin(a), z + r * math.cos(a)) for r in (.040, .048)],
             .00125, gauge)
block("Rear-view mirror", (.507, 1.262, 0), (.05, .066, .224), trim, .023)


def text(name, string, position, size, direction):
    curve = bpy.data.curves.new(name, "FONT")
    curve.body = string
    curve.align_x = "CENTER"
    curve.align_y = "CENTER"
    curve.size = size
    curve.extrude = .0007
    obj = bpy.data.objects.new(name, curve)
    vehicle.objects.link(obj)
    obj.location = coords(position)
    obj.rotation_euler = (math.pi / 2, 0, direction * math.pi / 2)
    curve.materials.append(chrome)


text("Manufacturer deck badge", "KESSLER", (-2.227, .748, -.469), .040, -1)
text("Model deck badge", "MERIDIAN 2.5", (-2.225, .743, .464), .031, -1)
text("Grille emblem", "K", (2.248, .645, 0), .068, 1)

# Convert render curves when exporting. Keep their editable sources in the scene.
scene = bpy.context.scene
scene.world.color = (.23, .23, .23)
bpy.ops.mesh.primitive_plane_add(size=200, location=(0, 0, -.006))
ground = transfer(bpy.context.object, studio)
ground.name = "Studio sweep"
ground.data.materials.append(shade("Studio concrete", (.135, .151, .157), .77))


def aim(obj, point):
    obj.rotation_euler = (Vector(coords(point)) - obj.location).to_track_quat("-Z", "Y").to_euler()


def light(name, point, power, size):
    data = bpy.data.lights.new(name, "AREA")
    data.energy = power
    data.shape = "DISK"
    data.size = size
    obj = bpy.data.objects.new(name, data)
    studio.objects.link(obj)
    obj.location = coords(point)
    aim(obj, (0, .57, 0))


light("Long studio key", (1.8, 5.5, -3.5), 1600, 5.5)
light("Rear rim", (-5, 2.7, 2.1), 1250, 4.3)
light("Window fill", (3.8, 3, 4.2), 800, 4)
camera_data = bpy.data.cameras.new("Studio lens")
camera = bpy.data.objects.new("Studio camera", camera_data)
studio.objects.link(camera)
camera_data.lens = 48
scene.camera = camera
camera.location = coords((6.9, 2.85, -6.8))
aim(camera, (0, .69, 0))
scene.render.engine = "CYCLES"
scene.cycles.samples = 32
scene.cycles.use_denoising = False
scene.render.resolution_x = 1250
scene.render.resolution_y = 760
scene.render.resolution_percentage = 100
scene.view_settings.view_transform = "AgX"
bpy.ops.wm.save_as_mainfile(filepath=str(ROOT / "blender" / "meridian.blend"))

# Export separately so the editable Blender file retains its bevels, curves and panel objects.
bpy.ops.object.select_all(action="DESELECT")
for obj in vehicle.objects:
    obj.select_set(True)
bpy.context.view_layer.objects.active = next(iter(vehicle.objects))
bpy.ops.object.convert(target="MESH")
bpy.ops.export_scene.gltf(filepath=str(ASSETS / "meridian.glb"), use_selection=True,
                         export_apply=True, export_yup=True)

if RENDER:
    preview = ROOT / "documentation" / "captures"
    preview.mkdir(exist_ok=True)
    for label, point, focus in [
        ("meridian-front", (6.9, 2.85, -6.8), (0, .69, 0)),
        ("meridian-rear", (-6.9, 2.72, 6.85), (0, .68, 0)),
        ("meridian-cabin", (-.84, 1.15, .10), (.45, .65, -.09)),
    ]:
        if label == "meridian-cabin":
            camera_data.lens = 25
            light("Cabin inspection fill", (-.78, 1.31, .08), 25, .52)
        camera.location = coords(point)
        aim(camera, focus)
        scene.render.filepath = str(preview / (label + ".png"))
        bpy.ops.render.render(write_still=True)
