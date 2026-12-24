"""Render finishes and a bicycle workshop. Distances here are in metres."""

import numpy as np


def finishes(A, rig, parts, pieces, origin):
    """Keep the contact meshes and physics bindings. Add a separate visual finish."""
    from pxr import UsdGeom, UsdShade

    anodized = A.mat("OceanBlue", (0.018, 0.172, 0.363), 0.29, 0.44)
    nickel = A.mat("Nickel", (0.71, 0.75, 0.79), 0.27, 0.65)
    base = A.mat("Graphite", (0.072, 0.104, 0.126), 0.39, 0.42)
    rubber = A.mat("Roller", (0.034, 0.042, 0.056), 0.53)
    socket = A.mat("Recess", (0.012, 0.016, 0.023), 0.55)
    copper = A.mat("Tangerine", (0.98, 0.206, 0.025), 0.33, 0.21)
    colors = dict(
        left=anodized,
        right=anodized,
        holder=copper,
        guide=nickel,
        wire=A.mat("Braid", (0.58, 0.62, 0.65), 0.4, 0.39),
        rim=rubber,
        stand=base,
        bench=A.mat("Worktop", (0.32, 0.37, 0.39), 0.64),
    )
    for i, (name, kind, dims) in enumerate(pieces):
        path = f"{rig}/{name}/piece{i}"
        prim = A.stage.GetPrimAtPath(path)
        if name == "guide" and kind == "capsule":
            UsdGeom.Imageable(prim).MakeInvisible()
        elif name == "rim":
            UsdGeom.Imageable(prim).MakeInvisible()
            a, b, radius = dims
            center = np.asarray(origin) + 0.0005 * (np.array(a) + b)
            A.prism(
                path + "_finish",
                center,
                radius * 0.001,
                (b[1] - a[1]) * 0.001,
                rubber,
                n=80,
                axis="Y",
            )
        elif kind == "box":
            # Mill a small chamfer on the visible housing without changing the box collider.
            UsdGeom.Imageable(prim).MakeInvisible()
            pos, size = np.array(dims) * 0.001
            pos += 0 if name in parts else np.asarray(origin)
            bevel = dict(bench=0.004, stand=0.0011).get(name, 0.0005)
            A.box(path + "_finish", pos, size, colors[name], bevel)
        else:
            UsdShade.MaterialBindingAPI(prim).Bind(colors[name])

    swept_tube(A, parts["guide"] + "/OuterTube", nickel)

    # Surface details follow each moving arm in its own frame.
    for name in ("left", "right"):
        for side in (-1, 1):
            path = parts[name] + f"/Pivot{side}"
            for z, radius in [(0.006, 0.0043), (0.1, 0.0033)]:
                if name == "right" and z == 0.1:
                    continue
                p = path + ("Top" if z == 0.1 else "Base")
                A.prism(p, (0, side * 0.004, z), radius, 0.00008, nickel, axis="Y")
                A.prism(
                    p + "Socket",
                    (0, side * 0.00406, z),
                    radius * 0.49,
                    0.00006,
                    socket,
                    n=6,
                    axis="Y",
                )
            A.box(
                path + "Line",
                (0, side * 0.004, 0.042),
                (0.0016, 0.00005, 0.049),
                base,
                0,
            )
            A.box(
                path + "Index",
                (0, side * 0.004, 0.071),
                (0.005, 0.00005, 0.0014),
                nickel,
                0,
            )
    for side in (-1, 1):
        p = parts["holder"] + f"/Pin{side}"
        A.prism(p, (0, side * 0.005, 0), 0.0021, 0.00008, nickel, axis="Y")
        A.prism(
            p + "Socket", (0, side * 0.00506, 0), 0.001, 0.00006, socket, n=6, axis="Y"
        )

    # Printed bands and flush fasteners on the fixed drum and base plate.
    mount = "/World/Cell/StandFinish"
    A.xform(mount, origin)
    for side in (-1, 1):
        p = mount + f"/Drum{side}"
        A.prism(
            p, (-0.004, side * 0.060, -0.043), 0.0165, 0.00012, base, n=64, axis="Y"
        )
        A.prism(
            p + "Hub",
            (-0.004, side * 0.0601, -0.043),
            0.0075,
            0.00012,
            nickel,
            n=48,
            axis="Y",
        )
        A.prism(
            p + "Key",
            (-0.004, side * 0.0602, -0.043),
            0.0036,
            0.00012,
            socket,
            n=6,
            axis="Y",
        )
        for i, y in enumerate((0.044, 0.056)):
            A.prism(
                p + f"Ring{i}",
                (-0.004, side * y, -0.043),
                0.01806,
                0.0017,
                nickel,
                n=80,
                axis="Y",
            )
        for end in (-1, 1):
            h = mount + f"/Bolt{side}_{end}"
            xy = (-0.003 + side * 0.057, end * 0.060)
            A.prism(h, (*xy, -0.126), 0.0049, 0.00009, nickel)
            A.prism(h + "Socket", (*xy, -0.12594), 0.0023, 0.00006, socket, n=6)
        A.box(
            p + "Datum",
            (-0.003, side * 0.067, -0.126),
            (0.081, 0.001, 0.00008),
            copper,
            0,
        )


def room(A, origin):
    """All scenery outside the manipulation area, with no physics APIs."""
    p = "/World/Workshop"
    ink = A.mat("Enamel", (0.033, 0.068, 0.092), 0.48, 0.26)
    blue = A.mat("Teal", (0.027, 0.164, 0.193), 0.42, 0.18)
    wall = A.mat("Plaster", (0.53, 0.59, 0.61), 0.86)
    trim = A.mat("Rail", (0.44, 0.49, 0.54), 0.41, 0.52)
    amber = A.mat("Trim", (0.94, 0.27, 0.046), 0.44)
    A.box(p + "/Floor", (0, 0, -0.016), (7, 7, 0.032), ink)
    A.box(p + "/Rear", (0, 1.39, 1.55), (6, 0.1, 3.1), wall)
    A.box(p + "/Side", (-1.46, 0, 1.55), (0.1, 5, 3.1), wall)
    A.box(p + "/Rail", (0, 1.325, 1.02), (3.2, 0.03, 0.09), blue)
    A.box(p + "/Edge", (0, 1.306, 1.075), (3.2, 0.01, 0.012), amber)
    A.xform(p + "/Bench", (origin[0] - 0.15, origin[1], 0))
    A.box(p + "/Bench/Apron", (0, 0, 0.791), (1.07, 0.93, 0.046), blue)
    for i, x in enumerate((-0.47, 0.47)):
        for j, y in enumerate((-0.4, 0.4)):
            A.box(p + f"/Bench/Leg{i}{j}", (x, y, 0.384), (0.068, 0.068, 0.768), ink)
    for i in range(4):
        path = p + f"/Cabinet{i}"
        x = -1.05 + 0.67 * i
        A.box(path, (x, 1.15, 0.45), (0.66, 0.36, 0.9), ink, 0.005)
        for j in range(4):
            z = 0.183 + 0.202 * j
            A.box(path + f"Front{j}", (x, 0.958, z), (0.64, 0.025, 0.19), blue)
            A.box(path + f"Pull{j}", (x, 0.934, z + 0.054), (0.46, 0.027, 0.025), trim)
    A.box(p + "/Counter", (-0.045, 1.144, 0.92), (2.69, 0.404, 0.04), trim)


def swept_tube(A, path, material):
    """Render the continuous 3 mm tube over the 12-segment collision arc."""
    from pxr import UsdGeom, UsdShade

    ring_size = 40
    points, normals, faces = [], [], []

    def ring(x, z, tilt, cap=0.0):
        # Increasing azimuth crosses the tangent in the outward direction.
        base = len(points)
        tangent = np.array([np.cos(tilt), 0, np.sin(tilt)])
        normal = np.array([-np.sin(tilt), 0, np.cos(tilt)])
        for j in range(ring_size):
            t = j * 2 * np.pi / ring_size
            n = np.cos(cap) * (
                np.array([0, np.cos(t), 0]) + normal * np.sin(t)
            ) + tangent * np.sin(cap)
            points.append(tuple(0.001 * (np.array([x, 0, z]) + 3 * n)))
            normals.append(tuple(n))
            if base:
                u, v = base + j, base + (j + 1) % ring_size
                faces.append([u - ring_size, v - ring_size, v, u])

    for t in np.linspace(0, np.pi / 2, 33):
        ring(6 + 12 * np.sin(t), 12 * (1 - np.cos(t)), t)
    for cap in np.linspace(0, np.pi / 2, 12, endpoint=False):
        ring(18, 33, np.pi / 2, cap)
    pole = len(points)
    points.append((0.018, 0.0, 0.036))
    normals.append((0.0, 0.0, 1.0))
    for j in range(ring_size):
        faces.append(
            [pole - ring_size + j, pole - ring_size + (j + 1) % ring_size, pole]
        )
    mesh = UsdGeom.Mesh.Define(A.stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
    mesh.CreateFaceVertexIndicesAttr([index for face in faces for index in face])
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateNormalsAttr(normals)
    mesh.SetNormalsInterpolation("vertex")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
