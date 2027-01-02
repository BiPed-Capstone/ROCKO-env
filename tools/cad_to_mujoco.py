#!/usr/bin/env python3
"""Makes the 3D sim's robot shape and mass layout from the team's CAD, and checks them against it.

  python3 -I tools/cad_to_mujoco.py ROCKO_Assembly.STEP            # writes hardware/sim/mujoco/rocko_cad.xml,
                                                                   # prints the <inertial> lines for rocko_robot.xml
  python3 -I tools/cad_to_mujoco.py ROCKO_Assembly.STEP --check    # compares the scene with the CAD, writes nothing
                                                                   # (also needs: pip install mujoco==3.12.0)

Run it when the CAD changes, in a Python environment of its own (the sim does not need these packages):
  python3 -m venv ~/cad-venv
  ~/cad-venv/bin/pip install cadquery-ocp==7.8.1.1.post1    # brings numpy and vtk with it
A 100 MB STEP file takes about two minutes. What the result means: docs/architecture/mujoco-plant.md.

THE CAD HAS SHAPES BUT NO MATERIALS: every mass and density below is a GUESS, not a measurement.
Exit status: 0 = written, or the check agrees   1 = the scene and the CAD differ   2 = could not run
"""

import argparse
import os
import re
import sys

import numpy as np

SCENES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../rocko_env/rocko_env/hardware/sim/mujoco")

# --- GUESSES. Densities in kg/m^3.
PRINT_FILL = 0.5              # how full a printed part is: walls plus infill, as a fraction of solid
PRINTED = 1240 * PRINT_FILL   # PLA
STEEL, BRASS, ALUMINIUM = 7800, 8500, 2700

# Every part in the CAD: the start of its name, the mesh it is drawn in, its weight, and how many triangles it
# may keep. A weight is a density from above, or ("kg", mass of one piece) for a part we can look up or guess whole.
# The first row that fits wins; a part that fits no row stops the script, so nothing is left out in silence.
PARTS = [
    ("Battery_Eco", "battery", ("kg", 1.0), 600),          # 12 V 8 Ah LiFePO4 size; a lead-acid one is about 2.1 kg
    ("5204-", "motors", ("kg", 0.43), 4000),
    ("3601-", "tyre", ("kg", 0.20), 6000),
    ("RASPBERRY_PI_5", "boards", ("kg", 0.05), 3000),
    ("MD10C_R3-Holder", "mounts", PRINTED, 300),
    ("MD10C_R3", "boards", ("kg", 0.04), 1500),
    ("Head Plates", "head", PRINTED, 5000),
    ("Corner Bumper", "bumpers", PRINTED, 500),
    ("Rear Bumper", "bumpers", PRINTED, 500),
    ("Eye White", "eye_whites", PRINTED, 400),
    ("Eye Pupil", "eye_pupils", PRINTED, 300),
    ("Leg Link", "legs", PRINTED, 800),
    ("Inner Shoulder Link", "legs", PRINTED, 800),
    ("Outer Shoulder Link", "legs", PRINTED, 800),
    ("Crank Shoulder Link", "legs", PRINTED, 800),
    ("Upper Shoulder Standoff", "legs", PRINTED, 80),
    ("Coupler Pin Spacer", "legs", PRINTED, 80),
    ("Lower Belt Tensioner", "legs", PRINTED, 200),
    ("Elbow wheel", "pulleys", PRINTED, 400),
    ("31T GT2", "pulleys", PRINTED, 600),
    ("36T GT2", "pulleys", PRINTED, 800),
    ("42T GT2", "pulleys", PRINTED, 800),
    ("HeadCrossBar_Aluminum", "metal", ALUMINIUM, 60),
    ("HeadCrossBar_Tank", "mounts", PRINTED, 300),
    ("Corner Bracket", "mounts", PRINTED, 300),
    ("L Bracket", "mounts", PRINTED, 300),
    ("Rear Bracket", "mounts", PRINTED, 300),
    ("RPLidar_A1-Holder", "mounts", PRINTED, 800),         # only the holder: the lidar itself is not in the CAD
    ("Battery Holder", "mounts", PRINTED, 400),
    ("Bottom_Pi_Mount", "mounts", PRINTED, 300),
    ("Motor Mount Spacer", "mounts", PRINTED, 150),
    ("94180A", "metal", BRASS, 0),                         # inserts: inside other parts, so not drawn
    ("6658K", "metal", BRASS, 60), ("6659K", "metal", BRASS, 60),                                # sleeve bearings
    ("8497A", "metal", STEEL, 300),                                                              # spring plungers
    ("9298", "metal", STEEL, 120),                                                               # shoulder screws
    ("9", "metal", STEEL, 80),                                                                   # screws, nuts, washers
    ("1611-", "metal", STEEL, 60),                                                               # ball bearings
]
MAX_ERROR_MM = 0.5            # how far a triangle may stray from the CAD's curved surface before thinning
SMALLEST_DRAWN_MM3 = 15       # solids smaller than this are not drawn on the circuit boards (chip resistors, pins)

# CAD axes: x = to the robot's left, y = up, z = forward. Sim axes: x = forward, y = left, z = up.
TO_SIM = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)

CHECK_MM = 1.0                # --check: a part's box may differ from the CAD's by this much on any side
CHECK_INERTIA = 0.005         # --check: and the inertia by this fraction


def rule_for(name):
    name = re.sub("^Mirror", "", name)  # SolidWorks' name for the mirrored copy in the right leg
    for prefix, mesh, weight, triangles in PARTS:
        if name.startswith(prefix):
            return mesh, weight, triangles
    raise SystemExit(f"ERROR: no row in PARTS for the CAD part '{name}'")


def read_step(path):
    """Every part as (name, folders it sits in, its shape placed in the assembly)."""
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label, TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

    document = TDocStd_Document(TCollection_ExtendedString("cad"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if int(reader.ReadFile(path)) != 1 or not reader.Transfer(document):  # 1 = IFSelect_RetDone
        raise SystemExit(f"ERROR: could not read {path} as a STEP file")
    parts = []

    def visit(label, location, folders):
        if XCAFDoc_ShapeTool.IsReference_s(label):  # one placed copy of a part or sub-assembly
            location = location.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(label))
            original = TDF_Label()
            XCAFDoc_ShapeTool.GetReferredShape_s(label, original)
            label = original
        attribute = TDataStd_Name()
        found = label.FindAttribute(TDataStd_Name.GetID_s(), attribute)
        name = attribute.Get().ToExtString() if found else "?"
        children = TDF_LabelSequence()
        XCAFDoc_ShapeTool.GetComponents_s(label, children)
        for i in range(1, children.Length() + 1):
            visit(children.Value(i), location, folders + [name])
        if children.Length() == 0:
            parts.append((name, folders, XCAFDoc_ShapeTool.GetShape_s(label).Moved(location)))

    roots = TDF_LabelSequence()
    XCAFDoc_DocumentTool.ShapeTool_s(document.Main()).GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        visit(roots.Value(i), TopLoc_Location(), [])
    return parts


def volume_properties(shape):
    """(volume [mm^3], centre [mm], inertia about the centre for density 1 [mm^5]), from the exact solid."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    properties = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, properties)
    centre, matrix = properties.CentreOfMass(), properties.MatrixOfInertia()
    inertia = np.array([[matrix.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return properties.Mass(), np.array([centre.X(), centre.Y(), centre.Z()]), inertia


def triangles_of(shape, smallest_mm3=0.0):
    """(vertices [mm], triangles), with the vertices that neighbouring faces share merged into one."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    BRepMesh_IncrementalMesh(shape, MAX_ERROR_MM, False, 0.5, True)
    points, faces, count = [], [], 0
    solids = TopExp_Explorer(shape, TopAbs_SOLID)
    while solids.More():
        solid = solids.Current()
        solids.Next()
        if smallest_mm3 and abs(volume_properties(solid)[0]) < smallest_mm3:
            continue
        explorer = TopExp_Explorer(solid, TopAbs_FACE)
        while explorer.More():
            face = TopoDS.Face_s(explorer.Current())
            explorer.Next()
            location = TopLoc_Location()
            mesh = BRep_Tool.Triangulation_s(face, location)
            if mesh is None:
                continue
            move = location.Transformation()
            for i in range(1, mesh.NbNodes() + 1):
                p = mesh.Node(i).Transformed(move)
                points.append((p.X(), p.Y(), p.Z()))
            flip = face.Orientation() == TopAbs_REVERSED
            for i in range(1, mesh.NbTriangles() + 1):
                a, b, c = (count + k - 1 for k in mesh.Triangle(i).Get())
                faces.append((a, c, b) if flip else (a, b, c))
            count += mesh.NbNodes()
    return merge(np.array(points), np.array(faces), 0.001)


def merge(points, faces, grid_mm):
    """Puts the vertices on a grid, merges those that coincide and drops triangles that vanish."""
    points, index = np.unique(np.round(points / grid_mm).astype(np.int64), axis=0, return_inverse=True)
    faces = index.reshape(-1)[faces]
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])]
    used, renumbered = np.unique(faces, return_inverse=True)
    return points[used] * grid_mm, renumbered.reshape(-1, 3)


def thinned(points, faces, keep):
    """The same surface with about `keep` triangles: VTK merges the vertices that matter least first."""
    from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
    from vtkmodules.vtkFiltersCore import vtkQuadricDecimation
    if len(faces) > keep:
        surface, corners, triangles = vtkPolyData(), vtkPoints(), vtkCellArray()
        corners.SetData(numpy_to_vtk(points, deep=True))
        rows = np.column_stack([np.full(len(faces), 3), faces]).astype(np.int64)  # VTK wants the 3 in front
        triangles.SetCells(len(faces), numpy_to_vtkIdTypeArray(rows.ravel(), deep=True))
        surface.SetPoints(corners)
        surface.SetPolys(triangles)
        decimate = vtkQuadricDecimation()
        decimate.SetInputData(surface)
        decimate.SetTargetReduction(1 - keep / len(faces))
        decimate.Update()
        points = vtk_to_numpy(decimate.GetOutput().GetPoints().GetData()).astype(float)
        faces = vtk_to_numpy(decimate.GetOutput().GetPolys().GetData()).reshape(-1, 4)[:, 1:]
    return merge(points, faces, 0.1)


class Body:
    """One thing that moves as a whole: the robot's body, or one wheel. Frame: see Robot."""
    def __init__(self):
        self.mass, self.moment, self.about_origin = 0.0, np.zeros(3), np.zeros((3, 3))  # [kg, kg m, kg m^2]
        self.meshes = {}  # name -> list of (vertices [m], triangles)
        self.boxes = {}   # name -> [lowest corner, highest corner] of the CAD's own surface [m]

    def add_mass(self, mass, centre, inertia):
        self.mass += mass
        self.moment += mass * centre
        self.about_origin += inertia + mass * (centre @ centre * np.eye(3) - np.outer(centre, centre))

    def centre(self):
        return self.moment / self.mass

    def inertia(self):
        """About the centre of mass [kg m^2]."""
        c = self.centre()
        return self.about_origin - self.mass * (c @ c * np.eye(3) - np.outer(c, c))

    def add_mesh(self, name, points, faces, cad_points):
        self.meshes.setdefault(name, []).append((points, faces))
        low, high = self.boxes.get(name, (np.full(3, np.inf), np.full(3, -np.inf)))
        self.boxes[name] = (np.minimum(low, cad_points.min(0)), np.maximum(high, cad_points.max(0)))


def build_robot(step_path, draw=True):
    """The three bodies, and where the wheels are. Body frame: origin in the middle of the axle, sim axes,
    in the pose the CAD is drawn in. Wheel frame: origin in the middle of that wheel."""
    parts = [(name, folders, shape, *volume_properties(shape)) for name, folders, shape in read_step(step_path)]
    hubs = [centre for name, _, _, _, centre, _ in parts if name.startswith("3601-")]
    if len(hubs) != 2:
        raise SystemExit(f"ERROR: expected 2 drive wheels (3601-...) in the CAD, found {len(hubs)}")
    axle = (hubs[0] + hubs[1]) / 2
    half_track = abs(hubs[0][0] - hubs[1][0]) / 2000
    bodies = {"body": Body(), "left_wheel": Body(), "right_wheel": Body()}
    for name, folders, shape, volume, centre, inertia in parts:
        mesh, weight, keep = rule_for(name)
        if any(folder.startswith("Wheel Hub") for folder in folders):  # everything in it turns with the wheel
            which = "left_wheel" if centre[0] > axle[0] else "right_wheel"
            origin = np.array([0, half_track if which == "left_wheel" else -half_track, 0])
            mesh = which + ("" if mesh == "tyre" else "_hub")
        else:
            which, origin = "body", np.zeros(3)
        to_body = lambda points: (points - axle) @ TO_SIM.T / 1000 - origin
        density = weight[1] / (volume * 1e-9) if isinstance(weight, tuple) else weight
        bodies[which].add_mass(
            density * volume * 1e-9, to_body(centre), TO_SIM @ inertia @ TO_SIM.T * density * 1e-15)
        if draw and keep:
            points, faces = triangles_of(shape, SMALLEST_DRAWN_MM3 if mesh == "boards" else 0.0)
            thin_points, thin_faces = thinned(points, faces, keep)
            bodies[which].add_mesh(mesh, to_body(thin_points), thin_faces, to_body(points))
    return bodies, half_track


def balance_lean(body):
    """[rad] how far forward of the CAD's pose the body leans when its centre of mass is above the axle."""
    x, _, z = body.centre()
    return -np.arctan2(x, z)


def inertial(body, lean):
    """The <inertial> line, with the body turned forward by lean: the frame of the sim's base_link."""
    turn = np.array([[np.cos(lean), 0, np.sin(lean)], [0, 1, 0], [-np.sin(lean), 0, np.cos(lean)]])
    centre, i = turn @ body.centre(), turn @ body.inertia() @ turn.T
    full = (i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2])
    return (f'<inertial mass="{body.mass:.3f}" pos="' + " ".join(f"{v + 0:.4f}" for v in centre.round(4)) +
            '" fullinertia="' + " ".join(f"{v:.4g}" for v in full) + '"/>')


def wrapped(values, text, width=116):
    lines, line = [], ""
    for value in values:
        word = text(value)
        if len(line) + 1 + len(word) > width:
            lines.append(line)
            line = ""
        line += (" " if line else "") + word
    return "\n".join(lines + [line])


def write_meshes(bodies, path):
    out = ["<mujoco>",
           "  <!-- MADE BY tools/cad_to_mujoco.py FROM THE TEAM'S CAD. Do not edit: run that again.",
           "       Drawn with no contact and no mass; rocko_robot.xml also uses the head and bumpers' outlines as contact shapes. Each mesh is in its body's",
           "       own frame [m], so it needs no position. The numbers are in here, not in mesh files, because",
           "       the whole scene goes to the viewer as one text. inertia=shell: no mass is worked out from them. -->",
           "  <asset>"]
    for body in bodies.values():
        for name, pieces in sorted(body.meshes.items()):
            points, faces, count = [], [], 0
            for p, f in pieces:
                points.append(p)
                faces.append(f + count)
                count += len(p)
            out.append(f'    <mesh name="{name}" inertia="shell" vertex="')
            number = lambda v: f"{v:.4f}".replace("0.", ".", 1).replace(".0000", "0").replace("-0", "0")
            out.append(wrapped(np.concatenate(points).reshape(-1), number))
            out.append('" face="')
            out.append(wrapped(np.concatenate(faces).reshape(-1), str))
            out.append('"/>')
            print(f"  {name}: {sum(len(f) for _, f in pieces)} triangles")
    out += ["  </asset>", "</mujoco>", ""]
    with open(path, "w", encoding="utf-8") as file:
        file.write("\n".join(out))
    print(f"wrote {os.path.normpath(path)}: {os.path.getsize(path) / 1e6:.2f} MB")


def check(bodies, half_track, lean):
    """Compares the scene MuJoCo builds from the XML files with the CAD. Returns True if they agree."""
    import mujoco
    model = mujoco.MjModel.from_xml_path(os.path.join(SCENES, "flat.xml"))
    data = mujoco.MjData(model)
    data.qpos[:7] = [0, 0, 0, np.cos(-lean / 2), 0, np.sin(-lean / 2), 0]  # lean back into the CAD's pose
    mujoco.mj_forward(model, data)
    agree = True
    for which, body in bodies.items():
        origin = np.array([0, {"body": 0, "left_wheel": half_track, "right_wheel": -half_track}[which], 0])
        for name, (low, high) in sorted(body.boxes.items()):
            mesh = model.mesh(name)
            geom = next(g for g in range(model.ngeom) if model.geom_dataid[g] == mesh.id)
            start, count = mesh.vertadr[0], mesh.vertnum[0]
            points = model.mesh_vert[start:start + count] @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
            worst = 1000 * max(abs(points.min(0) - origin - low).max(), abs(points.max(0) - origin - high).max())
            size = (high - low) * 1000
            good = worst <= CHECK_MM
            agree &= good
            print(f"{'ok   ' if good else 'FAIL '} {name}: CAD box {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm "
                  f"(depth x width x height), every side within {worst:.2f} mm")
        built = model.body("base_link" if which == "body" else which)
        axes = np.zeros(9)
        mujoco.mju_quat2Mat(axes, built.iquat)
        axes = axes.reshape(3, 3)
        found = axes @ np.diag(built.inertia) @ axes.T
        wanted = np.array(re.findall(r'"([^"]*)"', inertial(body, lean if which == "body" else 0))[2].split(), float)
        wanted = np.array([[wanted[0], wanted[3], wanted[4]], [wanted[3], wanted[1], wanted[5]], [wanted[4], wanted[5], wanted[2]]])
        off = abs(found - wanted).max() / wanted.max()
        good = off <= CHECK_INERTIA and abs(built.mass[0] - body.mass) < 0.001
        agree &= good
        print(f"{'ok   ' if good else 'FAIL '} {which}: mass {built.mass[0]:.3f} kg (from the guesses: {body.mass:.3f}), "
              f"inertia within {100 * off:.2f} %")
    return agree


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("step", help="the CAD assembly, a STEP file")
    parser.add_argument("--check", action="store_true", help="compare the scene with the CAD, write nothing")
    args = parser.parse_args()
    bodies, half_track = build_robot(args.step)
    lean = balance_lean(bodies["body"])
    if args.check:
        return 0 if check(bodies, half_track, lean) else 1
    write_meshes(bodies, os.path.join(SCENES, "rocko_cad.xml"))
    x, y, z = bodies["body"].centre() * 1000
    print(f"between the wheels' centres: {2000 * half_track:.1f} mm")
    print(f"centre of mass in the CAD's pose: {x:+.1f} mm forward, {y:+.1f} mm left, {z:.1f} mm above the axle")
    print(f"so it balances {np.degrees(lean):+.2f} deg forward of that pose: <frame euler=\"0 {lean:.4f} 0\">")
    print("for rocko_robot.xml, from the GUESSED weights at the top of this script:")
    print("  base_link    " + inertial(bodies["body"], lean))
    print("  left_wheel   " + inertial(bodies["left_wheel"], 0))
    print("  right_wheel  " + inertial(bodies["right_wheel"], 0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
