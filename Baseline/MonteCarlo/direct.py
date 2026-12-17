"""Sample common affine movements on a planar STEP solid without explicit PMI.

The experiment constrains every edge length. It samples a subset of the
possible movements and makes no assumption about their probability in production.
"""
import argparse
import csv
import hashlib
import itertools
import json
import math
import re
import time
from pathlib import Path

import numpy as np
import OCP
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import GeomAbs_Plane
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS
from OCP.gp import gp_GTrsf, gp_Mat, gp_XYZ, gp_Pnt, gp_Vec

SEED = 20261201
EDGE_LIMIT_MM = 0.1
ROUND_OFF_MM = 1e-7


def elements(shape, kind):
    items = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, kind, items)
    return [items.FindKey(i) for i in range(1, items.Extent() + 1)]


def length(edge):
    properties = GProp_GProps()
    BRepGProp.LinearProperties_s(edge, properties)
    return properties.Mass()


def xyz(point):
    return np.array([point.X(), point.Y(), point.Z()])


def unit(vector):
    norm = np.linalg.norm(vector)
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("Undefined direction")
    return vector / norm


def normal(face):
    # GTransform can represent the transformed plane by a spline.
    surface = BRepAdaptor_Surface(TopoDS.Face(face))
    point, du, dv = gp_Pnt(), gp_Vec(), gp_Vec()
    surface.D1((surface.FirstUParameter() + surface.LastUParameter()) / 2,
               (surface.FirstVParameter() + surface.LastVParameter()) / 2,
               point, du, dv)
    return unit(np.cross(xyz(du), xyz(dv)))


def distance(a, b):
    extrema = BRepExtrema_DistShapeShape(a, b)
    if not extrema.IsDone() or not extrema.NbSolution() or not math.isfinite(extrema.Value()):
        raise ValueError("OCCT failed to measure a finite distance")
    return extrema.Value()


def normal_angle(a, b):
    return math.atan2(float(np.linalg.norm(np.cross(a, b))), abs(float(np.dot(a, b))))


def transfer(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(f"Cannot read STEP file {path.name}")
    shape = reader.OneShape()
    solids = elements(shape, TopAbs_SOLID)
    if len(solids) != 1 or not BRepCheck_Analyzer(shape).IsValid():
        raise ValueError("Expected one valid solid")
    for kind in (TopAbs_FACE, TopAbs_EDGE):
        if len(elements(shape, kind)) != len(elements(solids[0], kind)):
            raise ValueError("Unexpected geometry outside the solid")
    return shape


def source_planes(path, faces):
    """Match explicit ADVANCED_FACE planes to OCCT faces for this restricted input profile."""
    text = path.read_text(encoding="utf-8-sig")
    # Ignore references and delimiters inside STEP strings and block comments.
    text = re.sub(r"'(?:''|[^'])*'|/\*.*?\*/", "''", text, flags=re.S)
    entities = {int(n): s.strip() for n, s in re.findall(r"#(\d+)\s*=\s*(.*?);", text, re.S)}

    def refs(s):
        return [int(x) for x in re.findall(r"#(\d+)", s)]

    def numbers(s):
        return np.array([float(x) for x in re.findall(
            r"[-+]?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?", s.split(",", 1)[1])])

    controls = r"\b(?:DIMENSIONAL_LOCATION|DIMENSIONAL_SIZE|[A-Z_]*TOLERANCE|ANGULAR_LOCATION)\s*\("
    if re.search(controls, text):
        raise ValueError("Explicit dimensional or tolerance records require a different experiment")

    def mm(index, seen):
        if index in seen:
            raise ValueError("Cyclic length units")
        record = entities[index]
        si = re.search(r"SI_UNIT\s*\(\s*([^,]+),\s*\.METRE\.\s*\)", record)
        if si:
            return {"$": 1000., ".MILLI.": 1., ".CENTI.": 10.}[si[1].strip()]
        conversion = re.search(r"CONVERSION_BASED_UNIT\s*\(\s*[^,]+,\s*#(\d+)\s*\)", record)
        if not conversion:
            raise ValueError("Expected an SI length or conversion-based unit")
        measure = entities[int(conversion[1])]
        factor = re.search(r"LENGTH_MEASURE\s*\(\s*([-+\d.eE]+)", measure)
        if not factor:
            raise ValueError("Missing length conversion factor")
        return float(factor[1]) * mm(refs(measure)[-1], seen | {index})

    contexts = re.findall(r"GLOBAL_UNIT_ASSIGNED_CONTEXT\s*\(\s*\(([^)]*)\)", text)
    units = {mm(i, set()) for context in contexts for i in refs(context)
             if re.search(r"\bLENGTH_UNIT\s*\(", entities[i])}
    if len(units) != 1:
        raise ValueError("A single explicit length scale is required")
    scale = units.pop()
    planes = []
    for face in faces:
        surface = BRepAdaptor_Surface(TopoDS.Face(face))
        if surface.GetType() != GeomAbs_Plane:
            raise ValueError("Expected planar faces only")
        plane = surface.Plane()
        planes.append((xyz(plane.Location()), xyz(plane.Axis().Direction())))

    labels = {}
    for fid, raw in entities.items():
        if not raw.startswith("ADVANCED_FACE"):
            continue
        surface = entities[refs(raw)[-1]]
        if not surface.startswith("PLANE"):
            raise ValueError(f"Face #{fid} requires an explicit plane")
        origin, axis, *_ = refs(entities[refs(surface)[0]])
        p, n = numbers(entities[origin]) * scale, unit(numbers(entities[axis]))
        matches = [i for i, (q, m) in enumerate(planes)
                   if abs(abs(np.dot(n, m)) - 1) < 1e-10 and abs(np.dot(q - p, n)) < ROUND_OFF_MM]
        if len(matches) != 1 or matches[0] in labels:
            raise ValueError(f"Ambiguous or missing plane for STEP face #{fid}")
        labels[matches[0]] = fid
    if len(labels) != len(faces):
        raise ValueError("Not every OCCT face has a unique STEP plane")
    return labels, scale


def validity(shape):
    result = {}
    for label, kind in (("faces", TopAbs_FACE), ("edges", TopAbs_EDGE), ("shells", TopAbs_SHELL)):
        items = elements(shape, kind)
        result[label] = {"total": len(items), "valid": sum(BRepCheck_Analyzer(x).IsValid() for x in items)}
    result["closedShells"] = sum(BRep_Tool.IsClosed_s(s) for s in elements(shape, TopAbs_SHELL))
    return result


def select_pairs(faces, normals):
    """Choose pairs from the nominal solid without consulting any SPARQL answer."""
    def pairs():
        return itertools.combinations(range(len(faces)), 2)

    candidates = ((distance(faces[a], faces[b]), a, b) for a, b in pairs()
                  if abs(np.dot(normals[a], normals[b])) > 1 - 1e-10)
    gap, a, b = max(candidates, default=(0, None, None))
    angle_pair = next(((i, j) for i, j in pairs() if abs(np.dot(normals[i], normals[j])) < .99), None)
    if gap <= 1e-6 or angle_pair is None:
        raise ValueError("Need a separated parallel pair and a nonparallel pair")
    return {"distance": (a, b), "angle": angle_pair}


def perturbations(epsilon, samples, seed):
    yield "nominal", np.zeros((3, 3))
    for i, j, sign in itertools.product(range(3), range(3), (-1, 1)):
        delta = np.zeros((3, 3))
        delta[i, j] = sign * epsilon
        yield f"axis-{i}-{j}-{sign}", delta
    # Uniform in the nine-dimensional ball of matrix entries.
    rng = np.random.default_rng(seed)
    for _ in range(samples):
        delta = rng.normal(size=(3, 3))
        delta *= epsilon * rng.random() ** (1 / 9) / np.linalg.norm(delta, "fro")
        yield "monte-carlo", delta


def measure(shape, faces, edges, lengths, normals, pairs, delta):
    matrix = np.eye(3) + delta
    singular = np.linalg.svd(matrix, compute_uv=False)
    if singular.min() <= 0:
        raise ValueError("Singular transformation")
    transform = gp_GTrsf(gp_Mat(*matrix.flatten().tolist()), gp_XYZ(0, 0, 0))
    operation = BRepBuilderAPI_GTransform(shape, transform, True)
    moved = operation.Shape()
    if not BRepCheck_Analyzer(moved).IsValid():
        raise ValueError("Invalid transformed solid")
    actual = np.array([length(operation.ModifiedShape(edge)) for edge in edges])
    deviation = float(np.max(np.abs(actual - lengths)))
    if not math.isfinite(deviation) or deviation > EDGE_LIMIT_MM + ROUND_OFF_MM:
        raise ValueError(f"Edge length changed by {deviation} mm")

    observations = {}
    angle_error = 0.
    for name, (i, j) in pairs.items():
        first = operation.ModifiedShape(faces[i])
        second = operation.ModifiedShape(faces[j])
        observations[name + "DistanceMm"] = distance(first, second)
        angle = normal_angle(normal(first), normal(second))
        observations[name + "AngleRad"] = angle
        # Independently transform the two original normals by the inverse transpose.
        n = unit(np.linalg.solve(matrix.T, normals[i]))
        m = unit(np.linalg.solve(matrix.T, normals[j]))
        angle_error = max(angle_error, abs(angle - normal_angle(n, m)))

    values = {
        "maxEdgeLengthDeviationMm": deviation,
        "minSingularValue": float(singular.min()),
        "maxSingularValue": float(singular.max()),
        "frobeniusStrain": float(np.linalg.norm(delta, "fro")),
        **observations,
    }
    values.update({f"a{k}": float(v) for k, v in enumerate(matrix.flatten())})
    return moved, values, angle_error


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def simulate(path, out, seed, samples):
    out.mkdir()
    shape = transfer(path)
    faces = elements(shape, TopAbs_FACE)
    edges = elements(shape, TopAbs_EDGE)
    labels, scale = source_planes(path, faces)
    normals = [normal(face) for face in faces]
    lengths = np.array([length(edge) for edge in edges])
    longest = float(lengths.max())
    if not math.isfinite(longest) or longest <= 0:
        raise ValueError("No positive finite maximum edge length")
    epsilon = min(EDGE_LIMIT_MM / longest, .01)
    pairs = select_pairs(faces, normals)
    failures = []
    peak_edge = peak_error = 0.
    smallest_angle = math.inf
    representative = None
    valid = 0
    with (out / "samples.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = None
        for trial, (kind, delta) in enumerate(perturbations(epsilon, samples, seed)):
            try:
                moved, values, error = measure(shape, faces, edges, lengths, normals, pairs, delta)
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                if trial == 0:
                    raise ValueError("Nominal trial failed") from exc
                failures.append({"trial": trial, "kind": kind, "error": str(exc)})
                continue
            row = {"trial": trial, "kind": kind, **values}
            if writer is None:
                writer = csv.DictWriter(stream, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            valid += 1
            peak_edge = max(peak_edge, values["maxEdgeLengthDeviationMm"])
            peak_error = max(peak_error, error)
            if values["angleAngleRad"] < smallest_angle:
                smallest_angle = values["angleAngleRad"]
                representative = (trial, moved)

    # Keep one shape for inspection. This is the smallest observed angle, not a proven extremum.
    index, example = representative
    filename = out / "angle-extreme.stp"
    exporter = STEPControl_Writer()
    if (exporter.Transfer(example, STEPControl_AsIs) != IFSelect_RetDone or
            exporter.Write(str(filename)) != IFSelect_RetDone):
        raise ValueError("Could not export a representative trial")
    reread = transfer(filename)
    info = {
        "model": path.stem,
        "sourceFile": path.name,
        "sourceSha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "sourceLengthScaleToMm": scale,
        "explicitDimensionOrToleranceRecords": 0,
        "nominalValidity": validity(shape),
        "representativePerturbedValidity": validity(reread),
        "edgeCount": len(edges),
        "maxNominalEdgeLengthMm": longest,
        "strainRadius": epsilon,
        "worstCaseLengthChangeBoundMm": epsilon * longest,
        "seed": seed,
        "mcSamples": samples,
        "trials": valid + len(failures),
        "validTrials": valid,
        "failedTrials": failures,
        "maxMeasuredEdgeLengthChangeMm": peak_edge,
        "maxNormalTransformFormulaErrorRad": peak_error,
        "representativeTrial": index,
        "pairs": [{
            "name": name,
            "sourceFaceIds": [labels[i], labels[j]],
            "nominalDistanceMm": distance(faces[i], faces[j]),
            "nominalAngleRad": normal_angle(normals[i], normals[j]),
        } for name, (i, j) in pairs.items()],
    }
    write_json(out / "manifest.json", info)
    print(path.stem, valid, len(failures), peak_edge, flush=True)
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--samples", type=int, default=500)
    args = parser.parse_args()
    if args.samples < 1:
        parser.error("Use a positive sample count")
    if len({path.stem for path in args.inputs}) != len(args.inputs):
        parser.error("Supply distinct model names")
    args.output.mkdir(parents=True, exist_ok=False)
    start = time.monotonic()
    models = [simulate(path, args.output / path.stem, SEED + i, args.samples)
              for i, path in enumerate(args.inputs)]
    write_json(args.output / "manifest.json", {
        "models": models,
        "elapsedSeconds": time.monotonic() - start,
        "ocpVersion": OCP.__version__,
        "numpyVersion": np.__version__,
    })
    if any(model["failedTrials"] for model in models):
        raise SystemExit("Some trials failed. Inspect failedTrials before comparing results.")


if __name__ == "__main__":
    main()
