"""Validate composed nest variants and optionally render their authored meshes."""

import argparse
import itertools
import json
import math
import struct
import sys
import zipfile
from pathlib import Path

import bpy
from mathutils import Matrix, Vector
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


COUNTS = [f"eggs_{n}" for n in range(2, 6)]
ARRANGEMENTS = ["resting", "scattered", "mixed"]


def check_package(asset):
    with asset.open("rb") as raw, zipfile.ZipFile(asset) as archive:
        assert archive.namelist() == ["bird_nest.usda"]
        assert archive.testzip() is None
        assert archive.read("bird_nest.usda") == asset.with_suffix(".usda").read_bytes()
        for info in archive.infolist():
            raw.seek(info.header_offset)
            header = raw.read(30)
            name_size, extra_size = struct.unpack("<HH", header[26:30])
            assert (info.header_offset + 30 + name_size + extra_size) % 64 == 0
            assert info.compress_type == zipfile.ZIP_STORED


def select(stage, count, arrangement):
    root = stage.GetDefaultPrim()
    assert root.GetVariantSet("eggCount").SetVariantSelection(count)
    assert root.GetVariantSet("arrangement").SetVariantSelection(arrangement)


def points_in_world(prim, cache):
    transform = cache.GetLocalToWorldTransform(prim)
    return [transform.Transform(Gf.Vec3d(p)) for p in UsdGeom.Mesh(prim).GetPointsAttr().Get()]


def validate(stage):
    root = stage.GetDefaultPrim()
    assert str(root.GetPath()) == "/bird_nest"
    assert UsdGeom.GetStageUpAxis(stage) == "Z"
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1.0
    assert root.GetAttribute("gearbox:sensor:label").Get() == "bird_nest"
    assert set(root.GetVariantSets().GetNames()) == {"eggCount", "arrangement"}
    assert root.GetVariantSet("eggCount").GetVariantNames() == COUNTS
    assert set(root.GetVariantSet("arrangement").GetVariantNames()) == set(ARRANGEMENTS)
    assert root.GetVariantSet("eggCount").GetVariantSelection() == "eggs_4"
    assert root.GetVariantSet("arrangement").GetVariantSelection() == "resting"
    collider = stage.GetPrimAtPath("/bird_nest/collider")
    assert collider.HasAPI(UsdPhysics.CollisionAPI)
    assert UsdGeom.Imageable(collider).ComputeVisibility() == "invisible"
    assert collider.GetAttribute("radius").Get() == 0.19
    stage.SetEditTarget(stage.GetSessionLayer())
    results = []
    for count, arrangement in itertools.product(COUNTS, ARRANGEMENTS):
        select(stage, count, arrangement)
        cache = UsdGeom.XformCache()
        eggs = stage.GetPrimAtPath("/bird_nest/eggs").GetChildren()
        assert len(eggs) == int(count[-1])
        assert len([p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]) == len(eggs) + 1
        poses, spheres = [], []
        for egg in eggs:
            shell = egg.GetChild("shell")
            geometry = UsdGeom.Mesh(shell)
            assert len(geometry.GetFaceVertexCountsAttr().Get()) == 1820
            assert UsdShade.MaterialBindingAPI(shell).ComputeBoundMaterial()[0]
            matrix = cache.GetLocalToWorldTransform(egg)
            axis = matrix.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
            tilt = math.degrees(math.acos(max(-1, min(1, axis[2]))))
            assert 45 < tilt < 91, (count, arrangement, tilt)
            points = points_in_world(shell, cache)
            bottom, top = min(p[2] for p in points), max(p[2] for p in points)
            assert abs(bottom - 0.025) < 1e-6, (count, arrangement, bottom)
            assert top < 0.105
            assert max(math.hypot(p[0], p[1]) for p in points) < 0.115
            center = matrix.ExtractTranslation()
            radius = max((p - center).GetLength() for p in points)
            spheres.append((center, radius))
            poses.append({"egg": egg.GetName(), "tilt_deg": tilt,
                          "rotation_xyz_deg": list(egg.GetAttribute("xformOp:rotateXYZ").Get()),
                          "center_m": list(center), "bottom_m": bottom, "top_m": top})
        assert len({tuple(p["rotation_xyz_deg"]) for p in poses}) == len(eggs)
        gap = min((a - b).GetLength() - ar - br
                  for (a, ar), (b, br) in itertools.combinations(spheres, 2))
        assert gap > 0, (count, arrangement, "overlapping bounding spheres", gap)
        results.append({"eggCount": count, "arrangement": arrangement,
                        "egg_count": len(eggs), "min_bounding_sphere_gap_m": gap, "eggs": poses})
    return results


def check_references(asset):
    layer = Sdf.Layer.CreateAnonymous("nest-reference.usda")
    assert layer.ImportFromString(f'''#usda 1.0
def Xform "nest" (
    prepend references = @{asset.resolve()}@</bird_nest>
) {{}}
''')
    stage = Usd.Stage.Open(layer)
    root = stage.GetPrimAtPath("/nest")
    for count, arrangement in itertools.product(COUNTS, ARRANGEMENTS):
        assert root.GetVariantSet("eggCount").SetVariantSelection(count)
        assert root.GetVariantSet("arrangement").SetVariantSelection(arrangement)
        eggs = stage.GetPrimAtPath("/nest/eggs").GetChildren()
        assert len(eggs) == int(count[-1])
        for egg in eggs:
            material, _ = UsdShade.MaterialBindingAPI(egg.GetChild("shell")).ComputeBoundMaterial()
            assert str(material.GetPath()) == "/nest/straw_and_shell"


def check_blender_import(asset):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.usd_import(filepath=str(asset))
    shells = [obj for obj in bpy.context.scene.objects if obj.type == "MESH" and obj.name.startswith("shell")]
    assert len(shells) == 4
    for shell in shells:
        assert len(shell.data.polygons) == 1820
        assert shell.data.materials
        axis = shell.matrix_world.to_3x3() @ Vector((0, 0, 1))
        assert 45 < math.degrees(axis.angle(Vector((0, 0, 1)))) < 91


def render(stage, output):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    material = bpy.data.materials.new("USD_displayColor")
    material.use_nodes = True
    nodes = material.node_tree.nodes
    color = nodes.new("ShaderNodeVertexColor")
    color.layer_name = "displayColor"
    surface = nodes.get("Principled BSDF")
    surface.inputs["Roughness"].default_value = 0.82
    material.node_tree.links.new(color.outputs["Color"], surface.inputs["Base Color"])
    meshes = {}
    for row, count in enumerate(COUNTS):
        for col, arrangement in enumerate(ARRANGEMENTS):
            select(stage, count, arrangement)
            cache = UsdGeom.XformCache()
            offset = Vector(((col - 1) * 0.48, (1.5 - row) * 0.52, 0))
            for prim in stage.Traverse():
                if not prim.IsA(UsdGeom.Mesh):
                    continue
                path = str(prim.GetPath())
                if path not in meshes:
                    usd = UsdGeom.Mesh(prim)
                    points = [tuple(p) for p in usd.GetPointsAttr().Get()]
                    indices = list(usd.GetFaceVertexIndicesAttr().Get())
                    sizes = usd.GetFaceVertexCountsAttr().Get()
                    faces, index = [], 0
                    for size in sizes:
                        faces.append(indices[index:index + size])
                        index += size
                    mesh = bpy.data.meshes.new(path)
                    mesh.from_pydata(points, [], faces)
                    mesh.update()
                    mesh.normals_split_custom_set_from_vertices([tuple(n) for n in usd.GetNormalsAttr().Get()])
                    for polygon in mesh.polygons:
                        polygon.use_smooth = True
                    colors = UsdGeom.PrimvarsAPI(prim).GetPrimvar("displayColor").Get()
                    attribute = mesh.color_attributes.new(name="displayColor", type="FLOAT_COLOR", domain="CORNER")
                    rgba = [v for color, size in zip(colors, sizes) for _ in range(size) for v in (*color, 1.0)]
                    attribute.data.foreach_set("color", rgba)
                    mesh.materials.append(material)
                    meshes[path] = mesh
                obj = bpy.data.objects.new(f"{count}_{arrangement}_{path}", meshes[path])
                bpy.context.collection.objects.link(obj)
                transform = cache.GetLocalToWorldTransform(prim)
                obj.matrix_world = Matrix([list(row) for row in transform]).transposed()
                obj.location += offset
            bpy.ops.object.text_add(location=offset + Vector((0, -0.245, 0.005)))
            text = bpy.context.object
            text.data.body = f"{count[-1]} eggs / {arrangement}"
            text.data.align_x = "CENTER"
            text.data.size = 0.029
    bpy.ops.mesh.primitive_plane_add(size=200)
    floor = bpy.context.object
    ground = bpy.data.materials.new("preview_ground")
    ground.diffuse_color = (0.045, 0.055, 0.032, 1)
    ground.use_nodes = True
    floor_surface = ground.node_tree.nodes.get("Principled BSDF")
    floor_surface.inputs["Base Color"].default_value = ground.diffuse_color
    floor_surface.inputs["Roughness"].default_value = 0.95
    floor.data.materials.append(ground)
    bpy.ops.object.camera_add(location=(0, -2.2, 3.7))
    camera = bpy.context.object
    camera.rotation_euler = (Vector((0, 0.03, 0.03)) - camera.location).to_track_quat("-Z", "Y").to_euler()
    camera.data.type = "ORTHO"
    camera.data.ortho_scale = 2.15
    scene = bpy.context.scene
    scene.camera = camera
    for location, power, size in [((0, -1, 3), 240, 2), ((-2, 1, 2), 100, 2)]:
        bpy.ops.object.light_add(type="AREA", location=location)
        light = bpy.context.object
        light.data.energy = power
        light.data.shape = "DISK"
        light.data.size = size
        light.rotation_euler = (-light.location).to_track_quat("-Z", "Y").to_euler()
    scene.world = bpy.data.worlds.new("preview_world")
    scene.world.use_nodes = True
    background = scene.world.node_tree.nodes.get("Background")
    background.inputs["Color"].default_value = (0.2, 0.23, 0.28, 1)
    background.inputs["Strength"].default_value = 0.3
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 32
    scene.render.threads_mode = "FIXED"
    scene.render.threads = 8
    scene.render.resolution_x = 2000
    scene.render.resolution_y = 2400
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = str(output)
    bpy.ops.render.render(write_still=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--asset", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    check_package(args.asset)
    results = {}
    for path in (args.asset, args.asset.with_suffix(".usda")):
        stage = Usd.Stage.Open(str(path))
        assert stage
        results[path.suffix] = validate(stage)
    assert results[".usda"] == results[".usdz"]
    check_references(args.asset)
    check_blender_import(args.asset)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "validation.json").write_text(json.dumps(results, indent=2) + "\n")
    print("NEST_VARIANTS_VALIDATED: 12 combinations in USDA, USDZ and references; Blender import passed", flush=True)
    if args.render:
        render(stage, args.output / "variants.png")


if __name__ == "__main__":
    main()
