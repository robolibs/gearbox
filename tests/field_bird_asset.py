"""Check the portable lapwing package and compare USD skinning with Blender."""
import json
import math
from pathlib import Path
import shutil
import tempfile
import zipfile

import bpy
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdSkel, UsdUtils

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT / "bin/gearbox/assets/animals/lapwing/lapwing.usdz"
OUT = ROOT / "target/bird-nest/lapwing-rebuild"
bpy.ops.wm.open_mainfile(filepath=str(ASSET.with_suffix(".blend")))
rig = bpy.data.objects["Lapwing_Rig"]
for obj in bpy.data.objects:
    if obj.animation_data:
        for driver in obj.animation_data.drivers:
            if driver.data_path=="hide_viewport":
                driver.mute=True
    obj.hide_viewport=False
stage = Usd.Stage.Open(str(ASSET))
root = stage.GetDefaultPrim()
assert root.IsA(UsdSkel.Root)
assert root.HasAPI(UsdPhysics.RigidBodyAPI)
assert root.GetAttribute("physics:kinematicEnabled").Get()
assert stage.GetPrimAtPath("/bird/collider").HasAPI(UsdPhysics.CollisionAPI)
assert root.GetAttribute("gearbox:sensor:label").Get() == "field_bird"
assert UsdGeom.GetStageUpAxis(stage) == "Z"
assert UsdGeom.GetStageMetersPerUnit(stage) == 1
assert stage.GetTimeCodesPerSecond() == 24
motions = root.GetVariantSet("motion")
assert set(motions.GetVariantNames()) == {"idle", "walk", "peck", "flap"}
with zipfile.ZipFile(ASSET) as archive:
    assert archive.testzip() is None
    assert archive.namelist() == ["lapwing.usdc"]
    assert archive.read("lapwing.usdc") == ASSET.with_suffix(".usdc").read_bytes()
with tempfile.TemporaryDirectory() as temporary:
    copied = Path(temporary) / "isolated.usdz"
    shutil.copyfile(ASSET, copied)
    isolated = Usd.Stage.Open(str(copied))
    assert isolated.GetDefaultPrim().IsA(UsdSkel.Root)
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(copied))
    assert not unresolved, unresolved
    assert not assets, assets

skeleton = UsdSkel.Skeleton.Get(stage, "/bird/rig/skeleton")
joints = skeleton.GetJointsAttr().Get()
assert len(joints) == 16
topology = UsdSkel.Topology(joints)
assert topology.Validate()[0]
meshes = []
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    mesh = UsdGeom.Mesh(prim)
    points = mesh.GetPointsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    assert all(math.isfinite(v) for point in points for v in point)
    assert all(0 <= i < len(points) for i in indices)
    assert sum(mesh.GetFaceVertexCountsAttr().Get()) == len(indices)
    color = UsdGeom.PrimvarsAPI(prim).GetPrimvar("displayColor")
    assert color.GetInterpolation() == "vertex"
    assert len(color.Get()) == len(points)
    binding = UsdSkel.BindingAPI(prim)
    ids, weights = binding.GetJointIndicesPrimvar(), binding.GetJointWeightsPrimvar()
    assert ids.GetElementSize() == weights.GetElementSize() == 4
    ids, weights = ids.Get(), weights.Get()
    assert len(ids) == len(weights) == 4 * len(points)
    assert all(0 <= index < len(joints) for index in ids)
    assert all(math.isfinite(weight) and 0 <= weight <= 1 for weight in weights)
    assert all(abs(sum(weights[i:i+4])-1) < 1e-6 for i in range(0,len(weights),4))
    assert binding.GetSkeletonRel().GetTargets() == [skeleton.GetPath()]
    assert len(bpy.data.objects[prim.GetName()].data.vertices) == len(points)
    meshes.append((prim.GetName(), points, ids, weights))
assert len(meshes) == 10

results = []
stage.SetEditTarget(stage.GetSessionLayer())
for motion in ("idle", "walk", "peck", "flap"):
    motions.SetVariantSelection(motion)
    animation = UsdSkel.Animation.Get(stage, "/bird/rig/animations/"+motion)
    assert UsdSkel.BindingAPI(skeleton).GetAnimationSourceRel().GetTargets() == [animation.GetPath()]
    assert animation.GetJointsAttr().Get() == joints
    for side in ("L","R"):
        for kind in ("Layered","Spread"):
            wing = UsdGeom.Imageable(stage.GetPrimAtPath(f"/bird/geometry/{kind}_wing_{side}"))
            visible = (kind=="Spread") == (motion=="flap")
            assert (wing.ComputeVisibility()=="inherited") == visible
    for attribute in (animation.GetTranslationsAttr(), animation.GetRotationsAttr(), animation.GetScalesAttr()):
        assert len(attribute.GetTimeSamples()) == 49
        first, last = attribute.Get(0), attribute.Get(48)
        for a,b in zip(first,last):
            if hasattr(a,"GetReal"):
                a,b=(a.GetReal(),*a.GetImaginary()),(b.GetReal(),*b.GetImaginary())
            assert all(abs(float(x)-float(y))<1e-5 for x,y in zip(a,b))
    assert animation.GetRotationsAttr().Get(0) != animation.GetRotationsAttr().Get(3)
    cache = UsdSkel.Cache()
    cache.Populate(UsdSkel.Root(root), Usd.PrimDefaultPredicate)
    query = cache.GetSkelQuery(skeleton)
    assert query and query.GetAnimQuery()
    rig.animation_data.action = bpy.data.actions[motion]
    error, samples = 0., 0
    heights = []
    for frame in (0,3,12,24):
        bpy.context.scene.frame_set(frame)
        bpy.context.view_layer.update()
        transforms = query.ComputeSkinningTransforms(frame)
        graph = bpy.context.evaluated_depsgraph_get()
        for name, points, indices, weights in meshes:
            obj = bpy.data.objects[name].evaluated_get(graph)
            evaluated = obj.to_mesh()
            for vertex in range(0,len(points),max(1,len(points)//120)):
                point = Gf.Vec3d(0)
                for k in range(4):
                    slot = 4*vertex+k
                    point += transforms[indices[slot]].Transform(Gf.Vec3d(points[vertex])) * weights[slot]
                expected = obj.matrix_world @ evaluated.vertices[vertex].co
                error = max(error,(point-Gf.Vec3d(*expected)).GetLength())
                samples += 1
            if name == "Bill_eyes_and_crest":
                heights.append(dict(frame=frame, bill_min_z=min(v.co.z for v in evaluated.vertices[:576])))
            obj.to_mesh_clear()
    assert error < 2e-6, (motion,error)
    if motion=="peck":
        assert 0 <= heights[2]["bill_min_z"] < .004
    lowest_foot = 1.
    for frame in range(49):
        bpy.context.scene.frame_set(frame)
        bpy.context.view_layer.update()
        if motion!="flap":
            graph=bpy.context.evaluated_depsgraph_get()
            for side in ("L","R"):
                obj=bpy.data.objects[f"Scaled_leg_and_toes_{side}"].evaluated_get(graph)
                evaluated=obj.to_mesh()
                z=min(v.co.z for v in evaluated.vertices)
                assert z>=-.001,(motion,frame,z)
                if motion!="walk":
                    assert z<.002,(motion,frame,z)
                lowest_foot=min(lowest_foot,z)
                obj.to_mesh_clear()
    results.append(dict(motion=motion, compared_vertices=samples, skinning_max_error_m=error,
        bill_heights=heights, foot_min_z=lowest_foot if motion!="flap" else None))

report = dict(portable=True, joints=len(joints), meshes=len(meshes), motions=results)
(OUT / "validation.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps(report))
