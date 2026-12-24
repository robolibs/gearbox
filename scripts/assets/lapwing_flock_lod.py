"""Package the original lapwing rig and motions with lighter flock meshes."""
from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
from pxr import Sdf, Usd, UsdGeom, UsdSkel, UsdUtils

ASSETS = Path(__file__).resolve().parents[2] / "bin/gearbox/assets/animals/lapwing"


def simplify(usd, joint_index):
    original = bpy.data.objects[usd.GetPrim().GetName()]
    original.data.calc_loop_triangles()
    before = len(original.data.loop_triangles)
    if before <= 1500:
        return before,before
    obj = original.copy()
    obj.parent = None
    obj.modifiers.clear()
    obj.hide_viewport = False
    bpy.context.scene.collection.objects.link(obj)
    obj.hide_set(False)
    decimate = obj.modifiers.new("Ground flock mesh", "DECIMATE")
    decimate.ratio = .12 if before > 10000 else .35
    graph = bpy.context.evaluated_depsgraph_get()
    evaluated = obj.evaluated_get(graph)
    mesh = evaluated.to_mesh(preserve_all_data_layers=True,depsgraph=graph)
    mesh.calc_loop_triangles()
    count = len(mesh.loop_triangles)
    usd.GetPointsAttr().Set([tuple(v.co) for v in mesh.vertices])
    usd.GetFaceVertexCountsAttr().Set([3]*count)
    usd.GetFaceVertexIndicesAttr().Set([i for tri in mesh.loop_triangles for i in tri.vertices])
    usd.GetNormalsAttr().Set([tuple(v.normal) for v in mesh.vertices])
    UsdGeom.PrimvarsAPI(usd).GetPrimvar("displayColor").Set([tuple(c.color[:3]) for c in mesh.color_attributes["plumage"].data])
    for subset in UsdGeom.Subset.GetAllGeomSubsets(usd):
        i = int(subset.GetPrim().GetName().removeprefix("material_"))
        subset.GetIndicesAttr().Set([j for j,tri in enumerate(mesh.loop_triangles) if tri.material_index == i])
    indices,weights = [],[]
    joints = [joint_index[g.name.replace(".","_")] for g in obj.vertex_groups]
    for vertex in mesh.vertices:
        pairs = sorted(((joints[g.group],g.weight) for g in vertex.groups if g.weight>0),key=lambda p:-p[1])[:4]
        total = sum(w for _,w in pairs)
        if not total:
            raise RuntimeError(f"missing skin weights in {obj.name}")
        pairs += [(0,0.)]*(4-len(pairs))
        indices.extend(j for j,_ in pairs)
        weights.extend(w/total for _,w in pairs)
    binding = UsdSkel.BindingAPI(usd.GetPrim())
    binding.GetJointIndicesPrimvar().Set(indices)
    binding.GetJointWeightsPrimvar().Set(weights)
    evaluated.to_mesh_clear()
    bpy.data.objects.remove(obj,do_unlink=True)
    return before,count


def main():
    bpy.ops.wm.open_mainfile(filepath=str(ASSETS/"lapwing.blend"))
    source = Sdf.Layer.FindOrOpen(str(ASSETS/"lapwing.usdc"))
    with TemporaryDirectory(dir=ASSETS) as directory:
        path = Path(directory)/"lapwing_flock.usdc"
        layer = Sdf.Layer.CreateNew(str(path))
        layer.TransferContent(source)
        stage = Usd.Stage.Open(layer)
        skeleton = UsdSkel.Skeleton.Get(stage,"/bird/rig/skeleton")
        names = {j.rsplit("/",1)[-1]:i for i,j in enumerate(skeleton.GetJointsAttr().Get())}
        before,after = 0,0
        for prim in list(stage.GetPrimAtPath("/bird/geometry").GetChildren()):
            if prim.IsA(UsdGeom.Mesh):
                old,new = simplify(UsdGeom.Mesh(prim),names)
                before += old
                after += new
        assert 0 < after < before*.4,(before,after)
        layer.Save()
        package = path.with_suffix(".usdz")
        assert UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(path)),str(package))
        packaged = Usd.Stage.Open(str(package))
        root = packaged.GetDefaultPrim()
        for motion in ("walk","peck","flap"):
            assert root.GetVariantSet("motion").SetVariantSelection(motion)
            skel = UsdSkel.Skeleton.Get(packaged,"/bird/rig/skeleton")
            targets = UsdSkel.BindingAPI(skel.GetPrim()).GetAnimationSourceRel().GetTargets()
            assert targets == [Sdf.Path("/bird/rig/animations/"+motion)]
            assert len(UsdSkel.Animation.Get(packaged,targets[0]).GetRotationsAttr().GetTimeSamples()) == 49
        package.replace(ASSETS/package.name)
        print(f"Flock lapwing: {before} → {after} mesh triangles; {ASSETS/package.name}",flush=True)


if __name__ == "__main__":
    main()
