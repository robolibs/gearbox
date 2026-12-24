"""Extract body-local collider bounds for the nest demonstration."""
import hashlib
import json
import sys
from pathlib import Path
from pxr import Gf, Usd, UsdGeom, UsdPhysics

root = Path(__file__).resolve().parents[2]
output = root / "target/bird-nest/machine-geometry.json"
result = {}
for name, filename in (("kubota", "kubota_tractor.usdz"), ("harrow", "knoche_disc_harrow.usdz")):
    path = root / "assets/machines/usd" / filename
    stage = Usd.Stage.Open(str(path))
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"], useExtentsHint=False)
    transforms = UsdGeom.XformCache()
    bodies, shapes = {}, {}
    for body in stage.Traverse():
        if not body.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        corners, spheres = [], []
        for collider in Usd.PrimRange(body):
            if not collider.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if collider.IsA(UsdGeom.Sphere):
                relative = transforms.GetLocalToWorldTransform(collider) * transforms.GetLocalToWorldTransform(body).GetInverse()
                scale = max(relative.TransformDir(Gf.Vec3d(*axis)).GetLength()
                            for axis in ((1,0,0),(0,1,0),(0,0,1)))
                spheres.append({"center":list(relative.ExtractTranslation()),
                                "radius":UsdGeom.Sphere(collider).GetRadiusAttr().Get()*scale})
            bound = cache.ComputeRelativeBound(collider, body).ComputeAlignedRange()
            if bound.IsEmpty():
                continue
            corners.extend([list(bound.GetCorner(i)) for i in range(8)])
        if corners:
            bodies[str(body.GetPath())] = corners
        if spheres:
            shapes[str(body.GetPath())] = spheres
    result[name] = {"asset":str(path.relative_to(root)), "sha256":hashlib.sha256(path.read_bytes()).hexdigest(), "bodies":bodies, "spheres":shapes}
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text(json.dumps(result, separators=(",", ":")) + "\n")
print(f"NEST_GEOMETRY: {output}; " + ", ".join(f"{k}: {len(v['bodies'])} bodies" for k,v in result.items()))
