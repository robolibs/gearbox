# Bird nest USD variants

Asset: `bin/gearbox/assets/markers/bird_nest.usdz` (standalone package), with the
same root layer available as `bird_nest.usda`. Metres, Z-up, default prim
`/bird_nest`. The bowl and its static recognition collider are shared by all variants.

Two independent variant sets on `/bird_nest` provide 12 combinations:

| Variant set | Choices | Default |
| --- | --- | --- |
| `eggCount` | `eggs_2`, `eggs_3`, `eggs_4`, `eggs_5` | `eggs_4` |
| `arrangement` | `resting`, `scattered`, `mixed` | `resting` |

Each egg has its own speckled shell mesh, tilt and azimuth. Count variants change
the layout and deactivate unused eggs; arrangement variants change rotations and
rest heights. Egg geometry stays shared across selections. All poses rest on the
nest lining at 25 mm, with non-overlapping conservative bounding spheres.

Select variants in a USD viewer, or reference the asset in a layer:

```usda
#usda 1.0
(upAxis = "Z"
 metersPerUnit = 1)
def Xform "nest" (
    prepend references = @bird_nest.usdz@</bird_nest>
    variants = {
        string eggCount = "eggs_5"
        string arrangement = "scattered"
    }
) {}
```

From the repository root:

```sh
oslo make bird-nest-asset
oslo make test-bird-nest-asset
oslo make preview-bird-nest-asset
```

Validation uses the Blender Flatpak's OpenUSD library and checks both files, all
12 combinations, counts, bindings, packaging, egg tilt, height and separation.
The offline preview renders the composed USD meshes to
`target/bird-nest/variants.png`; the numeric report is
`target/bird-nest/validation.json`. Neither recipe launches Gearbox or places assets.
