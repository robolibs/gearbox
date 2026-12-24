-- Deterministic woven nest mesh and aligned, stored USDZ package.
local output = arg[1] or "bin/gearbox/assets/markers/bird_nest.usdz"
assert(output:match("%.usdz$"), "output must end in .usdz")
local points, normals, colors, counts, indices = {}, {}, {}, {}, {}
local coordinates, total_vertices, total_triangles = {}, 0, 0
local pi, sin, cos = math.pi, math.sin, math.cos
local seed = 7341
local function random()
  seed = (seed * 48271) % 2147483647
  return seed / 2147483647
end
local function vec(v) return ("(%.7f, %.7f, %.7f)"):format(v[1], v[2], v[3]) end
local function vertex(p, n)
  points[#points + 1], normals[#normals + 1] = vec(p), vec(n)
  coordinates[#coordinates + 1] = p
  total_vertices = total_vertices + 1
end
local function face(a, b, c, color)
  counts[#counts + 1] = "3"
  indices[#indices + 1] = ("%d, %d, %d"):format(a, b, c)
  colors[#colors + 1] = vec(color)
  total_triangles = total_triangles + 1
end
local function mesh(name)
  local text = ([[def Mesh "%s" (prepend apiSchemas = ["MaterialBindingAPI"]) {
        rel material:binding = </bird_nest/straw_and_shell>
        uniform token subdivisionScheme = "none"
        bool doubleSided = true
        point3f[] points = [%s]
        normal3f[] normals = [%s] (interpolation = "vertex")
        int[] faceVertexCounts = [%s]
        int[] faceVertexIndices = [%s]
        color3f[] primvars:displayColor = [%s] (interpolation = "uniform")
    }
]]):format(name, table.concat(points,",\n"), table.concat(normals,",\n"),
    table.concat(counts,","), table.concat(indices,",\n"), table.concat(colors,",\n"))
  local vertices = coordinates
  points, normals, colors, counts, indices, coordinates = {}, {}, {}, {}, {}, {}
  return text, vertices
end
local function tube(path, radius, color)
  local base, sides = #points, 6
  for _, p in ipairs(path) do
    local angle = math.atan(p[2], p[1])
    for j = 0, sides - 1 do
      local a = 2 * pi * j / sides
      local n = {cos(a) * cos(angle), cos(a) * sin(angle), sin(a)}
      vertex({p[1] + radius*n[1], p[2] + radius*n[2], p[3] + radius*n[3]}, n)
    end
  end
  for i = 0, #path - 2 do
    for j = 0, sides - 1 do
      local a, b = base + i*sides+j, base + i*sides+(j+1)%sides
      face(a, b+sides, b, color)
      face(a, a+sides, b+sides, color)
    end
  end
end
for i = 1, 210 do
  local phase, arc = random()*2*pi, (0.3 + random()*1.1)*pi
  local height = random()
  local r = 0.105 + 0.071*height + (random()-0.5)*0.015
  local z = 0.019 + 0.080*height
  local color = {0.23+random()*0.32, 0.12+random()*0.20, 0.035+random()*0.09}
  local path = {}
  for j = 0, 24 do
    local a = phase + arc*j/24
    local rr = r + 0.004*sin(a*7+i)
    path[#path+1] = {rr*cos(a), rr*sin(a), z + 0.007*sin(a*5+i)}
  end
  tube(path, 0.0016+random()*0.0016, color)
end
for i = 1, 75 do
  local a, y = random()*2*pi, (random()-0.5)*0.15
  local path = {}
  for j = 0, 12 do
    local x = (j/12-0.5)*0.21
    path[#path+1] = {x*cos(a)-y*sin(a), x*sin(a)+y*cos(a), 0.018+random()*0.008}
  end
  tube(path, 0.0017, {0.35, 0.22, 0.075})
end
local bowl = mesh("woven_grass")
local function egg_surface(center, a, b, expand)
  local taper = 1 - 0.14*cos(b)
  local sx, sy, sz = 0.023*taper, 0.028*taper, 0.037
  local n = {sin(b)*cos(a)/sx, sin(b)*sin(a)/sy, cos(b)/sz}
  local norm = math.sqrt(n[1]^2+n[2]^2+n[3]^2)
  for i = 1, 3 do n[i] = n[i]/norm end
  return {center[1]+sx*sin(b)*cos(a)+expand*n[1],
          center[2]+sy*sin(b)*sin(a)+expand*n[2],
          center[3]+sz*cos(b)+expand*n[3]}, n
end
local eggs, egg_vertices = {}, {}
for k = 1, 5 do
  local center = {0, 0, 0}
  local base, rings, slices = #points, 20, 32
  for i = 0, rings do
    for j = 0, slices - 1 do vertex(egg_surface(center, 2*pi*j/slices, pi*i/rings, 0)) end
  end
  local color = k%2 == 0 and {0.63,0.79,0.76} or {0.86,0.82,0.63}
  for i = 0, rings - 1 do
    for j = 0, slices - 1 do
      local a, b = base+i*slices+j, base+i*slices+(j+1)%slices
      face(a,a+slices,b,color)
      face(b,a+slices,b+slices,color)
    end
  end
  for _ = 1, 90 do
    local a, b, r = random()*2*pi, 0.15+random()*2.8, 0.015+random()*0.055
    local start = #points
    vertex(egg_surface(center,a,b,0.00015))
    for j = 0, 6 do
      local t = j*2*pi/6
      vertex(egg_surface(center,a+r*cos(t)/math.max(0.2,sin(b)),b+r*sin(t),0.00018))
    end
    for j = 1, 6 do face(start,start+j+1,start+j,{0.19,0.12,0.065}) end
  end
  local shell, vertices = mesh("shell")
  egg_vertices[k] = vertices
  eggs[k] = ([[def Xform "egg_%02d" {
        uniform token[] xformOpOrder = ["xformOp:translate:layout", "xformOp:translate:rest", "xformOp:rotateXYZ"]
        %s
    }
]]):format(k, shell)
end
local counts_variant = {'variantSet "eggCount" = {'}
local radii = {[2]=0.043, [3]=0.051, [4]=0.062, [5]=0.074}
for count = 2, 5 do
  local variant = {('"eggs_%d" {\n    over "eggs" {'):format(count)}
  for k = 1, 5 do
    local angle = 2*pi*(k-1)/count + 0.28
    local r = radii[count] + (k%2 == 0 and 0.001 or -0.001)
    variant[#variant+1] = ([[over "egg_%02d" (active = %s) {
        double3 xformOp:translate:layout = %s
    }]]):format(k, k<=count and "true" or "false", vec({r*cos(angle), r*sin(angle), 0}))
  end
  variant[#variant+1] = "}\n}"
  counts_variant[#counts_variant+1] = table.concat(variant,"\n")
end
counts_variant[#counts_variant+1] = "}"
local arrangements = {
  {name="resting", angles={{8,82,18},{-12,74,137},{5,87,254},{-9,68,321},{14,79,76}}},
  {name="scattered", angles={{-11,63,61},{6,85,208},{17,71,309},{-8,58,126},{9,81,12}}},
  {name="mixed", angles={{12,49,107},{-7,88,283},{-14,62,32},{16,77,214},{-10,54,345}}},
}
local arrangement_variant = {'variantSet "arrangement" = {'}
for _, arrangement in ipairs(arrangements) do
  local variant = {('"%s" {\n    over "eggs" {'):format(arrangement.name)}
  for k, angles in ipairs(arrangement.angles) do
    local rx, ry = math.rad(angles[1]), math.rad(angles[2])
    local low = math.huge
    for _, p in ipairs(egg_vertices[k]) do
      local z = -sin(ry)*p[1] + cos(ry)*(sin(rx)*p[2]+cos(rx)*p[3])
      low = math.min(low,z)
    end
    variant[#variant+1] = ([[over "egg_%02d" {
        double3 xformOp:translate:rest = %s
        float3 xformOp:rotateXYZ = %s
    }]]):format(k, vec({0,0,0.025-low}), vec(angles))
  end
  variant[#variant+1] = "}\n}"
  arrangement_variant[#arrangement_variant+1] = table.concat(variant,"\n")
end
arrangement_variant[#arrangement_variant+1] = "}"
local source = ([[#usda 1.0
(
    defaultPrim = "bird_nest"
    upAxis = "Z"
    metersPerUnit = 1
)
def Xform "bird_nest" (
    prepend variantSets = ["eggCount", "arrangement"]
    variants = {
        string eggCount = "eggs_4"
        string arrangement = "resting"
    }
) {
    token gearbox:sensor:label = "bird_nest"
    def Cylinder "collider" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        uniform token axis = "Z"
        double radius = 0.19
        double height = 0.11
        double3 xformOp:translate = (0, 0, 0.055)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        token visibility = "invisible"
        token gearbox:sensor:label = "bird_nest"
    }
    def Material "straw_and_shell" {
        token outputs:surface.connect = </bird_nest/straw_and_shell/surface.outputs:surface>
        def Shader "color" {
            uniform token info:id = "UsdPrimvarReader_float3"
            token inputs:varname = "displayColor"
            float3 outputs:result
        }
        def Shader "surface" {
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor.connect = </bird_nest/straw_and_shell/color.outputs:result>
            float inputs:roughness = 0.82
            token outputs:surface
        }
    }
    %s
    def Scope "eggs" { %s }
    %s
    %s
}
]]):format(bowl, table.concat(eggs,"\n"), table.concat(counts_variant,"\n"),
  table.concat(arrangement_variant,"\n"))

local crc = 0xffffffff
for i = 1, #source do
  crc = crc ~ source:byte(i)
  for _ = 1, 8 do crc = (crc >> 1) ~ ((crc & 1) == 1 and 0xedb88320 or 0) end
end
crc = crc ~ 0xffffffff
local name = "bird_nest.usda"
local padding = (-(30+#name+4))%64
local extra = string.pack("<I2I2",0x1986,padding)..string.rep("\0",padding)
local header = string.pack("<I4I2I2I2I2I2I4I4I4I2I2",0x04034b50,20,0,0,0,33,crc,#source,#source,#name,#extra)
local local_entry = header..name..extra..source
local central = string.pack("<I4I2I2I2I2I2I2I4I4I4I2I2I2I2I2I4I4",
  0x02014b50,20,20,0,0,0,33,crc,#source,#source,#name,0,0,0,0,0,0)..name
local ending = string.pack("<I4I2I2I2I2I4I4I2",0x06054b50,0,0,1,1,#central,#local_entry,0)
local file = assert(io.open(output,"wb"))
file:write(local_entry,central,ending)
file:close()
local layer = assert(io.open(output:gsub("%.usdz$", ".usda"),"w"))
layer:write(source)
layer:close()
print(("%s: %d vertices, %d triangles; 4 counts x 3 arrangements"):format(output,total_vertices,total_triangles))
