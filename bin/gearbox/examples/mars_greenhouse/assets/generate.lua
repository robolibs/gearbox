local dir = "bin/gearbox/examples/mars_greenhouse/assets/"
local checking = arg[1] == "--check"
local outputs = {}
local function write_output(name, data)
  local path=dir..name
  local old=io.open(path,"rb")
  local saved=old and old:read("a")
  if old then old:close() end
  if checking then
    assert(saved==data,name.." is stale; run oslo make assets-mars-greenhouse")
  elseif saved~=data then
    local file=assert(io.open(path..".tmp","wb"))
    assert(file:write(data)); assert(file:close()); assert(os.rename(path..".tmp",path))
  end
end
local meshlib = dofile(dir.."mesh.lua")
local detail = dofile(dir.."detail.lua")
local inchworm = dofile(dir.."inchworm.lua")
local railkit = dofile(dir.."rail.lua")

local k=math.sqrt(.5)
local function twist(a,b)
  return {
    a[4]*b[1]+a[1]*b[4]+a[2]*b[3]-a[3]*b[2],
    a[4]*b[2]-a[1]*b[3]+a[2]*b[4]+a[3]*b[1],
    a[4]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[4],
    a[4]*b[4]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
  }
end
local function conjugate(q) return {-q[1],-q[2],-q[3],q[4]} end
local function rotate(q,v)
  local r=twist(twist(q,{v[1],v[2],v[3],0}),conjugate(q))
  return {r[1],r[2],r[3]}
end

local function number(n)
  if math.abs(n) < 1e-8 then return "0" end
  return ("%.7f"):format(n):gsub("0+$", ""):gsub("%.$", "")
end

local function json(v)
  local kind = type(v)
  if kind == "number" then return number(v) end
  if kind == "string" then return ("%q"):format(v) end
  if kind == "boolean" then return tostring(v) end
  local parts = {}
  if #v > 0 then
    for _, item in ipairs(v) do parts[#parts + 1] = json(item) end
    return "[" .. table.concat(parts, ",") .. "]"
  end
  local keys = {}
  for k in pairs(v) do keys[#keys + 1] = k end
  table.sort(keys)
  for _, k in ipairs(keys) do parts[#parts + 1] = json(k) .. ":" .. json(v[k]) end
  return "{" .. table.concat(parts, ",") .. "}"
end

local palette = {
  steel = {0.26, 0.34, 0.37, 1},
  bright = {0.62, 0.70, 0.70, 1},
  liner = {0.105, 0.145, 0.15, 1},
  basalt = {0.19, 0.20, 0.195, 1},
  tread = {.59,.58,.54,1},
  ceramic = {.47,.49,.465,1},
  shell_metal = {.53,.55,.53,1},
  cable = {.098,.108,.107,1},
  rust_stop = {.56,.31,.183,1},
  oxide = {0.48, 0.245, 0.152, 1},
  trim = {0.90, 0.55, 0.18, 1},
  tank = {0.17, 0.45, 0.46, 1},
  glass = {0.60, 0.78, 0.79, 0.14},
  copper = {0.59, 0.27, 0.16, 1},
  lamp = {0.87, 0.85, 0.66, 1},
  solar = {0.11, 0.195, 0.37, 1},
  violet = {0.54, 0.40, 0.73, 1},
  ridge = {0.61, 0.33, 0.22, 1},
  gravel = {0.34, 0.21, 0.16, 1},
  ivory = {.79,.80,.72,1},
  robot_enamel = {.89,.889,.843,1},
  smoke_blue = {.20,.299,.323,1},
  pearl = {.86,.88,.86,1},
  anodized = {.33,.39,.39,1},
  carbon = {.14,.167,.174,1},
  rubber = {.089,.113,.108,1},
  nickel = {.67,.73,.75,1},
  gold = {.80,.57,.23,1},
  signal = {.21,.75,.70,1},
  ink = {.11,.15,.15,1},
  bluecell = {.100,.163,.267,1},
  bluecell_alt = {.111,.183,.296,1},
  thread = {.289,.375,.385,1},
  conduit = {.71,.74,.72,1},
  root = {.28,.225,.152,1},
  leaf = {.26,.46,.213,1},
  crop_lettuce = {.26,.46,.213,1},
  crop_radish = {.26,.46,.213,1},
  crop_spinach = {.26,.46,.213,1},
  crop_strawberry = {.26,.46,.213,1},
  leaf_light = {.37,.54,.239,1},
  leaf_dark = {.19,.373,.196,1},
  vein = {.49,.56,.295,1},
  berry = {.63,.166,.18,1},
}

local function solid(dst, id, p, size, material, layer, q, shape)
  dst[#dst + 1] = { id = id, p = p, size = size, material = material, layer = layer or "solid",
    q = q or {0, 0, 0, 1}, shape = shape or "box" }
end
local function member(dst, id, a, b, w, depth, material, layer)
  local d = { b[1] - a[1], b[2] - a[2], b[3] - a[3] }
  local len = math.sqrt(d[1]^2 + d[2]^2 + d[3]^2)
  local ny = d[2] / len
  local inv = math.sqrt(2 * (1 + ny))
  local q = ny < -0.99999 and {1, 0, 0, 0} or {d[3] / len / inv, 0, -d[1] / len / inv, inv / 2}
  solid(dst, id, {(a[1]+b[1])/2, (a[2]+b[2])/2, (a[3]+b[3])/2}, {w, len, depth}, material, layer, q)
end

local scene, trays, rails, wall_rails, fixed_steps, switches = {}, {}, {}, {}, {}, {}
local rail_y,rail_limit=4.05,6.35
local cross_stations={-6.83,-3.75,0,3.75,6.83}
local function install(dst,prefix,at,q,parts)
  for _,part in ipairs(parts) do
    local s={}
    for key,value in pairs(part) do s[key]=value end
    local p=rotate(q,s.p)
    s.p={p[1]+at[1],p[2]+at[2],p[3]+at[3]}
    s.q=twist(q,s.q)
    s.id=prefix..s.id
    dst[#dst+1]=s
  end
end
local grid_pitch,grid_cut,rotor_half=1.25,.266,.257
local function moved(p,v,d)
  return {p[1]+v[1]*d,p[2]+v[2]*d,p[3]+v[3]*d}
end
local function rail_run(prefix,p,q,lo,hi,nodes)
  local axis=rotate(q,{1,0,0})
  local at,part=lo,0
  for i=1,#nodes+1 do
    local edge=i<=#nodes and nodes[i]-grid_cut or hi
    if edge>at+.009 then
      local body={}
      railkit.linear(body,solid,edge-at)
      install(scene,prefix..(part==0 and "" or ("Bay_"..part.."_")),moved(p,axis,(at+edge)*.5),q,body)
      part=part+1
    end
    if i<=#nodes then at=nodes[i]+grid_cut end
  end
end
local function rail_stops(prefix,p,q,limit)
  local parts,end_caps={},{}
  railkit.track(parts,solid,2*limit+.51,limit,{},false)
  for _,s in ipairs(parts) do
    if s.id:match("^Stop") or s.id:match("^HydraulicBuffer_")
      or s.id:match("^BufferStem_") or s.id:match("^TravelWitness_") then
      end_caps[#end_caps+1]=s
    end
  end
  install(scene,prefix,p,q,end_caps)
end
local function crossing(p,q,side)
  local n=#switches+1
  switches[n]={origin=p,frame=q,side=side}
  local housing={}
  solid(housing,"BearingCase",{0,-.333,0},{.540,.077,.540},"anodized","rail_hardware",nil,"cylinder")
  housing[1].segments=24
  solid(housing,"BackPlate",{0,-.391,0},{.44,.048,.44},"steel","rail_hardware")
  for i,d in ipairs({-.176,.176}) do
    solid(housing,"Secure_"..i,{d,-.286,.161},{.048,.025,.048},"nickel","rail_hardware",nil,"cylinder")
    housing[#housing].segments=8
  end
  install(scene,"GridCase_"..n.."_",p,q,housing)
  local disk={}
  railkit.linear(disk,solid,2*rotor_half)
  solid(disk,"RotatingPlate",{0,-.282,0},{.519,.031,.519},"carbon","rail_hardware",nil,"cylinder")
  disk[#disk].segments=24
  solid(disk,"IndexMark",{0,-.262,.125},{.159,.006,.020},"trim","rail_hardware")
  install(scene,"GridRotor_"..n.."_",p,q,disk)
end
local shell = {
  {-7.75, .30}, {-7.75, 3.99}, {-6.96, 5.42}, {-4.92, 6.62},
  {-2.48, 7.30}, {0, 7.52}, {2.48, 7.30}, {4.92, 6.62},
  {6.96, 5.42}, {7.75, 3.99}, {7.75, .30},
}
local ring_z = {-7.8, -5.2, -2.6, 0, 2.6, 5.2, 7.8}
local spring,roof_x,roof_y=3.98,7.89,3.69
local function vault(id,z,half_run,a,b,rx,ry,depth,material)
  solid(scene,id,{0,spring,z},{2*rx,ry,2*half_run},material,"glazing",nil,"vault")
  scene[#scene].profile={a,b,rx,ry,half_run,depth}
end
for r, z in ipairs(ring_z) do
  for i = 1, #shell - 1 do
    local a, b = shell[i], shell[i+1]
    member(scene, ("Rib_%d_%d"):format(r, i), {a[1],a[2],z}, {b[1],b[2],z}, .176,.20,"steel","shell")
    if r < #ring_z then
      member(scene, ("Stringer_%d_%d"):format(r,i), {b[1],b[2],z}, {b[1],b[2],ring_z[r+1]}, .058,.06,"bright","shell")
    end
  end
  vault("Panel_Hoop_"..r,z,.071,-math.pi*.5,math.pi*.5,roof_x+.045,roof_y+.044,.098,"shell_metal")
  if r < #ring_z then
    for i=1,8 do
      local a=-math.pi*.5+(i-1)*math.pi/8
      local b=a+math.pi/8
      local daylight=i<=3 or i>=6
      vault(("Panel_Jacket_%d_%d"):format(r,i),z+1.3,1.29,
        a+(i>1 and .0013 or 0),b-(i<8 and .0013 or 0),roof_x,roof_y,
        daylight and .022 or .115,daylight and "glass" or "ceramic")
      if i<8 then
        local x,y=roof_x*math.sin(b),spring+roof_y*math.cos(b)
        member(scene,("Panel_RoofSeal_%d_%d"):format(r,i),{x,y,z},{x,y,z+2.6},.038,.052,"anodized","glazing")
      end
    end
  end
end
for side,sign in ipairs({-1,1}) do
  for i=1,6 do
    local z=(ring_z[i]+ring_z[i+1])*.5
    local id="Panel_Daylight_"..side.."_"..i
    solid(scene,"Panel_Spandrel_"..side.."_"..i,{sign*7.81,.68,z},{.156,.91,2.58},"ceramic","glazing")
    solid(scene,id,{sign*7.876,2.57,z},{.026,2.79,2.50},"glass","glazing",nil,"glass_panel")
    solid(scene,id.."_Sill",{sign*7.862,1.171,z},{.153,.089,2.60},"shell_metal","glazing")
    for j,dz in ipairs({-.653,.653}) do
      solid(scene,id.."_Mullion_"..j,{sign*7.88,2.57,z+dz},{.082,2.79,.043},"anodized","glazing")
    end
    solid(scene,"Panel_FootChannel_"..side.."_"..i,{sign*7.824,.475,z},{.217,.51,2.60},"shell_metal","glazing")
    solid(scene,"Panel_Flange_"..side.."_"..i,{sign*7.86,3.98,z},{.185,.127,2.60},"shell_metal","glazing")
    solid(scene,"Panel_JacketJoint_"..side.."_"..i,{sign*7.89,2.23,ring_z[i]},{.05,3.52,.111},"shell_metal","glazing")
  end
end
solid(scene,"Foundation",{0,.05,0},{16.08,.46,16.0},"liner")
solid(scene,"PressureDeck",{0,.34,0},{15.50,.13,15.46},"basalt")
solid(scene,"CentralAisle",{0,.415,0},{4.72,.039,15.20},"tread")
solid(scene,"MarsSurface",{0,-.28,0},{118,.46,118},"oxide","terrain")
solid(scene,"Panel_RegolithBerm",{-7.92,0,0},{4.25,2.52,17.90},"ridge","glazing",nil,"berm")
local random_state=982451653
local function random()
  random_state=(random_state*48271)%2147483647
  return random_state/2147483647
end
for i=1,195 do
  local x,z=(random()-.5)*89,(random()-.5)*83
  local s=.18+random()*1.34
  if math.abs(x)>8.9 or math.abs(z)>8.8 then
    if not (x>8.3 and x<15.0 and z>-6.7 and z<4.2) then
      local twist=random()*math.pi
      solid(scene,"BasaltRock_"..i,{x,meshlib.land_height(x,z)+s*.045,z},{s*1.26,s*.47,s*.81},
        i%2==0 and "ridge" or "gravel","exterior",{0,math.sin(twist),0,math.cos(twist)},"sphere")
    end
  end
end
for i, z in ipairs(cross_stations) do
  solid(scene,"GantryCross_"..i,{0,4.52,z},{14.98,.24,.18},"steel")
  for j, x in ipairs({-7.4,7.4}) do
    solid(scene,("GantryPost_%d_%d"):format(i,j),{x,2.42,z},{.20,4.14,.20},"steel")
  end
end

for i = 0,10 do
  local x = grid_pitch*(i-5)
  rails[i+1]=x
end
for i,x in ipairs(rails) do
  local id="RoofRail_"..(i-1).."_"
  local p={x,rail_y,0}
  rail_run(id,p,railkit.roof_frame,-6.84,6.84,rails)
  rail_stops(id,p,railkit.roof_frame,rail_limit)
  solid(scene,"RoofTrackSpine_"..i,{x,4.52,0},{.104,.103,13.68},"steel","rail_hardware")
end
for row,z in ipairs(rails) do
  rail_run("RoofCross_"..row.."_",{0,rail_y,z},{1,0,0,0},rails[1],rails[#rails],rails)
  for _,x in ipairs(rails) do crossing({x,rail_y,z},railkit.roof_frame,nil) end
end

local walls = {
  {id="west", origin={-6.93,0,0}, normal={1,0,0}, tangent={0,0,1}, travel=6.01, roof=0, gate_z=-2.85, berth=-2.85, survey=-3.82},
  {id="east", origin={6.93,0,0}, normal={-1,0,0}, tangent={0,0,1}, travel=6.01, roof=10, gate_z=2.90, berth=2.90, survey=4.05},
  {id="north", origin={-4.14,0,-6.97}, normal={0,0,1}, tangent={1,0,0}, travel=2.23, roof=2, gate_z=-6.22, berth=.39, survey=-.86},
  {id="south", origin={4.14,0,6.97}, normal={0,0,-1}, tangent={1,0,0}, travel=2.23, roof=8, gate_z=6.22, berth=-.39, survey=.86},
}
local function wall_point(track, along, back)
  local p = {}
  for i=1,3 do p[i]=track.origin[i]+track.tangent[i]*along-track.normal[i]*back end
  return p
end
local wall_levels={3.67,2.42,1.17}
local wk=math.sqrt(.5)
local wall_up={west={wk,wk,0,0},east={0,0,wk,wk},north={.5,.5,.5,.5},south={-.5,-.5,.5,.5}}
for _, wall in ipairs(walls) do
  local horizontal=railkit.mount_frame(wall.normal)
  local local_axis=rotate(horizontal,{1,0,0})
  local direction=local_axis[1]*wall.tangent[1]+local_axis[3]*wall.tangent[3]
  local columns={}
  local units=math.floor((wall.travel-.24)/grid_pitch)
  for i=-units,units do columns[#columns+1]=i*grid_pitch end
  for tier,height in ipairs(wall_levels) do
    local id = wall.id.."_"..({"upper","middle","lower"})[tier]
    local datum={id=id, side=wall.id, origin={wall.origin[1],height,wall.origin[3]}, normal=wall.normal, tangent=wall.tangent, travel=wall.travel}
    wall_rails[#wall_rails+1]=datum
    local prefix="WallRail_"..id.."_"
    rail_run(prefix,datum.origin,horizontal,-datum.travel-.255,datum.travel+.255,columns)
    rail_stops(prefix,datum.origin,horizontal,datum.travel)
  end
  for column,s in ipairs(columns) do
    local p=wall_point(wall,s*direction,0)
    local up=wall_up[wall.id]
    rail_run(("WallUpright_%s_%d_"):format(wall.id,column),p,up,wall_levels[3],wall_levels[1],
      {wall_levels[3],wall_levels[2],wall_levels[1]})
    for _,height in ipairs(wall_levels) do crossing({p[1],height,p[3]},horizontal,wall.id) end
    local back=wall_point(wall,s*direction,.520)
    back[2]=wall_levels[2]
    solid(scene,("WallUpright_%s_%d_Back"):format(wall.id,column),back,
      {.103,2.86,.103},"steel","rail_hardware")
  end
  local marker=wall_point({origin={wall.origin[1],1.22,wall.origin[3]},tangent=wall.tangent,normal=wall.normal},wall.survey,.091)
  solid(scene,"SealSurvey_"..wall.id,marker,
    wall.tangent[1]~=0 and {.50,.42,.074} or {.074,.42,.50},"tank","wall_rail")
end


local step_z=-4.64
for i,y in ipairs({3.29,2.58,1.87,1.16}) do
  fixed_steps[#fixed_steps+1]={id="rung_"..i,p={-6.64,y,step_z},normal={1,0,0}}
  solid(scene,"StepSeat_"..i,{-6.782,y,step_z},{.230,.122,.382},"anodized","step")
  local parts={}
  railkit.dock(parts,solid)
  install(scene,"StepDock_"..i.."_",fixed_steps[i].p,railkit.mount_frame({1,0,0}),parts)
end
for i,off in ipairs({-.235,.235}) do
  member(scene,"StepperStile_"..i,{-6.88,.45,step_z+off},{-6.88,3.98,step_z+off},.109,.115,"steel","step")
  solid(scene,"StepperFoot_"..i,{-6.88,.43,step_z+off},{.31,.10,.26},"steel","step")
end

local standard_levels={.63,1.14,1.65}
local lower_decks={}
local function tray(bank, species, role, x, z, age, vacant)
  local width,length=1.02,role=="nursery" and 2.02 or 2.42
  local half=length*.5
  local turn=x>0 and 1 or -1
  local function at(p)
    return {x+turn*(p[3]-z),p[2],z-turn*(p[1]-x)}
  end
  local function frame(id,p,size,material,layer,q,shape)
    solid(scene,id,at(p),{size[3],size[2],size[1]},material,layer,q,shape)
  end
  for j,side in ipairs({-1,1}) do
    for k,end_sign in ipairs({-1,1}) do
      local tag=bank.."_"..j.."_"..k
      local px,pz=x+side*.478,z+end_sign*(half-.040)
      frame("Column_"..tag,{px,1.018,pz},{.061,1.156,.063},"anodized","rack")
      frame("Foot_"..tag,{px,.447,pz},{.095,.057,.140},"steel","rack")
      frame("EndCap_"..tag,{px,1.607,pz},{.063,.033,.066},"nickel","rack")
    end
    local plumb_x=x+side*.458
    frame(bank.."_Riser_"..j,{plumb_x,1.011,z-half+.053},
      {.042,1.08,.042},j==1 and "tank" or "bluecell","rack",nil,"cylinder")
  end
  for tier,y in ipairs(standard_levels) do
    local service=tier==3
    local id=service and bank or (bank.."_Shelf_"..tier)
    local places={}
    for row=1,6 do
      for _,dx in ipairs({-.229,.229}) do
        places[#places+1]=at({x+dx,y+.030,z+(row-3.5)*length*.15})
      end
    end
    for row=-5,5 do
      for channel,dx in ipairs({-.423,-.229,0,.229,.423}) do
        if not ((row+5)%2==0 and (channel==2 or channel==4)) then
          places[#places+1]=at({x+dx,y+.030,z+row*length*.075})
        end
      end
    end
    local destination=service and trays or lower_decks
    destination[#destination+1]={
      id=id, bank=bank, tier=tier, service=service, perimeter=false,
      species=species, role=role, p={x,y,z}, slots=places, area=width*length,
      initial_days=age+(service and 0 or (3-tier)*1.8), vacant=service and (vacant or 0) or 0,
      ppfd=service and (role=="nursery" and 290 or 410) or 235,
    }
    frame(id.."_DrainDeck",{x,y-.059,z},{width,.112,length},"pearl","rack")
    for j,side in ipairs({-1,1}) do
      frame(id.."_SideRail_"..j,{x+side*.490,y-.045,z},{.040,.084,length},
        "anodized","rack")
      frame(id.."_EndBeam_"..j,{x,y-.055,z+side*(half-.030)},{width,.095,.057},
        "shell_metal","rack")
      frame(id.."_NutriHeader_"..j,{x+side*.459,y-.141,z},{.036,.036,length*.92},
        j==1 and "tank" or "bluecell","rack",nil,"box")
      if tier<3 then
        local underside=standard_levels[tier+1]-.125
        frame(id.."_Luminaire_"..j,{x+side*.268,underside,z},{.078,.027,length*.89},
          "anodized","rack")
        frame(id.."_Diffuser_"..j,{x+side*.268,underside-.014,z},{.059,.007,length*.87},
          "lamp","rack")
      end
    end
    for j,dx in ipairs({-.414,-.207,0,.207,.414}) do
      frame(id.."_GrowChannel_"..j,{x+dx,y-.013,z},{.186,.027,length*.90},
        "ivory","rack")
    end
  end
end
local bank_x=4.32
tray("Nursery","lettuce","nursery",-bank_x,4.31,7.0,1)
tray("LeafNorth","lettuce","grow",-bank_x,-2.05,30.0,2)
tray("LeafSouth","lettuce","grow",-bank_x,2.19,31.0)
tray("BerryNorth","strawberry","grow",bank_x,-3.11,42.0)
tray("LeafEast","lettuce","grow",bank_x,2.19,27.0)
tray("RadishEast","radish","grow",bank_x,-4.17,23.0)
tray("NurseryHerbs","radish","nursery",-bank_x,-4.17,6.6,1)
tray("LeafMiddle","lettuce","grow",-bank_x,-.99,26.0)
tray("BerrySouth","strawberry","grow",bank_x,3.25,37.0)
tray("RelayNorth","red_beet","grow",-bank_x,-3.11,22.0)
tray("WestLeafNorth","lettuce","grow",-bank_x,1.13,32.0)
tray("WestLeafSouth","lettuce","grow",-bank_x,3.25,29.0)
tray("InnerBerryNorth","strawberry","grow",bank_x,-2.05,38.0)
tray("InnerLeafSouth","lettuce","grow",bank_x,1.13,29.0)
tray("EastLeafNorth","lettuce","grow",bank_x,-.99,25.0)
tray("EastLeafSouth","red_beet","grow",bank_x,4.31,23.0)
for _,deck in ipairs(lower_decks) do trays[#trays+1]=deck end

local rack={xmin=-6.20,xmax=6.20,home_x=-1.05,mast_z=-6.944,dock_z=-6.729,
  top=3.80,work_x=6.12,work_z=-5.66,decks={.77,1.62,2.47}}
local rack_bays={
  {-4.10,-5.23,"lettuce"}, {-4.10,.07,"lettuce"}, {4.035,-5.23,"lettuce"}, {4.10,.07,"red_beet"},
  {-4.10,5.37,"lettuce"}, {4.10,5.37,"lettuce"},
}
local half_width=.984
for bank,bay in ipairs(rack_bays) do
  local x,z,species=table.unpack(bay)
  local id="Stack_"..bank
  local lift_bay=bank==3
  local levels=lift_bay and rack.decks or standard_levels
  local height=lift_bay and 2.61 or 1.156
  for j,dx in ipairs({-half_width,half_width}) do
    for k,dz in ipairs({-.492,.492}) do
      solid(scene,id.."_Column_"..j.."_"..k,{x+dx,.440+height*.5,z+dz},{.057,height,.062},"steel","rack")
      solid(scene,id.."_Foot_"..j.."_"..k,{x+dx,.440,z+dz},{lift_bay and .096 or .122,.048,.125},"anodized","rack")
    end
  end
  for level,y in ipairs(levels) do
    local shelf=id.."_Shelf_"..level
    local places={}
    for row=0,4 do
      local zz=z+(row-2)*.168
      for i=0,13 do
        places[#places+1]={x+(i-6.5)*.136,y+.030,zz}
      end
    end
    trays[#trays+1]={id=shelf,bank=id,tier=level,service=false,perimeter=true,
      species=species,role="grow",p={x,y,z},slots=places,
      area=1.968*.91,initial_days=species=="red_beet" and 21 or 27, vacant=0,ppfd=260}
    solid(scene,shelf.."_DrainDeck",{x,y-.060,z},{1.965,.100,.91},"ivory","rack")
    for n,dz in ipairs({-.483,.483}) do
      solid(scene,shelf.."_Sill_"..n,{x,y-.056,z+dz},{2.020,.103,.071},"anodized","rack")
      if lift_bay or level<3 then
        local underside=lift_bay and (y+.651) or (levels[level+1]-.125)
        solid(scene,shelf.."_LED_"..n,{x,underside-.024,z+dz*.74},{1.933,.031,.071},"lamp","rack")
        solid(scene,shelf.."_Extrusion_"..n,{x,underside,z+dz*.74},{2.054,.031,.082},"shell_metal","rack")
      end
    end
    for row=0,4 do
      solid(scene,shelf.."_Gully_"..row,{x,y+.001,z+(row-2)*.168},{1.967,.045,.147},"pearl","rack")
    end
    solid(scene,shelf.."_Feed",{x-.981,y-.006,z},{.078,.048,.940},"tank","rack")
    solid(scene,shelf.."_Return",{x+.985,y-.031,z},{.082,.071,.940},"bluecell","rack")
  end
  for j,dx in ipairs({-.92,.92}) do
    local y,len=lift_bay and 1.55 or 1.011,lift_bay and 2.27 or 1.08
    solid(scene,id.."_Riser_"..j,{x+dx,y,z+.482},{.052,len,.052},j==1 and "tank" or "bluecell","rack",nil,"cylinder")
  end
end

local cross={}
railkit.track(cross,solid,13.13,6.20,{-6.03,-3.75,0,3.75,6.03},false)
install(scene,"GridTransfer_",{0,4.479,rack.mast_z},{1,0,0,0},cross)
solid(scene,"GridFloorGuide",{0,.507,rack.mast_z},{13.12,.096,.173},"anodized","rack")
solid(scene,"GridFloorRace",{0,.556,rack.mast_z},{13.12,.022,.071},"nickel","rack")
for i,x in ipairs({-6.03,-3.75,0,3.75,6.03}) do
  solid(scene,"GridTransfer_Hanger_"..i,{x,4.765,-6.807},{.16,.22,.33},"steel","rack")
end

local stations = {
  seed = { -4.55, 1.18, 6.24 },
  crate = { -4.20, 1.16, -6.27 },
  waste = { -6.08, 1.05, .07 },
  loop = { 3.30, 1.23, 6.24 },
  air = { 5.33, 1.24, 6.19 },
}
for name, p in pairs(stations) do
  local recess=name=="crate" and .069 or name=="waste" and .182 or .004
  solid(scene,"Station_"..name,{p[1],p[2]-recess-.298,p[3]},{.91,.54,.73},name=="loop" and "tank" or "steel")
  solid(scene,"StationDeck_"..name,{p[1],p[2]-recess-.027,p[3]},{.84,.054,.66},"bright")
  if name~="crate" and name~="waste" then
    solid(scene,"StationMarker_"..name,{p[1],p[2]-.010,p[3]+.265},{.70,.022,.045},"trim")
  end
end
for j,z in ipairs({3.62,4.11}) do
  solid(scene,"TankJacket_"..j,{stations.loop[1]+.76,0.82,stations.loop[3]+z-3.84},{.46,.79,.43},"tank")
end
for _,i in ipairs({-1,1}) do
  local name=i<0 and "A" or "B"
  solid(scene,"SupplyMast_"..name,{stations.air[1]+i*.38,1.28,stations.air[3]+.36},{.12,1.58,.12},"steel")
  solid(scene,"ChillerGrille_"..name,{stations.air[1]+i*.22,1.38,stations.air[3]+.37},{.29,.43,.06},"liner")
end
solid(scene,"AirHandler_Envelope",{stations.air[1]+1.03,1.38,stations.air[3]+.12},{.96,.97,.70},"anodized")
solid(scene,"AirHandler_DuctEnvelope",{stations.air[1]+1.29,2.59,stations.air[3]+.15},{.34,1.54,.34},"conduit")
for side,sign in ipairs({-1,1}) do
  for _,dimensions in ipairs({
    {"Supply",{sign*4.535,.653,-7.19},{5.45,.35,.40}},
    {"Return",{sign*4.535,4.96,-7.19},{5.45,.45,.45}},
    {"Riser",{sign*7.26,2.81,-7.19},{.32,4.31,.32}},
    {"Filter",{sign*6.86,1.56,7.36},{.69,1.68,.46}},
  }) do
    local name,p,size=table.unpack(dimensions)
    solid(scene,"VentEnvelope_"..side.."_"..name,p,size,"steel","collision",nil,"box")
  end
end
for side = -1,1,2 do
  local name = side<0 and "North" or "South"
  local z = side*7.7
  for _, x in ipairs({-4.60,4.60}) do
    solid(scene,("Bulkhead_%s_%d"):format(name,x<0 and 1 or 2),{x,1.978,z},{6.30,3.124,.147},"ceramic","glazing")
  end
  for i, x in ipairs({-1.42,1.42}) do
    solid(scene,("AirlockPost_%s_%d"):format(name,i),{x,1.94,z},{.21,3.15,.22},"bright","shell")
  end
  solid(scene,"AirlockLintel_"..name,{0,3.51,z},{3.04,.28,.22},"steel","shell")
  solid(scene,"Airlock_"..name,{0,1.89,z},{2.67,2.90,.12},"tank","bulkhead")
  solid(scene,"AirlockWindow_"..name,{0,2.18,z-side*.073},{1.08,.63,.025},"glass","bulkhead")
end
for i, x in ipairs({9.35,11.44,13.53}) do
  for j, z in ipairs({-4.6,-1.7,1.2}) do
    local id = ("Solar_%d_%d"):format(i,j)
    local angle = math.rad(23)/2
    solid(scene,id,{x,.65,z},{1.80,.055,2.40},"solar","exterior",{math.sin(angle),0,0,math.cos(angle)})
  end
end

table.sort(scene,function(a,b) return a.id < b.id end)
local design = {
  version=2, title="Ares Greenhouse", sol_hours=24.6597, rail_y=rail_y,
  rail_limit=rail_limit, rails=rails, trays=trays, stations=stations, palette=palette, solids=scene,
  walls=walls, wall_rails=wall_rails, fixed_steps=fixed_steps, rack=rack, switches=switches,
  grid_pitch=grid_pitch,
  climate={width=15.5,length=15.6,volume=1680,temperature=22,humidity=.71,co2=1030,pressure=82,daylight_fraction=.22},
  power={reactor_w=12000,solar_area=38.9,battery_wh=32000},
  water={capacity_l=440,ec=2.3,reserve_l=1200,initial_fill=.71,initial_biofilm=.49},
  seed_stock=240, spares=12,
}
outputs["habitat.json"] = json(design).."\n"
if arg[1]=="--layout-only" then
  write_output("habitat.json",outputs["habitat.json"])
  return
end

local function vec(a) local s={}; for i,v in ipairs(a) do s[i]=number(v) end; return "("..table.concat(s,", ")..")" end
local function usd_header(name, documentation)
  return '#usda 1.0\n(\n    defaultPrim = "'..name..'"\n    metersPerUnit = 1\n    upAxis = "Y"\n    documentation = "'..documentation..'"\n)\n\ndef Xform "'..name..'"\n{\n'
end
local stainless={normal="prop_aluminium_nor",rough="prop_aluminium_rough",tile=.51}
local bright_metal={color="prop_aluminium",normal="prop_aluminium_nor",rough="prop_aluminium_rough",tile=.51}
local cladding={color="aluminium_cladding",normal="aluminium_cladding_nor",rough="aluminium_cladding_rough",tile=1.18}
local hull={color="hull_panels",normal="hull_panels_nor",rough="hull_panels_rough",tile=2.58}
local basalt={color="floor",normal="hangar_concrete_floor_nor",rough="hangar_concrete_floor_rough",tile=2.3}
local regolith={color="regolith_pile",normal="rough_concrete_nor",rough="rough_concrete_rough",tile=3.0}
local surfaces={
  steel=stainless, bright=bright_metal, anodized=stainless, shell_metal=cladding,
  ceramic=hull, basalt=basalt, oxide=regolith, ridge=regolith, gravel=regolith,
  liner={color="rubber",tile=1.12},
  tread={color="cabin_tread",normal="metal_plate_nor",rough="metal_plate_rough",tile=.98},
  carbon={color="carbon_panel",normal="carbon_panel_nor",rough="carbon_panel_rough",tile=.54},
}
for _,crop in ipairs({"lettuce","radish","spinach","strawberry"}) do
  surfaces["crop_"..crop]={atlas=crop}
end
local function uv_shader(path,spec)
  local out={
    '            def Shader "UV"',
    '            {',
    '                uniform token info:id = "UsdPrimvarReader_float2"',
    '                string inputs:varname = "st"',
    '                float2 outputs:result',
    '            }',
  }
  local lines={}
  if spec.atlas then
    return table.concat({
      '                float inputs:opacityThreshold = 0.45',
      '                float inputs:opacity.connect = <'..path..'/Diffuse.outputs:a>',
      '                color3f inputs:diffuseColor.connect = <'..path..'/Diffuse.outputs:rgb>',
    },"\n"),table.concat(out,"\n")..table.concat({
      '\n            def Shader "Diffuse"',
      '            {',
      '                uniform token info:id = "UsdUVTexture"',
      '                asset inputs:file = @./leaves/'..spec.atlas..'_leaves.png@',
      '                token inputs:sourceColorSpace = "sRGB"',
      '                token inputs:wrapS = "clamp"',
      '                token inputs:wrapT = "clamp"',
      '                float2 inputs:st.connect = <'..path..'/UV.outputs:result>',
      '                float3 outputs:rgb',
      '                float outputs:a',
      '            }',
    },"\n")
  end
  for _,channel in ipairs({
    {"Diffuse","color","color3f","diffuseColor","rgb","sRGB"},
    {"Normal","normal","normal3f","normal","rgb","raw"},
    {"Roughness","rough","float","roughness","r","raw"},
  }) do
    local id,key,kind,input,output,color=table.unpack(channel)
    if spec[key] then
      local rgb=output=="rgb"
      lines[#lines+1]=("                %s inputs:%s.connect = <%s/%s.outputs:%s>"):format(kind,input,path,id,output)
      out[#out+1]=table.concat({
        '            def Shader "'..id..'"','            {',
        '                uniform token info:id = "UsdUVTexture"',
        "                asset inputs:file = @./surfaces/"..spec[key]..".jpg@",
        '                token inputs:sourceColorSpace = "'..color..'"',
        '                token inputs:wrapS = "repeat"',
        '                token inputs:wrapT = "repeat"',
        '                float2 inputs:st.connect = <'..path..'/UV.outputs:result>',
        id=="Normal" and '                float4 inputs:scale = (2, 2, 2, 1)\n                float4 inputs:bias = (-1, -1, -1, 0)' or "",
        rgb and '                float3 outputs:rgb' or '                float outputs:r',
        '            }',
      },"\n")
    end
  end
  return table.concat(lines,"\n"),table.concat(out,"\n")
end
local function looks(root,meshes)
  local out={'    def Scope "Looks"\n    {'}
  local used={}
  for _,mesh in ipairs(meshes) do used[mesh.material]=true end
  local names={}; for name in pairs(used) do names[#names+1]=name end; table.sort(names)
  for _, name in ipairs(names) do
    local rgb=palette[name]
    local linear=function(k) return k<=.04045 and k/12.92 or ((k+.055)/1.055)^2.4 end
    local finish=({
      steel={.53,.39},bright={.71,.31}, anodized={.68,.37}, nickel={.84,.22}, gold={.77,.27},
      carbon={.10,.65}, rubber={.0,.83}, copper={.72,.35}, thread={.62,.49},
      ivory={.08,.32}, pearl={.12,.29}, trim={.18,.40}, violet={.20,.43}, tank={.07,.42},
      robot_enamel={.06,.40}, smoke_blue={.04,.60},
      ceramic={.09,.73},shell_metal={.58,.44},cable={0,.81},rust_stop={.21,.66},
      glass={.0,.085}, solar={.23,.29}, bluecell={.28,.25}, bluecell_alt={.26,.28},
      oxide={.0,.94}, ridge={.0,.87}, gravel={.0,.91},
    })[name] or {0,.61}
    local connections,graph="",""
    if surfaces[name] then connections,graph=uv_shader("/"..root.."/Looks/"..name,surfaces[name]) end
    out[#out+1]=('        def Material "%s"\n        {\n            token outputs:surface.connect = </%s/Looks/%s/Preview.outputs:surface>\n            def Shader "Preview"\n            {\n                uniform token info:id = "UsdPreviewSurface"\n                color3f inputs:diffuseColor = %s\n                float inputs:opacity = %s\n                float inputs:metallic = %s\n                float inputs:roughness = %s\n                float inputs:ior = 1.48\n                color3f inputs:emissiveColor = %s\n%s\n                token outputs:surface\n            }\n%s\n        }'):format(
      name,root,name,vec({linear(rgb[1]),linear(rgb[2]),linear(rgb[3])}),number(rgb[4]),number(finish[1]),number(finish[2]),
      name=="lamp" and "(0.75, 0.82, 0.74)" or name=="signal" and "(0.012, 0.23, 0.15)" or "(0, 0, 0)",
      connections,graph)
  end
  out[#out+1]="    }"
  return table.concat(out,"\n").."\n"
end
local function texture_coordinates(m,scale)
  local uv={}
  local k=1
  for _,count in ipairs(m.counts) do
    local a,b,c=m.points[m.indices[k]+1],m.points[m.indices[k+1]+1],m.points[m.indices[k+2]+1]
    local x,y,z={b[1]-a[1],b[2]-a[2],b[3]-a[3]},{c[1]-a[1],c[2]-a[2],c[3]-a[3]},{}
    z[1],z[2],z[3]=math.abs(x[2]*y[3]-x[3]*y[2]),math.abs(x[3]*y[1]-x[1]*y[3]),math.abs(x[1]*y[2]-x[2]*y[1])
    local drop=z[1]>=math.max(z[2],z[3]) and 1 or (z[2]>=z[3] and 2 or 3)
    for j=k,k+count-1 do
      local p=m.points[m.indices[j]+1]
      uv[#uv+1]=drop==1 and {p[3]/scale,p[2]/scale}
        or drop==2 and {p[1]/scale,-p[3]/scale} or {p[1]/scale,p[2]/scale}
    end
    k=k+count
  end
  return uv
end
local function solids(root, list, depth)
  local out={}
  local tab=string.rep(" ",depth)
  for _, s in ipairs(list) do
    if s.layer=="collision" then goto continue end
    if s.id:match("^BasaltRock_") then s.rock=true end
    if s.id=="MarsSurface" then s.shape="landscape" end
    local m=meshlib.build(s)
    local function array(items,format,wrap)
      local chunks,values={},{}
      for i,x in ipairs(items) do
        values[#values+1]=format(x)
        if #values==wrap or i==#items then
          chunks[#chunks+1]=tab.."        "..table.concat(values,", ")
          values={}
        end
      end
      return "[\n"..table.concat(chunks,",\n").."\n"..tab.."    ]"
    end
    local lo,hi={},{}
    for i=1,3 do
      lo[i],hi[i]=math.huge,-math.huge
      for _,p in ipairs(m.points) do lo[i],hi[i]=math.min(lo[i],p[i]),math.max(hi[i],p[i]) end
    end
    out[#out+1]= table.concat({
      tab..'def Mesh "'..s.id..'" (prepend apiSchemas = ["MaterialBindingAPI"])',
      tab.."{",
      tab.."    double3 xformOp:translate = "..vec(s.p),
      tab.."    quatd xformOp:orient = "..vec({s.q[4],s.q[1],s.q[2],s.q[3]}),
      tab..'    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]',
      tab..'    uniform token subdivisionScheme = "none"',
      (s.shape=="leaf" or s.material=="glass") and (tab..'    uniform bool doubleSided = true') or "",
      tab.."    float3[] extent = ["..vec(lo)..", "..vec(hi).."]",
      tab.."    point3f[] points = "..array(m.points,vec,5),
      tab..'    normal3f[] normals = '..array(m.normals,vec,5)..' ( interpolation = "vertex" )',
      m.uv and (tab..'    texCoord2f[] primvars:st = '..array(m.uv,vec,7)..' ( interpolation = "vertex" )') or
        surfaces[s.material] and (tab..'    texCoord2f[] primvars:st = '..array(texture_coordinates(m,surfaces[s.material].tile),vec,7)
        ..' ( interpolation = "faceVarying" )') or "",
      m.color and (tab..'    color3f[] primvars:displayColor = '..array(m.color,vec,5)..' ( interpolation = "vertex" )') or "",
      tab.."    int[] faceVertexCounts = "..array(m.counts,tostring,30),
      tab.."    int[] faceVertexIndices = "..array(m.indices,tostring,24),
      tab.."    rel material:binding = </"..root.."/Looks/"..s.material..">",
      tab.."}",
    },"\n")
    ::continue::
  end
  return table.concat(out,"\n").."\n"
end
local function habitat()
  local root="AresGreenhouse"
  local buffer={usd_header(root,"Ares Mars greenhouse: shell, grow benches, service stations and eleven robot rails."),looks(root,scene),
    '    def Xform "Habitat"\n    {\n',solids(root,scene,8),'    }\n    def Scope "Stations"\n    {\n'}
  local names={}
  for name in pairs(stations) do names[#names+1]=name end
  table.sort(names)
  for _, name in ipairs(names) do
    buffer[#buffer+1]=('        def Xform "%s"\n        {\n            double3 xformOp:translate = %s\n            uniform token[] xformOpOrder = ["xformOp:translate"]\n        }\n'):format(name,vec(stations[name]))
  end
  buffer[#buffer+1]='    }\n    def Scope "WallAccess"\n    {\n'
  for _, rail in ipairs(wall_rails) do
    buffer[#buffer+1]=('        def Xform "%s"\n        {\n            double3 xformOp:translate = %s\n            uniform token[] xformOpOrder = ["xformOp:translate"]\n            custom double3 ares:inward = %s\n            custom double3 ares:travelAxis = %s\n            custom double ares:travelLimit = %s\n        }\n'):format(
      rail.id,vec(rail.origin),vec(rail.normal),vec(rail.tangent),number(rail.travel))
  end
  for _, rung in ipairs(fixed_steps) do
    buffer[#buffer+1]=('        def Xform "%s"\n        {\n            double3 xformOp:translate = %s\n            uniform token[] xformOpOrder = ["xformOp:translate"]\n            custom double3 ares:inward = %s\n            custom bool ares:unloadedOnly = true\n        }\n'):format(rung.id,vec(rung.p),vec(rung.normal))
  end
  buffer[#buffer+1]="    }\n}\n"
  return table.concat(buffer)
end
for side,z in ipairs({-7.79,7.79}) do
  solid(scene,"EndGasket_"..side.."_Header",{0,3.54,z},{15.51,.114,.131},"steel","shell")
  for i=2,#shell-2 do
    local a,b=shell[i],shell[i+1]
    local x=(a[1]+b[1])*.5
    local low=i==2 and -roof_x or a[1]
    local high=i==#shell-2 and roof_x or b[1]
    local y=4.9
    solid(scene,"Panel_End_"..side.."_"..i,{x,y,z},{high-low,4.14,.11},"ceramic","glazing",nil,"glazing")
    local border={{low-x,3.53-y},{high-x,3.53-y}}
    for j=0,12 do
      local u=high+(low-high)*j/12
      border[#border+1]={u-x,spring+roof_y*math.sqrt(math.max(0,1-(u/roof_x)^2))-y}
    end
    scene[#scene].outline=border
    member(scene,"EndGasket_"..side.."_"..i,{a[1],3.54,z},{a[1],a[2],z},.082,.103,"steel","shell")
  end
end
detail.habitat(scene,design,solid,member,meshlib.land_height)
detail.life_support(scene,design,solid,member)
local canopy={}
for i=#scene,1,-1 do
  local id=scene[i].id
  if id:find("_NetPot_",1,true) and (id:find("_Leaf_",1,true)
    or id:find("_LeafStalk_",1,true) or id:find("_Fruit",1,true) or id:find("_Calyx",1,true)) then
    canopy[#canopy+1]=table.remove(scene,i)
  end
end
table.sort(canopy,function(a,b) return a.id<b.id end)
local crop_root="AresCropCanopy"
outputs["crop_canopy.usda"]=usd_header(crop_root,"Inspection canopy for the occupied Ares growing sites.")
  ..looks(crop_root,canopy)..solids(crop_root,canopy,4).."}\n"
outputs["habitat.usda"]=habitat()

local function group(root,id,p,q,list,local_space)
  local children={}
  for _,mesh in ipairs(list) do
    local s={}
    for key,value in pairs(mesh) do s[key]=value end
    local qi=conjugate(q)
    if not local_space then
      s.p=rotate(qi,{s.p[1]-p[1],s.p[2]-p[2],s.p[3]-p[3]})
      s.q=twist(qi,s.q)
    end
    children[#children+1]=s
  end
  return ('    def Xform "%s"\n    {\n        double3 xformOp:translate = %s\n        quatd xformOp:orient = %s\n        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]\n'):format(
    id,vec(p),vec({q[4],q[1],q[2],q[3]}))..solids(root,children,8).."    }\n"
end
local top,side,saddle=.054,.116,-.076
local hand_shift={0,-.071,0}
local tcp={.058,-.181,.026}
local wrist_adapter={}
solid(wrist_adapter,"UpperPilot",{0,.047,0},{.074,.014,.074},"shell_metal","adapter",nil,"cylinder")
wrist_adapter[#wrist_adapter].segments=56
solid(wrist_adapter,"WristStem",{0,-.010,0},{.055,.101,.055},"anodized","adapter",nil,"cylinder")
wrist_adapter[#wrist_adapter].segments=48
solid(wrist_adapter,"LowerFace",{0,-.065,0},{.075,.012,.075},"shell_metal","adapter",nil,"cylinder")
wrist_adapter[#wrist_adapter].segments=48
for i,sgn in ipairs({-1,1}) do
  local id=i==1 and "A" or "B"
  for j,z in ipairs({-.013,.013}) do
    member(wrist_adapter,"SaddleArm_"..id.."_"..j,{sgn*.020,-.061,z},{sgn*.105,saddle,z},.011,.010,"shell_metal","adapter")
  end
  solid(wrist_adapter,"Saddle_"..id,{sgn*.107,saddle,0},{.017,.024,.036},"anodized","adapter")
  solid(wrist_adapter,"LatchKeyway_"..id,{sgn*.116,saddle,0},{.002,.013,.022},"ink","adapter")
end
local hand_root="AresSharpa"
local function datum(name,p,q,interface)
  return ('    def Xform "%s"\n    {\n        double3 xformOp:translate = %s\n        quatd xformOp:orient = %s\n        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]\n        custom token ares:interface = "%s"\n    }\n'):format(
    name,vec(p),vec(q),interface)
end
local hand={usd_header(hand_root,"Full-scale right Sharpa Wave. The Ares adapter provides wrist power and two temporary capture saddles."),looks(hand_root,wrist_adapter),
  group(hand_root,"Adapter",{0,0,0},{0,0,0,1},wrist_adapter),
  datum("Mount_Top",{0,top,0},{1,0,0,0},"WristPowerData"),
  datum("Mount_SideA",{-side,saddle,0},{k,0,0,k},"TemporaryCapture"),
  datum("Mount_SideB",{side,saddle,0},{k,0,0,-k},"TemporaryCapture"),
  datum("TCP",tcp,{1,0,0,0},"ThumbIndexPinch"),
  '    def Xform "Hand" (\n        prepend references = @./sharpa/sharpa_wave.usdz@\n        variants = {\n            string Physics = "None"\n            string Robot = "None"\n            string Sensor = "None"\n        }\n        delete apiSchemas = ["PhysicsArticulationRootAPI", "PhysxArticulationAPI"]\n    )\n    {\n',
  '        double3 xformOp:translate = '..vec(hand_shift)..'\n',
  '        quatd xformOp:orient = '..vec({k,k,0,0})..'\n',
  '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]\n',
  '        over "root_joint" (active = false) {}\n',
}
local bodies={"hand_C_MC","thumb_CMC_VL","thumb_MC","thumb_MCP_VL","thumb_PP","thumb_DP","pinky_MC"}
for _,finger in ipairs({"index","middle","ring","pinky"}) do
  for _,link in ipairs({"MCP_VL","PP","MP","DP"}) do bodies[#bodies+1]=finger.."_"..link end
end
for _,body in ipairs(bodies) do
  hand[#hand+1]=('        over "right_%s" (\n            delete apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI", "PhysicsFilteredPairsAPI"]\n        )\n        {\n            over "collisions" (active = false) {}\n        }\n'):format(body)
end
for _,finger in ipairs({"thumb","index","middle","ring","pinky"}) do
  hand[#hand+1]=([[        over "right_%s_elastomer" (
            delete apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI"]
        )
        {
            over "collisions"
            {
                over "node_"
                {
                    over "mesh_" (
                        delete apiSchemas = ["PhysicsCollisionAPI", "PhysxCollisionAPI", "PhysxConvexHullCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxConvexDecompositionCollisionAPI"]
                    )
                    {
                        bool physics:collisionEnabled = false
                    }
                }
            }
        }
]]):format(finger)
end
hand[#hand+1]="    }\n}\n"
outputs["sharpa_tool.usda"]=table.concat(hand)

local ir={0,0,0,1}
local down={1,0,0,0}
local function arm_frames(a,b,aq,bq,side)
  return inchworm.frames(a,b,aq,bq,side,twist,rotate)
end
local arm_groups=arm_frames({-.61,0,0},{.61,0,0},down,down,-1)
local arm,group_map={},{}
for _,g in ipairs(arm_groups) do group_map[g[1]]={} end
inchworm.model(group_map,solid)
for _,g in ipairs(arm_groups) do
  for _,s in ipairs(group_map[g[1]]) do arm[#arm+1]=s end
end
local arm_root="AresInchworm"
local assembly={usd_header(arm_root,"Reversible seven-axis inchworm with separated dock, pitch and structural tube roll drives."),looks(arm_root,arm)}
for _,g in ipairs(arm_groups) do
  assembly[#assembly+1]=group(arm_root,g[1],g[2],g[3],group_map[g[1]],true)
end
assembly[#assembly+1]="}\n"
outputs["rail_arm.usda"]=table.concat(assembly)

local carriage={}
railkit.carriage(carriage,solid)
local carriage_root="AresRailCarriage"
outputs["rail_carriage.usda"]=usd_header(carriage_root,
  "Compact captive V-roller carriage with a recessed arm dock. Travel is local X; the dock plane is local Y = 0.")
  ..looks(carriage_root,carriage)..solids(carriage_root,carriage,4).."}\n"

local lift={}
local function liftpart(id,p,s,material,shape)
  solid(lift,id,p,s,material,"rack",nil,shape)
end
for i,side in ipairs({-1,1}) do
  liftpart("Spine_"..i,{side*.138,2.64,-.064},{.073,3.56,.110},"anodized")
  liftpart("RaceBacking_"..i,{side*.084,2.61,-.028},{.080,3.50,.062},"shell_metal")
  liftpart("LowerStile_"..i,{side*.138,.745,.021},{.057,.267,.080},"anodized")
  liftpart("Roller_"..i,{side*.109,.611,.029},{.083,.084,.093},"rubber","cylinder")
  liftpart("Spindle_"..i,{side*.111,4.385,0},{.065,.069,.074},"nickel","cylinder")
end
local lift_races={}
railkit.races(lift_races,solid,3.50)
install(lift,"Lift_",{0,2.61,rack.dock_z-rack.mast_z},{.5,.5,.5,.5},lift_races)
liftpart("Foot",{0,.622,.030},{.326,.105,.119},"steel")
liftpart("Crown",{0,4.407,-.025},{.372,.150,.146},"anodized")
liftpart("PowerChain",{.145,2.62,-.123},{.042,3.44,.037},"rubber")
liftpart("LinearScale",{0,2.59,.024},{.029,3.48,.006},"ink")
for stripe=0,17 do
  liftpart("ScaleMark_"..stripe,{0,.866+stripe*.192,.028},{stripe%4==0 and .028 or .013,.013,.003},
    stripe%4==0 and "trim" or "nickel")
end
local lift_root="AresRackMast"
outputs["rack_mast.usda"]=usd_header(lift_root,"Rear cross-travel mast with a vertical roller guide and ruler.")
  ..looks(lift_root,lift)..solids(lift_root,lift,4).."}\n"

local function pose_ops(p,r,indent)
  return indent.."double3 xformOp:translate = "..vec(p).."\n"..indent.."quatd xformOp:orient = "..
    vec({r[4],r[1],r[2],r[3]}).."\n"..indent..'uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]\n'
end
local function reference(id,file,p,r,children)
  return ('    def Xform "%s" (prepend references = @./%s@)\n    {\n'):format(id,file)
    ..(p and pose_ops(p,r,"        ") or "")..(children or "").."    }\n"
end
local sample={}
railkit.track(sample,solid,.90,.252,{-.331,.331},false)
local interface_root="AresRailInterface"
outputs["rail_interface.usda"]=usd_header(interface_root,"Short section of the Ares roof and wall guide with its carriage in place.")
  ..looks(interface_root,sample)..group(interface_root,"Guide",{0,0,0},ir,sample,true)
  ..reference("Carriage","rail_carriage.usda").."}\n"

local layout={usd_header("Ares","Ares greenhouse visual assembly. Relative references; arms are posed in a static inspection setup."),
  reference("Habitat","habitat.usda")}
layout[#layout+1]=reference("Rack_Mast","rack_mast.usda",{rack.home_x,0,rack.mast_z},ir)
layout[#layout+1]=reference("Rack_Carriage","rail_carriage.usda",{rack.home_x,rack.top,rack.dock_z},{.5,.5,.5,.5})
layout[#layout+1]=reference("Grid_Trolley","rail_carriage.usda",{rack.home_x,4.479,rack.mast_z},{1,0,0,0})
for _,kind in ipairs({"lettuce","spinach","radish","strawberry"}) do
  local leaves={}
  local root="RackLeaf_"..kind
  for j=1,10 do
    local a=j*2.399963
    local angle=.94-j*.051
    local l=.095-j*.0036
    local q=twist({0,math.sin(a*.5),0,math.cos(a*.5)},{math.sin(angle*.5),0,0,math.cos(angle*.5)})
    local aspect=({lettuce=.86,spinach=.62,radish=.39,strawberry=.62})[kind]
    solid(leaves,"Leaf_"..j,{0,.009+j*.003,0},{l*aspect,l,.034},"crop_"..kind,"crop",q,"leaf")
    local blade=leaves[#leaves]
    blade.rows,blade.cols,blade.cell,blade.seed,blade.flip=4,3,j%4,j*3,kind=="lettuce"
  end
  outputs["rack_leaf_"..kind..".usda"]=usd_header(root,"Leafy plug reused across the stacked NFT decks.")
    ..looks(root,leaves)..solids(root,leaves,4).."}\n"
end
for _,tray in ipairs(trays) do
  if not tray.service then
    local file="rack_leaf_"..(tray.species=="red_beet" and "spinach" or tray.species)..".usda"
    for i,site in ipairs(tray.slots) do
      local a=i*2.399963
      layout[#layout+1]=reference(tray.id.."_Plant_"..i,file,site,{0,math.sin(a*.5),0,math.cos(a*.5)})
    end
  end
end
local function arm_pose(id,p1,p2,loaded,elbow_side)
  local op={}
  for _,t in ipairs(arm_frames(p1,p2,down,loaded and ir or down,elbow_side)) do
    op[#op+1]='        over "'..t[1]..'"\n        {\n'..pose_ops(t[2],t[3],"            ").."        }\n"
  end
  layout[#layout+1]=reference(id,"rail_arm.usda",nil,nil,table.concat(op))
end
local y=design.rail_y
layout[#layout+1]=reference("Plants","crop_canopy.usda")
local datum_a,datum_b,datum_c={-2.5,y,-1.7},{-1.25,y,-1.7},{2.5,y,-2.65}
local tool={1.36,2.0,datum_c[3]}
arm_pose("Arm_Inspection",datum_a,datum_b,false,-1)
arm_pose("Arm_Working",datum_c,{tool[1],tool[2]+top,tool[3]},true,1)
layout[#layout+1]=reference("Working_Hand","sharpa_tool.usda",tool,ir)
for i,x in ipairs(rails) do
  local pos=x==datum_a[1] and datum_a or x==datum_b[1] and datum_b or x==datum_c[1] and datum_c
    or {x,y,-3.2+.57*(i-1)}
  layout[#layout+1]=reference("Roof_Carriage_"..i,"rail_carriage.usda",pos,railkit.roof_frame)
end
for _,rail in ipairs(wall_rails) do
  layout[#layout+1]=reference("Wall_Carriage_"..rail.id,"rail_carriage.usda",rail.origin,railkit.mount_frame(rail.normal))
end
layout[#layout+1]="}\n"
outputs["ares_greenhouse.usda"]=table.concat(layout)

for name, data in pairs(outputs) do write_output(name,data) end
