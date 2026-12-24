local R={roller_y=-.196,roller_z=.092,throat=.028}
local pi,k=math.pi,math.sqrt(.5)
local qx={0,0,-k,k}
local qz={k,0,0,k}

function R.mount_frame(normal)
  local x,z=normal[1],normal[3]
  return x>0 and {-.5,-.5,-.5,.5} or x<0 and {-.5,.5,.5,.5}
    or z>0 and {0,k,k,0} or {-k,0,0,k}
end
R.roof_frame={k,0,k,0}

local function kit(list,solid)
  local function box(id,p,s,material,q,shape,params)
    solid(list,id,p,s,material,"rail_hardware",q,shape)
    local part=list[#list]
    for key,value in pairs(params or {}) do part[key]=value end
  end
  local function round(id,p,d,h,material,q,hole,n)
    box(id,p,{d,h,d},material,q,hole and "annulus" or "cylinder",{inner=hole,segments=n or 32})
  end
  local function bolt(id,p,d,h,q)
    round(id,p,d,h,"nickel",q,nil,8)
  end
  return box,round,bolt
end

function R.races(list,solid,extent)
  local box=kit(list,solid)
  for i,s in ipairs({-1,1}) do
    local z=.052*s
    local section={{-.018,-.012},{.018,-.012},{.015,0},{0,.012},{-.015,0}}
    if s<0 then
      local reversed={}
      for j=#section,1,-1 do reversed[#reversed+1]={section[j][1],-section[j][2]} end
      section=reversed
    end
    box("HardenedRace_"..i,{0,R.roller_y,z},{extent,.036,.024},"nickel",nil,"rail_profile",{outline=section})
  end
end

function R.linear(list,solid,extent)
  local box=kit(list,solid)
  box("ExtrudedWeb",{0,-.238,0},{extent,.075,.088},"anodized")
  box("SlottedBeam",{0,-.210,0},{extent,.035,.100},"steel")
  box("EncoderCarrier",{0,-.184,0},{extent,.012,.040},"ink")
  box("EncoderTape",{0,-.177,0},{extent,.003,.020},"nickel")
  R.races(list,solid,extent)
end

function R.track(list,solid,extent,limit,supports,wall)
  local box,round,bolt=kit(list,solid)
  R.linear(list,solid,extent)
  for i,s in ipairs({-1,1}) do
    local x=s*(limit+.194)
    box("StopBracket_"..i,{x,-.223,0},{.047,.113,.136},"anodized")
    round("HydraulicBuffer_"..i,{x-s*.015,-.152,0},.046,.044,"rubber",qx)
    round("BufferStem_"..i,{x-s*.030,-.152,0},.020,.025,"nickel",qx)
    box("TravelWitness_"..i,{x,-.167,.061},{.032,.024,.004},"trim")
    bolt("StopScrew_"..i,{x,-.173,-.042},.018,.010)
  end
  for i,x in ipairs(supports) do
    local id="Support_"..i
    box(id.."_Saddle",{x,-.272,0},{.129,.048,.155},"anodized")
    box(id.."_Bridge",{x,wall and -.512 or -.322,0},
      {.075,wall and .453 or .074,.071},"steel")
    box(id.."_BackingPlate",{x,wall and -.752 or -.359,0},{.167,.028,.141},"anodized")
    for j,z in ipairs({-.058,.058}) do
      bolt(id.."_SaddleBolt_"..j,{x,-.247,z},.023,.013)
      bolt(id.."_BackingBolt_"..j,{x,wall and -.733 or -.342,z},.024,.016)
    end
  end
end

function R.dock(list,solid)
  local box,round,bolt=kit(list,solid)
  round("SwivelBearing",{0,-.0635,0},.207,.018,"nickel",nil,.71,48)
  round("DockFlange",{0,-.022,0},.209,.033,"anodized")
  round("DatumRing",{0,-.006,0},.202,.012,"nickel",nil,.718,64)
  round("SealLand",{0,-.008,0},.146,.008,"rubber",nil,.845,48)
  round("ContactBed",{0,-.014,0},.118,.014,"ink")
  round("PilotRecess",{0,-.008,0},.048,.007,"anodized")
  for i=0,11 do
    local a=i*pi/6
    round("Pogo_"..i,{.034*math.cos(a),-.004,.034*math.sin(a)},.008,.009,"gold",nil,nil,16)
  end
  for i=1,3 do
    local a=i*2*pi/3
    bolt("RingBolt_"..i,{.084*math.cos(a),-.0007,.084*math.sin(a)},.013,.002)
    local q={0,-math.sin(a/2),0,math.cos(a/2)}
    box("LockWitness_"..i,{.077*math.cos(a),-.0004,.077*math.sin(a)},{.010,.0006,.002},"ink",q)
  end
end

function R.carriage(list,solid)
  local box,round,bolt=kit(list,solid)
  box("BridgeCasting",{0,-.131,0},{.320,.047,.224},"anodized",nil,nil,{hero=true,bevel=.014})
  box("ServoCase",{0,-.081,0},{.228,.054,.166},"carbon",nil,nil,{hero=true,bevel=.010})
  box("DockCarrier",{0,-.055,0},{.206,.031,.207},"shell_metal",nil,nil,{hero=true,bevel=.009})
  box("EncoderPickup",{0,-.166,0},{.054,.014,.033},"ink")
  for i,s in ipairs({-1,1}) do
    local z=R.roller_z*s
    box("BogieTie_"..i,{0,-.165,z},{.266,.019,.042},"steel",nil,nil,{hero=true,bevel=.006})
    box("SideCover_"..i,{0,-.125,s*.112},{.140,.033,.011},"shell_metal",nil,nil,{hero=true,bevel=.004})
    box("StatusStrip_"..i,{.026,-.121,s*.119},{.031,.006,.003},"signal")
    for j,x in ipairs({-.105,.105}) do
      local y=R.roller_y
      local t=R.throat
      local profile={{-.019,.030},{-.016,.036},{-.012,.036},{-.003,t},{0,t},
        {.003,t},{.012,.036},{.016,.036},{.019,.030}}
      for _,p in ipairs(profile) do p[3],p[4]=p[2],0 end
      box("Roller_"..i.."_"..j,{x,y,z},{.072,.038,.072},"nickel",nil,"loft",{profile=profile})
      round("BearingSeal_"..i.."_"..j,{x,y-.020,z},.044,.004,"ink",nil,.65)
      round("Spindle_"..i.."_"..j,{x,y-.023,z},.029,.025,"anodized")
      bolt("AxleCap_"..i.."_"..j,{x,y-.037,z},.021,.008)
      bolt("CarrierScrew_"..i.."_"..j,{x,-.103,z},.014,.007)
    end
  end
  for i,x in ipairs({-.153,.153}) do
    round("GreasePort_"..i,{x,-.095,0},.023,.017,"nickel",qx)
    box("BumpPad_"..i,{x,-.152,0},{.018,.031,.061},"rubber")
  end
  R.dock(list,solid)
end

return R
