local I={link=1.51,wrist=.36,dock=.128,roll=.194}
local pi,k=math.pi,math.sqrt(.5)
local qx={0,0,-k,k}
local qz={k,0,0,k}
local turn={0,-k,0,k}
local zero={0,0,0}
local flip={1,0,0,0}
local function about(axis,angle)
  local h,s=angle/2,{}
  for i=1,3 do s[i]=axis[i]*math.sin(h) end
  s[4]=math.cos(h)
  return s
end
local X,Y,Z={1,0,0},{0,1,0},{0,0,1}

function I.frames(a,b,aq,bq,side,compose,rotate)
  local shoulder={a[1],a[2]-I.wrist,a[3]}
  local wrist={b[1],b[2]+(bq[4]==1 and I.wrist or -I.wrist),b[3]}
  local dx,dy=wrist[1]-shoulder[1],wrist[2]-shoulder[2]
  local chord=math.sqrt(dx*dx+dy*dy)
  local reach=math.sqrt(I.link^2-chord^2/4)*side/chord
  local elbow={(shoulder[1]+wrist[1])/2-dy*reach,(shoulder[2]+wrist[2])/2+dx*reach,a[3]}
  local function line(p,q) return about(Z,math.atan(p[1]-q[1],q[2]-p[2])) end
  local la,lb=line(shoulder,elbow),line(elbow,wrist)
  local arch=about(Y,pi/2)
  local return_arch=about(Y,-pi/2)
  local function point(p,q,d)
    local v=rotate(q,{0,d,0})
    return {p[1]+v[1],p[2]+v[2],p[3]+v[3]}
  end
  return {
    {"Head_A",a,aq},
    {"Neck_A",point(a,aq,I.dock),compose(aq,arch)},
    {"Pitch_A",shoulder,compose(la,return_arch)},
    {"Link_A",shoulder,la},
    {"Elbow",elbow,lb},
    {"Link_B",wrist,compose(lb,flip)},
    {"Pitch_B",wrist,compose(compose(lb,flip),bq[4]==1 and return_arch or arch)},
    {"Neck_B",point(b,bq,I.dock),compose(bq,arch)},
    {"Head_B",b,bq},
  }
end

function I.model(g,solid)
  local function part(list,id,p,s,m,q,shape,detail)
    solid(list,id,p,s,m,"arm",q,shape)
    local v=list[#list]
    v.hero=true
    for key,value in pairs(detail or {}) do v[key]=value end
  end
  local function cylinder(list,id,p,d,l,material,q,hole)
    part(list,id,p,{d,l,d},material,q,hole and "annulus" or "cylinder",{segments=48,inner=hole})
  end
  local function cover(list,id,material,profile,q,round)
    part(list,id,zero,{1,1,1},material,q,"loft",{profile=profile,roundness=round or .84})
  end
  local function fasteners(list,id,center,axis,r,diam,qty)
    for n=1,qty do
      local u,v=r*math.cos(2*pi*n/qty),r*math.sin(2*pi*n/qty)
      local p={table.unpack(center)}
      if axis==1 then p[2],p[3]=p[2]+u,p[3]+v
      elseif axis==2 then p[1],p[3]=p[1]+u,p[3]+v
      else p[1],p[2]=p[1]+u,p[2]+v end
      part(list,id..n,p,{diam,.004,diam},"nickel",axis==1 and qx or axis==3 and qz or nil,"cylinder",{segments=8})
    end
  end
  for _,side in ipairs({"A","B"}) do
    local head,neck,pitch,link=g["Head_"..side],g["Neck_"..side],g["Pitch_"..side],g["Link_"..side]
    cylinder(head,"KinematicSeat",{0,.012,0},.196,.024,"nickel",nil,.71)
    cylinder(head,"DockLiner",{0,.016,0},.137,.022,"ink",nil,.68)
    cylinder(head,"ConnectorBackplane",{0,.028,0},.099,.022,"anodized")
    fasteners(head,"SeatLock_",{0,.008,0},2,.084,.013,6)
    for i=1,6 do
      local a=i*pi/3
      cylinder(head,"Contact_"..i,{.034*math.cos(a),.017,.034*math.sin(a)},.008,.009,"gold")
    end
    cover(head,"HermeticController","robot_enamel",{
      {.023,.092,.090,0},{.035,.103,.096,0},{.069,.102,.093,0},
      {.095,.087,.081,0},{.110,.063,.060,0},{.114,.061,.059,0},
    },nil,.76)
    cylinder(head,"BaseRollSeal",{0,.119,0},.119,.010,"rubber",nil,.71)
    cylinder(head,"BaseRollJournal",{0,.127,0},.086,.015,"nickel")
    part(head,"CameraWindow",{0,.059,.093},{.096,.037,.010},"ink",nil,"box",{bevel=.004})
    for i,x in ipairs({-.027,.027}) do
      local p={x,.059,.099}
      cylinder(head,"StereoBezel_"..i,p,.026,.004,"anodized",qz,.74)
      cylinder(head,"CameraOptic_"..i,{x,.059,.101},.018,.003,"bluecell",qz)
    end
    part(head,"LatchStatus",{0,.084,.087},{.041,.006,.003},"signal",nil,"box")

    local p=I.wrist-I.dock
    cylinder(neck,"RollOutputCollar",{0,.013,0},.135,.018,"anodized",nil,.70)
    cover(neck,"CurvedInputCasting","robot_enamel",{
      {.010,.056,.059,.004},{.025,.064,.061,.011},{.061,.061,.058,.022},
      {.103,.055,.058,.041},{.148,.051,.056,.063},{.191,.061,.054,.072},
      {.220,.076,.056,.074},{.251,.063,.053,.074},
    },turn)
    cylinder(neck,"PitchInputRotor",{-.078,p,0},.185,.104,"robot_enamel",qx,.58)
    cylinder(neck,"PitchInputBackSeal",{-.134,p,0},.158,.009,"rubber",qx,.82)
    cylinder(neck,"PitchEndCap",{-.145,p,0},.152,.017,"robot_enamel",qx)
    fasteners(neck,"PitchCapScrew_",{-.155,p,0},1,.061,.011,5)
    cylinder(neck,"PitchTrunnion",{0,p,0},.105,.056,"nickel",qx)

    cylinder(pitch,"PitchOutputRotor",{.077,0,0},.185,.105,"robot_enamel",qx,.59)
    cylinder(pitch,"PitchOutputSeal",{.135,0,0},.161,.010,"rubber",qx,.78)
    cylinder(pitch,"PitchOutputCap",{.145,0,0},.149,.014,"robot_enamel",qx)
    fasteners(pitch,"OutputCapScrew_",{.154,0,0},1,.060,.010,5)
    cover(pitch,"OutputYoke","robot_enamel",{
      {.025,.058,.053,-.075},{.057,.069,.056,-.073},{.093,.060,.055,-.068},
      {.128,.056,.052,-.049},{.160,.054,.050,-.027},{.181,.059,.052,-.006},
    },turn)
    cylinder(pitch,"TubeRollSeal",{0,.184,0},.127,.012,"rubber",nil,.75)
    cylinder(pitch,"TubeRollJournal",{0,.194,0},.083,.020,"nickel")

    local l=I.link
    cover(link,"WoundStructuralTube","robot_enamel",{
      {.198,.056,.056,0},{.212,.063,.062,0},{.245,.071,.068,0},{.281,.073,.069,0},
      {.577,.076,.072,0},{.907,.074,.068,0},{l-.348,.068,.064,0},
      {l-.265,.067,.059,.012},{l-.215,.067,.053,.043},{l-.167,.073,.051,.071},
      {l-.125,.078,.050,.092},{l-.064,.073,.043,.104},{l-.034,.065,.044,.104},
    })
    cylinder(link,"TubeFerrule",{0,.234,0},.142,.022,"anodized",nil,.88)
    cylinder(link,"WiperRing",{0,.249,0},.145,.009,"ink",nil,.89)
    cylinder(link,"ElbowSplitRotor",{0,l,.081},.243,.118,"robot_enamel",qz,.58)
    cylinder(link,"ElbowFaceGasket",{0,l,.145},.214,.009,"rubber",qz,.81)
    cylinder(link,"ElbowEndCap",{0,l,.153},.204,.013,"robot_enamel",qz)
    cylinder(link,"ElbowEncoderPlate",{0,l,.162},.089,.008,"anodized",qz)
    fasteners(link,"ElbowCoverScrew_",{0,l,.162},3,.084,.011,6)
    part(link,"SerialPlate",{0,.533,.072},{.095,.135,.006},"anodized",nil,"box")
    part(link,"CalibrationStripe",{0,.588,.076},{.068,.009,.002},"pearl",nil,"box")
    for i=1,3 do
      part(link,"SerialLegendLine_"..i,{0,.565-i*.019,.076},{.063-(i%2)*.018,.005,.002},"nickel",nil,"box")
    end
    for i,y in ipairs({.482,.582}) do
      fasteners(link,"PlateScrew_"..i.."_",{0,y,.077},3,.031,.007,2)
    end
  end
  cylinder(g.Elbow,"CrossRollerHub",zero,.171,.037,"anodized",qz,.58)
  cylinder(g.Elbow,"HollowElbowAxle",zero,.121,.100,"nickel",qz,.64)
end

return I
