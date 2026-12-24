local D={}
local pi=math.pi
local k=math.sqrt(.5)
local qx={0,0,-k,k}
local qz={k,0,0,k}
local qn={-k,0,0,k}

local function xyz(p,x,y,z) return {p[1]+x,p[2]+y,p[3]+z} end
local function mul(p,x) return {p[1]*x,p[2]*x,p[3]*x} end
local function add(a,b) return {a[1]+b[1],a[2]+b[2],a[3]+b[3]} end

local function kit(dst,solid,member)
  local function box(id,p,size,m,q,hero)
    solid(dst,id,p,size,m,"detail",q,"box")
    dst[#dst].hero=hero
  end
  local function cylinder(id,p,d,l,material,q,segments)
    solid(dst,id,p,{d,l,d},material,"detail",q,"cylinder")
    dst[#dst].segments=segments
  end
  local function ring(id,p,d,l,hole,material,q,segments)
    solid(dst,id,p,{d,l,d},material,"detail",q,"annulus")
    dst[#dst].inner=hole
    dst[#dst].segments=segments
  end
  local function rod(id,a,b,d,material)
    member(dst,id,a,b,d,d,material,"detail")
    dst[#dst].shape="cylinder"
    dst[#dst].segments=16
  end
  local function wear(id,p,s,material,q)
    solid(dst,id,p,s,material,"detail",q,"sphere")
  end
  return box,cylinder,ring,rod,wear
end

local function panel_legend(box,name,text,x,y,z,scale,color)
  local letters={
    A={"01110","11011","11011","11111","11011"}, R={"11110","11011","11110","11011","11011"},
    E={"11111","11000","11110","11000","11111"}, S={"01111","11000","01110","00011","11110"},
    C={"01111","11000","11000","11000","01111"}, P={"11110","11011","11110","11000","11000"},
    U={"11011","11011","11011","11011","01110"}, T={"11111","01110","01110","01110","01110"},
    L={"11000","11000","11000","11000","11111"}, N={"11011","11111","11011","11011","11011"},
    M={"11011","11111","11111","11011","11011"}, I={"11111","01110","01110","01110","11111"},
    O={"01110","11011","11011","11011","01110"}, K={"11011","11110","11100","11110","11011"},
    ["0"]={"01110","11011","11011","11011","01110"}, ["1"]={"00100","01100","00100","00100","01110"},
    ["2"]={"11110","00011","01110","11000","11111"}, ["3"]={"11110","00011","01110","00011","11110"},
    ["4"]={"11011","11011","11111","00011","00011"}, ["5"]={"11111","11000","11110","00011","11110"},
    ["-"]={"00000","00000","01110","00000","00000"},[" "]={}
  }
  for i=1,#text do
    local bits=letters[text:sub(i,i)] or {}
    for row,line in ipairs(bits) do
      local col=1
      while col<=#line do
        if line:sub(col,col)=="1" then
          local past=col+1
          while line:sub(past,past)=="1" do past=past+1 end
          box(name.."_"..i.."_"..row.."_"..col,
            {x+((i-1)*6+((col+past-1)/2-1))*scale,y-(row-1)*scale,z},
            {(past-col)*scale*.99,scale*.97,.006},color)
          col=past
        else col=col+1 end
      end
    end
  end
end

function D.habitat(list,design,solid,member,land_height)
  local box,bolt,ring,rod,leaf=kit(list,solid,member)
  for side=0,1 do
    local sign=side==0 and -1 or 1
    local x=sign*7.42
    for i=0,5 do
      local z=-6.48+i*2.56
      local id="AnchorShoe_"..side.."_"..i
      box(id,{x,.450,z},{.41,.066,.57},"anodized")
      for j,dx in ipairs({-.125,.125}) do
        for l,dz in ipairs({-.186,.186}) do
          bolt(id.."_Stud_"..j.."_"..l,{x+dx,.494,z+dz},.059,.029,"nickel",nil,6)
        end
      end
      local start={x,.494,z-.18}
      local dest={x,1.58,z}
      rod(id.."_Brace",start,dest,.062,"steel")
    end
    local west=side==0
    box("KickRail_"..side,{x,.78,0},{.072,.60,14.57},west and "nickel" or "steel")
    box("SealChannel_"..side,{x-side*.014,3.98,0},{.16,.128,15.46},"rubber")
    rod("UtilityMain_"..side,{x-sign*.13,.68,-6.8},{x-sign*.13,.68,6.8},.103,"conduit")
    for i=1,10 do
      local z=-6.6+i*1.21
      ring("ManifoldClamp_"..side.."_"..i,{x-sign*.13,.68,z},.145,.052,.72,"steel",qz)
    end
  end
  for i=1,15 do
    local z=-6.76+(i-1)*.92
    box("AislePanel_"..i,{0,.451,z},{4.60,.024,.892},"tread")
    for j,x in ipairs({-2.18,2.18}) do
      bolt("AisleFastener_"..i.."_"..j,{x,.463,z+.346},.034,.010,"nickel",nil,8)
      box("AisleGrip_"..i.."_"..j,{x,.468,z-.18},{.09,.009,.42},"rubber")
    end
  end

  local rack_numbers={}
  for index, tray in ipairs(design.trays) do
    if tray.service then rack_numbers[tray.bank]=index end
    local p=tray.p
    local id=tray.id
    local half=tray.perimeter and 1.023 or (tray.role=="nursery" and 1.01 or 1.21)
    local inward=p[1]>0 and -1 or 1
    local h=math.sqrt(.5)
    local function aisle_box(label,local_pos,size,material)
      box(label,{p[1]+inward*local_pos[3],p[2]+local_pos[2],p[3]-inward*local_pos[1]},
        size,material,{0,inward*h,0,h})
    end
    if tray.perimeter then
      aisle_box(id.."_TierTag",{-.20,-.050,half},{.25,.069,.015},"anodized")
      panel_legend(aisle_box,id.."_Badge",("T-%02d"):format(tray.tier),-.28,-.033,half+.009,.005,"pearl")
    else
      aisle_box(id.."_EquipmentTag",{-.23,-.052,half+.006},{.283,.072,.016},"anodized")
      panel_legend(aisle_box,id.."_Badge",("R%02d-%d"):format(rack_numbers[tray.bank],tray.tier),
        -.338,-.036,half+.016,.0055,"pearl")
      aisle_box(id.."_TierStripe",{.246,-.051,half+.004},{.39,.012,.014},
        ({"tank","nickel","trim"})[tray.tier])
    end
    if not tray.service then goto next_tray end
    for i,pos in ipairs(tray.slots) do
      local label=id.."_NetPot_"..i
      local core=i<=12
      ring(label.."_Rim",xyz(pos,0,.005,0),core and .155 or .118,.039,.77,"nickel",nil,core and 20 or 12)
      if core then
        ring(label.."_Insert",xyz(pos,0,-.009,0),.131,.034,.81,"rubber",nil,20)
      end
      bolt(label.."_Substrate",xyz(pos,0,-.023,0),core and .105 or .080,.046,"root",nil,core and 16 or 12)
      local planted=tray.role=="nursery" and (not core or i<=12-tray.vacant)
        or tray.role~="nursery" and i>tray.vacant
      if tray.initial_days>0 and planted then
        local nursery=tray.role=="nursery"
        local crop=tray.species=="red_beet" and "spinach" or tray.species
        local aspect=({lettuce=.89,radish=.28,spinach=.56,strawberry=.56})[crop]
        local scale=(nursery and .55 or .83+math.min(.28,tray.initial_days/120))
          *(core and 1 or .73+((i*3+index*11)%7)*.025)
        local length=({lettuce=.245,radish=.26,spinach=.24,strawberry=.22})[crop]
        local leaves=nursery and 5 or core and 9 or 7
        for j=1,leaves do
          local a=j*2.399963+(i+index)*.48
          local dx,dz=math.cos(a),math.sin(a)
          local reach=length*scale*(1.15-.54*j/leaves+.17*math.sin(i*3+j))
          local stalk=(crop~="lettuce" and .062 or .013)*scale
          local dir={dx,.38+.92*(j/leaves)^1.8,dz}
          local n=math.sqrt(dir[1]^2+dir[2]^2+dir[3]^2)
          for k_=1,3 do dir[k_]=dir[k_]/n end
          local m=math.sqrt(2*(1+dir[2]))
          local roll=(-a-pi*.5)*.5
          local c,s=math.cos(roll),math.sin(roll)
          local q={(dir[3]*c+dir[1]*s)/m,m*.5*s,(-dir[1]*c+dir[3]*s)/m,m*.5*c}
          local base=xyz(pos,0,.025,0)
          local tip=xyz(base,dir[1]*stalk,dir[2]*stalk,dir[3]*stalk)
          if crop~="lettuce" then rod(label.."_LeafStalk_"..j,base,tip,.008*scale,"leaf_dark") end
          solid(list,label.."_Leaf_"..j,tip,{reach*aspect,reach,.050*scale},"crop_"..crop,"detail",q,"leaf")
          local blade=list[#list]
          blade.seed=(i+1)*j*1.173
          blade.cell=(i+index+3*j)%4
          blade.flip=crop=="lettuce"
          if not core then
            blade.rows,blade.cols=4,3
          end
        end
        if tray.species=="strawberry" then
          leaf(label.."_Fruit",xyz(pos,.080,.063,-.087),{.049,.057,.044},"berry",nil)
          leaf(label.."_Calyx",xyz(pos,.081,.090,-.087),{.055,.014,.046},"leaf_dark",nil)
        end
      end
    end
    ::next_tray::
  end

  local p=design.stations.loop
  for i, dz in ipairs({-.311,.311}) do
    local x=p[1]+.76
    local z=p[3]+dz
    local id="WaterLoop_"..i
    bolt(id.."_PressureTank",{x,.861,z},.31,.68,"tank",nil,32)
    bolt(id.."_Dome",{x,1.212,z},.25,.100,"nickel",nil,32)
    rod(id.."_Feed",{x,1.26,z},{x,1.435,z},.060,"conduit")
    ring(id.."_CouplingIn",{x,1.338,z},.09,.064,.61,"nickel")
    for j,y in ipairs({.639,.959}) do
      ring(id.."_TankBand_"..j,{x,y,z},.332,.042,.90,"anodized")
    end
  end
  rod("WaterLoop_Header",{p[1]+.76,1.437,p[3]-.37},{p[1]+.76,1.437,p[3]+.43},.065,"conduit")
  box("WaterLoop_Bus",{p[1]+.59,1.13,p[3]+.428},{.33,.33,.13},"ivory")
  box("WaterLoop_Display",{p[1]+.59,1.17,p[3]+.501},{.24,.131,.009},"ink")
  for i=1,3 do
    bolt("WaterLoop_Status_"..i,{p[1]+.51+i*.046,1.158,p[3]+.508},.017,.009,i==3 and "trim" or "signal",qz,16)
  end

  p=xyz(design.stations.air,1.03,0,0)
  box("AirHandler_Enclosure",xyz(p,0,.14,.12),{.94,.957,.675},"ivory",nil,true)
  box("AirHandler_Face",xyz(p,0,.14,.477),{.825,.825,.055},"anodized",nil,true)
  for r=1,11 do
    box("AirHandler_Louvre_"..r,xyz(p,0,.350-r*.054,.515),{.722,.020,.055},"steel",{math.sin(.198),0,0,math.cos(.198)})
    for j,x in ipairs({-.361,.361}) do
      bolt("AirHandler_Rivet_"..r.."_"..j,xyz(p,x,.350-r*.054,.549),.024,.010,"nickel",qz,8)
    end
  end
  box("AirHandler_Title",xyz(p,0,.493,.517),{.562,.11,.012},"ink")
  panel_legend(box,"AirHandler_Label","ARES AIR",p[1]-.230,p[2]+.519,p[3]+.525,.010,"pearl")
  rod("SwitchedDuct_A",xyz(p,.261,.62,.14),xyz(p,.261,2.42,.14),.295,"conduit")
  rod("SwitchedDuct_B",xyz(p,.261,2.42,.14),xyz(p,.261,2.42,1.34),.295,"conduit")
  for i=1,3 do
    ring("DuctCuff_"..i,xyz(p,.261,.72+i*.48,.14),.341,.069,.86,"nickel",nil,32)
  end

  p=design.stations.crate
  box("ColdStoreBase",xyz(p,0,-.395,0),{1.20,.652,.82},"ivory",nil,true)
  for i,s in ipairs({-1,1}) do
    box("ColdStore_Rim_"..i,xyz(p,s*.54,-.055,0),{.109,.205,.824},"rubber",nil,true)
    box("ColdStore_DripRail_"..i,xyz(p,s*.469,-.123,0),{.040,.038,.729},"nickel",nil,true)
  end
  box("ColdStore_Front",xyz(p,0,-.31,.428),{1.06,.729,.053},"anodized",nil,true)
  for i=1,3 do
    box("ColdStore_Seal_"..i,xyz(p,0,-.020-i*.143,.469),{.922,.037,.039},"rubber")
  end
  box("ColdStoreSign",xyz(p,0,-.15,.502),{.73,.12,.02},"ivory")
  panel_legend(box,"ColdStore_Label","ARES CROP",p[1]-.315,p[2]-.116,p[3]+.519,.011,"ink")
  for i,x in ipairs({-.32,.32}) do
    box("CrateHandle_"..i,xyz(p,x,.11,.40),{.25,.058,.056},"trim",nil,true)
    box("CrateForkPocket_"..i,xyz(p,x,-.619,.445),{.174,.087,.031},"ink")
  end

  p=design.stations.seed
  box("SeedMeter_Base",xyz(p,0,-.303,-.087),{.807,.495,.643},"shell_metal",nil,true)
  box("SeedMeter_DustGasket",xyz(p,0,-.035,-.087),{.705,.055,.569},"rubber",nil,true)
  for j,x in ipairs({-.226,.226}) do
    bolt("SeedMeter_Cassette_"..j,xyz(p,x,-.177,-.275),.161,.271,"ceramic",nil,32)
    ring("SeedMeter_Bayonet_"..j,xyz(p,x,-.026,-.275),.181,.041,.72,"nickel",nil,32)
    box("SeedMeter_Key_"..j,xyz(p,x,-.006,-.317),{.083,.022,.035},"rust_stop")
  end
  box("SeedMeter_Tray",xyz(p,0,-.033,.104),{.434,.034,.268},"nickel",nil,true)
  for k=1,5 do
    ring("SeedMeter_SingleCell_"..k,xyz(p,(k-3)*.061,-.013,.105),.043,.017,.64,"anodized",nil,16)
  end

  p=design.stations.waste
  box("WasteCassette_Floor",xyz(p,0,-.22,0),{.748,.077,.651},"shell_metal",nil,true)
  for i,s in ipairs({-1,1}) do
    box("WasteCassette_Side_"..i,xyz(p,s*.382,-.055,0),{.065,.337,.694},"anodized",nil,true)
    box("WasteCassette_Rim_"..i,xyz(p,s*.375,.111,0),{.088,.043,.694},"rubber")
    box("WasteCassette_End_"..i,xyz(p,0,-.066,s*.349),{.755,.32,.060},"anodized",nil,true)
  end

  for i,x in ipairs({9.35,11.44,13.53}) do
    for j,z in ipairs({-4.6,-1.7,1.2}) do
      local id=("PV_%d_%d"):format(i,j)
      local angle=math.rad(23)/2
      local q={math.sin(angle),0,0,math.cos(angle)}
      local sin,cos=math.sin(2*angle),math.cos(2*angle)
      local function cell(dx,dz,y) return {x+dx,.65-sin*dz+y*cos,z+cos*dz+y*sin} end
      for row=1,8 do
        for col=1,6 do
          local xy=(col-3.5)*.283
          local dz=(row-4.5)*.280
          box(id.."_Cell_"..row.."_"..col,cell(xy,dz,.032),{.267,.012,.267},
            (row+col+i)%3==0 and "bluecell_alt" or "bluecell",q)
          box(id.."_Busbar_"..row.."_"..col,cell(xy+.054,dz,.040),{.007,.004,.244},"nickel",q)
        end
      end
      for edge,x_ in ipairs({-.894,.894}) do
        box(id.."_LongFrame_"..edge,cell(x_,0,.016),{.049,.067,2.441},"nickel",q)
      end
      for edge,z_ in ipairs({-1.189,1.189}) do
        box(id.."_ShortFrame_"..edge,cell(0,z_,.016),{1.819,.067,.047},"nickel",q)
      end
      for leg,sgn in ipairs({-1,1}) do
        local bx=x+sgn*.59
        local foot={bx,land_height(bx,z)+.07,z}
        box(id.."_Skid_"..leg,foot,{.22,.095,1.79},"anodized")
        for i,zoff in ipairs({-.73,.73}) do
          bolt(id.."_GroundScrew_"..leg.."_"..i,xyz(foot,0,.057,zoff),.086,.034,"nickel",nil,6)
        end
        local shoe=cell(sgn*.59,-.84,-.051)
        rod(id.."_RakedStrut_"..leg,xyz(foot,0,.047,-.56),shoe,.095,"steel")
        rod(id.."_Tie_"..leg,xyz(foot,0,.047,.69),shoe,.048,"nickel")
        box(id.."_UndersideBeam_"..leg,cell(sgn*.59,0,-.074),{.096,.087,2.29},"steel",q)
      end
      local combiner=cell(0,-.53,-.147)
      box(id.."_Junction",combiner,{.251,.125,.177},"anodized",q,true)
      rod(id.."_Whip",combiner,{x-.89,.17,z-.52},.029,"cable")
      rod(id.."_Branch",{x-.89,.17,z-.52},{x-.89,.17,z-1.42},.045,"conduit")
      rod(id.."_Bus",{x-.89,.17,z-1.42},{x-2.95,.17,z-1.42},.052,"conduit")
    end
  end

  for side,sgn in ipairs({-1,1}) do
    local z=7.65*sgn
    box("HatchPort_"..side,{0,2.10,z},{1.21,.69,.095},"anodized",nil,true)
    box("HatchWindow_"..side,{0,2.10,z+.059*sgn},{1.04,.51,.035},"glass",nil,true)
    for i,x in ipairs({-.61,.61}) do
      box("HatchHinge_"..side.."_"..i,{x,1.42,z-.044*sgn},{.137,.452,.093},"steel",nil,true)
      bolt("HatchHinge_Pin_"..side.."_"..i,{x,1.42,z-.097*sgn},.076,.267,"nickel",nil,20)
    end
    for i=1,6 do
      box("HatchThreshold_"..side.."_"..i,{0,.442,z+sgn*.32+(i-3.5)*.064},{1.37,.038,.045},
        (i==1 or i==6) and "trim" or "anodized")
    end
  end

  for side,sign in ipairs({-1,1}) do
    local z0=sign*7.82
    local z1=sign*10.15
    local mid=(z0+z1)*.5
    local face={-1.42,-.95,0,.95,1.42}
    for i,x in ipairs({-1.48,1.48}) do
      box("Airlock_Liner_"..side.."_"..i,{x,1.71,mid},{.077,2.45,2.42},"shell_metal",nil,true)
      box("Airlock_Shield_"..side.."_"..i,{x*1.058,1.72,mid},{.115,2.31,2.14},"ceramic")
    end
    box("Airlock_Top_"..side,{0,2.96,mid},{3.04,.138,2.40},"shell_metal",nil,true)
    box("Airlock_Deck_"..side,{0,.385,mid},{3.09,.14,2.47},"steel",nil,true)
    for i,x in ipairs(face) do
      local id="Airlock_Frame_"..side.."_"..i
      box(id,{x,1.70,z1},{.084,2.56,.127},"bright")
      for j=0,5 do
        bolt(id.."_Bolt_"..j,{x,.58+j*.428,z1+.088*sign},.056,.032,"nickel",qz,8)
      end
    end
    box("Airlock_OuterGasket_"..side,{0,1.68,z1-sign*.035},{1.80,2.31,.089},"rubber",nil,true)
    box("Airlock_OuterLeaf_"..side,{0,1.68,z1+sign*.035},{1.69,2.22,.117},"shell_metal",nil,true)
    local room_door=sign>0 and "LOCK 01" or "LOCK 02"
    box("Airlock_Badge_"..side,{0,2.54,z1+sign*.101},{.81,.131,.020},"ink",nil,true)
    if sign>0 then panel_legend(box,"Airlock_Legend_"..side,room_door,-.293,2.575,z1+.115,.011,"pearl") end
    for i,y in ipairs({.78,1.69,2.45}) do
      bolt("Airlock_Hinge_"..side.."_"..i,{-.877,y,z1+sign*.083},.117,.236,"steel",nil,32)
      box("Airlock_BoltHousing_"..side.."_"..i,{.796,y,z1+sign*.086},{.116,.149,.087},"nickel")
    end
    ring("Airlock_PortholeRing_"..side,{-.22,1.98,z1+sign*.102},.445,.041,.75,"nickel",qz,40)
    bolt("Airlock_Porthole_"..side,{-.22,1.98,z1+sign*.117},.331,.031,"bluecell",qz,44)
    bolt("Airlock_ManualDog_"..side,{.39,1.42,z1+sign*.107},.112,.066,"rust_stop",qz,20)
    rod("Airlock_Handle_"..side,{.39,1.42,z1+sign*.181},{.624,1.42,z1+sign*.181},.046,"nickel")
    for i=1,4 do
      local d=.23+i*.194
      box("Airlock_Landing_"..side.."_"..i,{0,.28-.045*i,z1+sign*d},{2.54,.12,.19},"anodized")
      for j=1,5 do
        box("Airlock_LandingGrip_"..side.."_"..i.."_"..j,{(j-3)*.425,.344-.045*i,z1+sign*d},
          {.340,.012,.055},"rubber")
      end
    end
  end

end

function D.life_support(list,design,solid,member)
  local box,bolt,ring,rod=kit(list,solid,member)

  for side,sign in ipairs({-1,1}) do
    local z=-7.19
    local start,last=sign*1.81,sign*7.26
    local duct="ConditionedAir_"..side
    rod(duct.."_LowSupply",{start,.653,z},{last,.653,z},.307,"conduit")
    rod(duct.."_HighReturn",{start,4.96,z},{last,4.96,z},.398,"shell_metal")
    rod(duct.."_Riser",{last,.653,z},{last,4.96,z},.316,"shell_metal")
    for fitting=0,4 do
      local x=start+(last-start)*fitting/4
      ring(duct.."_LowFlange_"..fitting,{x,.653,z},.350,.053,.85,"nickel",qx,36)
      ring(duct.."_HighFlange_"..fitting,{x,4.96,z},.450,.055,.87,"nickel",qx,36)
      if fitting<4 then
        box(duct.."_Outlet_"..fitting,{x+sign*.43,.672,z+.159},{.432,.158,.046},"anodized")
        for blade=1,7 do
          box(duct.."_Louvre_"..fitting.."_"..blade,{x+sign*.43+(blade-4)*.053,.672,z+.185},
            {.017,.111,.011},"nickel")
        end
      end
    end
    box(duct.."_FilterShroud",{sign*6.86,1.56,7.36},{.69,1.68,.30},"ivory",nil,true)
    box(duct.."_FilterDrawer",{sign*6.86,1.61,7.19},{.62,.58,.056},"anodized",nil,true)
    for j=1,10 do
      box(duct.."_DrawerSlots_"..j,{sign*6.86,1.37+j*.044,7.156},{.51,.019,.016},"ink")
    end
  end

  for bank,x in ipairs({-5.31,5.31}) do
    local sign=x<0 and -1 or 1
    local id="Panel_UtilityBay_"..bank
    box(id.."_InsulatedCabinet",{x,1.30,-8.25},{3.11,2.52,1.124},"shell_metal",nil,true)
    box(id.."_SealedSkirt",{x,.262,-8.26},{3.24,.488,1.184},"anodized")
    for cassette=1,3 do
      local x0=x+(cassette-2)*.963
      local c=id.."_ThermalCassette_"..cassette
      box(c.."_HeatSink",{x0,1.36,-8.89},{.921,1.81,.135},"anodized",nil,true)
      box(c.."_CoolantPanel",{x0,1.36,-8.976},{.844,1.69,.048},"shell_metal",nil,true)
      for fin=1,9 do
        box(c.."_Fin_"..fin,{x0+(fin-5)*.084,1.36,-9.04},{.025,1.56,.087},"nickel")
      end
      for j,y in ipairs({.53,2.19}) do
        rod(c.."_CoolantLeg_"..j,{x0,y,-9.01},{x0,y,-8.17},.059,"steel")
        ring(c.."_ServiceUnion_"..j,{x0,y,-9.052},.101,.039,.71,"nickel",qz,24)
      end
    end
    for j,y in ipairs({.47,2.27}) do
      rod(id.."_CoolantManifold_"..j,{x-1.42,y,-8.20},{x+1.42,y,-8.20},.092,"conduit")
      rod(id.."_WallPassThrough_"..j,{x-sign*1.42,y,-8.20},{x-sign*1.42,y,-7.77},.123,"shell_metal")
    end
  end
end

return D
