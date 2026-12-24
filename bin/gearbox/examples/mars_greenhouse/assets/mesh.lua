local M={}
local pi=math.pi

local function unit(x,y,z)
  local n=math.sqrt(x*x+y*y+z*z)
  return {x/n,y/n,z/n}
end
local function clamp(x,lim) return math.max(-lim,math.min(lim,x)) end
local function mesh()
  return {points={},normals={},counts={},indices={}}
end
local function point(m,p,n)
  m.points[#m.points+1]=p
  m.normals[#m.normals+1]=n
  return #m.points-1
end
local function face(m,...)
  local refs={...}
  m.counts[#m.counts+1]=#refs
  for _,i in ipairs(refs) do m.indices[#m.indices+1]=i end
end
local function grid(half,r,segments)
  local a={-half}
  for i=1,segments-1 do
    a[#a+1]=-half+r*(1-math.cos(i*pi/(2*segments)))
  end
  a[#a+1]=-half+r
  a[#a+1]=half-r
  for i=segments-1,1,-1 do
    a[#a+1]=half-r*(1-math.cos(i*pi/(2*segments)))
  end
  a[#a+1]=half
  return a
end

function M.rounded_box(s)
  local m=mesh()
  local a={s.size[1]/2,s.size[2]/2,s.size[3]/2}
  local r=math.min(s.bevel or math.min(table.unpack(s.size))*.12,.028,math.min(table.unpack(a))*.40)
  local steps=s.hero and 3 or 1
  for i=1,3 do
    local j=i%3+1
    local k=j%3+1
    local span_a,span_b=grid(a[j],r,steps),grid(a[k],r,steps)
    for _,sign in ipairs({1,-1}) do
      local ix={}
      for row,x in ipairs(span_a) do
        ix[row]={}
        for col,y in ipairs(span_b) do
          local p={}
          p[i],p[j],p[k]=sign*a[i],x,y*sign
          local core,d={},{}
          for axis=1,3 do
            core[axis]=clamp(p[axis],a[axis]-r)
            d[axis]=p[axis]-core[axis]
          end
          local n=unit(table.unpack(d))
          for axis=1,3 do p[axis]=core[axis]+r*n[axis] end
          ix[row][col]=point(m,p,n)
        end
      end
      for row=1,#span_a-1 do
        for col=1,#span_b-1 do
          face(m,ix[row][col],ix[row+1][col],ix[row+1][col+1],ix[row][col+1])
        end
      end
    end
  end
  return m
end

local function radial(m,n,rx,rz,r,y,nr,ny)
  local ring={}
  for j=0,n-1 do
    local c,s=math.cos(2*pi*j/n),math.sin(2*pi*j/n)
    ring[j+1]=point(m,{c*rx*r,y,s*rz*r},unit(c*nr/rx,ny,s*nr/rz))
  end
  return ring
end

local function sweep(m,n,list)
  for i=1,#list-1 do
    for j=1,n do
      local k=j%n+1
      face(m,list[i][j],list[i+1][j],list[i+1][k],list[i][k])
    end
  end
end

function M.cylinder(s)
  local m=mesh()
  local x,y,z=s.size[1]*.5,s.size[2]*.5,s.size[3]*.5
  local b=math.min(x,z,y)*.22
  local n=s.segments or (s.hero and 48 or 24)
  local r=1-b/math.min(x,z)
  local rings={
    radial(m,n,x,z,r,-y,1,-1),
    radial(m,n,x,z,1,-y+b,1,0),
    radial(m,n,x,z,1,y-b,1,0),
    radial(m,n,x,z,r,y,1,1),
  }
  sweep(m,n,rings)
  local a=radial(m,n,x,z,r,-y,0,-1)
  local bface=radial(m,n,x,z,r,y,0,1)
  face(m,table.unpack(a))
  local rev={}
  for i=#bface,1,-1 do rev[#rev+1]=bface[i] end
  face(m,table.unpack(rev))
  return m
end

function M.annulus(s)
  local m=mesh()
  local x,y,z=s.size[1]*.5,s.size[2]*.5,s.size[3]*.5
  local inner=s.inner or .74
  local b=math.min(x,z,y)*.21
  local t=b/math.min(x,z)
  local n=s.segments or (s.hero and 48 or 24)
  local list={
    radial(m,n,x,z,1-t,-y,1,-1),
    radial(m,n,x,z,1,-y+b,1,0),
    radial(m,n,x,z,1,y-b,1,0),
    radial(m,n,x,z,1-t,y,1,1),
    radial(m,n,x,z,inner+t,y,-1,1),
    radial(m,n,x,z,inner,y-b,-1,0),
    radial(m,n,x,z,inner,-y+b,-1,0),
    radial(m,n,x,z,inner+t,-y,-1,-1),
  }
  list[#list+1]=list[1]
  sweep(m,n,list)
  return m
end

function M.sphere(s)
  local m=mesh()
  local x,y,z=s.size[1]*.5,s.size[2]*.5,s.size[3]*.5
  local n,steps= s.hero and 40 or 14, s.hero and 16 or 7
  local pole0=point(m,{0,-y,0},{0,-1,0})
  local pole1=point(m,{0,y,0},{0,1,0})
  local rings={}
  for row=1,steps-1 do
    local angle=-pi/2+row*pi/steps
    local orbit,h=math.cos(angle),math.sin(angle)
    local ring={}
    for j=0,n-1 do
      local phi=2*pi*j/n
      local c,k=math.cos(phi),math.sin(phi)
      local variation=s.rock and (.89+.14*math.sin(phi*3+row*.92)+.10*math.cos(phi*5-row*1.4)) or 1
      local high=s.rock and h*(.81+.16*math.cos(phi*2+row*.56)) or h
      ring[#ring+1]=point(m,{c*x*orbit*variation,y*high,k*z*orbit*variation},unit(c*orbit/x,h/y,k*orbit/z))
    end
    rings[#rings+1]=ring
  end
  sweep(m,n,rings)
  for j=1,n do
    local k=j%n+1
    face(m,pole0,rings[1][j],rings[1][k])
    face(m,pole1,rings[#rings][k],rings[#rings][j])
  end
  return m
end

function M.glazing(s)
  local m=mesh()
  local base,front,back={},{},{}
  for _,p in ipairs(s.outline) do
    front[#front+1]=point(m,{p[1],p[2],s.size[3]*.5},{0,0,1})
    base[#base+1]=point(m,{p[1],p[2],-s.size[3]*.5},{0,0,-1})
  end
  for i=#base,1,-1 do back[#back+1]=base[i] end
  face(m,table.unpack(front))
  face(m,table.unpack(back))
  for i,a in ipairs(s.outline) do
    local b=s.outline[i%#s.outline+1]
    local n=unit(b[2]-a[2],a[1]-b[1],0)
    local af=point(m,{a[1],a[2],s.size[3]*.5},n)
    local ab=point(m,{a[1],a[2],-s.size[3]*.5},n)
    local bf=point(m,{b[1],b[2],s.size[3]*.5},n)
    local bb=point(m,{b[1],b[2],-s.size[3]*.5},n)
    face(m,af,ab,bb,bf)
  end
  return m
end

function M.leaf(s)
  local m=mesh()
  local rows, cols=s.rows or 7,s.cols or 4
  local phase=s.seed or 0
  m.uv={}
  local function at(u,v)
    local x=(v+.10*math.sin(math.pi*u)*math.sin(phase))*s.size[1]*.5
    local y=u*(1-.12*u)*s.size[2]
    local spine=.45*math.sin(math.pi*u)-.72*u*u
    local dish=.38*v*v*(.4+u)+.09*math.sin(phase+u*19)*v*v*u
    return x,y,(spine+dish)*s.size[3]
  end
  local last=nil
  for j=0,rows do
    local row={}
    for k=0,cols do
      local u,v=j/rows,k*2/cols-1
      local x,y,z=at(u,v)
      local f=math.min(1,u+.0003)
      local g=math.max(0,u-.0003)
      local a,b,c=at(f,v)
      local d,e,gz=at(g,v)
      local du={a-d,b-e,c-gz}
      a,b,c=at(u,v+.0003)
      d,e,gz=at(u,v-.0003)
      local dv={a-d,b-e,c-gz}
      local normal=unit(
        dv[2]*du[3]-dv[3]*du[2],
        dv[3]*du[1]-dv[1]*du[3],
        dv[1]*du[2]-dv[2]*du[1])
      row[k+1]=point(m,{x,y,z},normal)
      m.uv[#m.uv+1]={(s.cell+(v+1)*.5)*.25,s.flip and 1-.93*u or u}
      if last and k>0 then face(m,last[k],last[k+1],row[k+1],row[k]) end
    end
    last=row
  end
  return m
end

function M.beam(s)
  local m=mesh()
  local x,y,z=s.size[1]*.5,s.size[2]*.5,s.size[3]*.5
  local section={
    {-1,-.71},{-.83,-1},{.83,-1},{1,-.71},
    {1,.71},{.83,1},{-.83,1},{-1,.71},
  }
  local profiles={
    {-1,.89,.92},{-.961,.99,1},{-.832,1,1},{-.695,.79,.78},
    {.695,.79,.78},{.832,1,1},{.961,.99,1},{1,.89,.92},
  }
  for j=1,#profiles-1 do
    for k=1,#section do
      local a,b=section[k],section[k%#section+1]
      local l,r=profiles[j],profiles[j+1]
      local pa={a[1]*x*l[2],l[1]*y,a[2]*z*l[3]}
      local pb={a[1]*x*r[2],r[1]*y,a[2]*z*r[3]}
      local pc={b[1]*x*r[2],r[1]*y,b[2]*z*r[3]}
      local pd={b[1]*x*l[2],l[1]*y,b[2]*z*l[3]}
      local u={pb[1]-pa[1],pb[2]-pa[2],pb[3]-pa[3]}
      local v={pd[1]-pa[1],pd[2]-pa[2],pd[3]-pa[3]}
      local n=unit(u[2]*v[3]-u[3]*v[2],u[3]*v[1]-u[1]*v[3],u[1]*v[2]-u[2]*v[1])
      face(m,point(m,pa,n),point(m,pb,n),point(m,pc,n),point(m,pd,n))
    end
  end
  for side,profile in ipairs({profiles[1],profiles[#profiles]}) do
    local dir=side==1 and -1 or 1
    local cap={}
    for k=1,#section do
      local a=section[side==1 and k or #section-k+1]
      cap[k]=point(m,{a[1]*x*profile[2],dir*y,a[2]*z*profile[3]},{0,dir,0})
    end
    face(m,table.unpack(cap))
  end
  return m
end

function M.loft(s)
  local m=mesh()
  local slices=48
  local profile=s.profile
  local function at(row,i)
    local y,rx,rz,z=table.unpack(profile[row])
    local theta=i*2*pi/slices
    local a,b=math.cos(theta),math.sin(theta)
    local k=s.roundness or 1
    return {rx*math.abs(a)^k*(a<0 and -1 or 1),y,z+rz*math.abs(b)^k*(b<0 and -1 or 1)}
  end
  for row=1,#profile do
    for i=0,slices-1 do
      local a,b=at(row,i+1),at(row,i-1)
      local c,d=at(math.min(row+1,#profile),i),at(math.max(row-1,1),i)
      local x,y,z=a[1]-b[1],a[2]-b[2],a[3]-b[3]
      local u,v,w=c[1]-d[1],c[2]-d[2],c[3]-d[3]
      point(m,at(row,i),unit(v*z-w*y,w*x-u*z,u*y-v*x))
      if row>1 then
        local low=(row-2)*slices
        local next_i=(i+1)%slices
        face(m,low+i,low+i+slices,low+next_i+slices,low+next_i)
      end
    end
  end
  for cap,row in ipairs({1,#profile}) do
    local direction=cap==1 and -1 or 1
    local n={0,direction,0}
    local mid=point(m,{0,profile[row][1],profile[row][4]},n)
    local start=#m.points
    for i=0,slices-1 do point(m,at(row,i),n) end
    for i=0,slices-1 do
      local a,b=start+i,start+(i+1)%slices
      if direction==1 then a,b=b,a end
      face(m,mid,a,b)
    end
  end
  return m
end

function M.rail_profile(s)
  local m,edges=mesh(),s.outline
  local length=s.size[1]/2
  for i,a in ipairs(edges) do
    local b=edges[i%#edges+1]
    local n=unit(0,b[2]-a[2],a[1]-b[1])
    face(m,point(m,{-length,a[1],a[2]},n),point(m,{-length,b[1],b[2]},n),
      point(m,{length,b[1],b[2]},n),point(m,{length,a[1],a[2]},n))
  end
  for _,sign in ipairs({-1,1}) do
    local cap={}
    for i=1,#edges do
      local a=edges[sign>0 and i or #edges-i+1]
      cap[i]=point(m,{sign*length,a[1],a[2]},{sign,0,0})
    end
    face(m,table.unpack(cap))
  end
  return m
end

function M.vault(s)
  local m=mesh()
  local a,b,rx,ry,z,t=table.unpack(s.profile)
  local steps=math.max(3,math.ceil((b-a)*25))
  local lines={}
  for i=0,steps do
    local angle=a+(b-a)*i/steps
    local k,c=math.sin(angle),math.cos(angle)
    local n=unit(k/rx,c/ry,0)
    local x,y=rx*k,ry*c
    local v={point(m,{x,y,-z},n),point(m,{x,y,z},n)}
    if s.material~="glass" then
      v[3]=point(m,{x-n[1]*t,y-n[2]*t,-z},{-n[1],-n[2],0})
      v[4]=point(m,{x-n[1]*t,y-n[2]*t,z},{-n[1],-n[2],0})
    end
    lines[i+1]=v
    if i>0 then
      local u=lines[i]
      face(m,u[1],u[2],v[2],v[1])
      if v[3] then
        face(m,u[3],v[3],v[4],u[4])
        face(m,u[1],v[1],v[3],u[3])
        face(m,u[2],u[4],v[4],v[2])
      end
    end
  end
  local c,d=lines[1],lines[#lines]
  if c[3] then
    face(m,c[1],c[3],c[4],c[2])
    face(m,d[1],d[2],d[4],d[3])
  end
  return m
end

local function glass_panel(s)
  local m=mesh()
  local h,d=s.size[2]*.5,s.size[3]*.5
  local n={1,0,0}
  face(m,point(m,{0,-h,-d},n),point(m,{0,h,-d},n),
    point(m,{0,h,d},n),point(m,{0,-h,d},n))
  return m
end

function M.berm(s)
  local m=mesh()
  local function at(u,v)
    local z=v*s.size[3]*.5
    local x=s.p[1]-u*s.size[1]
    local edge=.83+.076*math.sin(11*v)+.065*math.sin(19*v+.6)
    local slope=math.max(0,1-u/edge)^1.44
    local toe=math.max(0,math.min(1,(.96-math.abs(v))/.34))
    toe=toe*toe*(3-2*toe)
    local rough=.075*math.sin(13*u+12*v)+.065*math.sin(21*v-5*u)
    return {x-s.p[1],M.land_height(x,z)-.23+slope*toe*(s.size[2]+rough),z}
  end
  for j=0,64 do
    local v=j/32-1
    for i=0,20 do
      local u=i/20
      local p,a,b=at(u,v),at(u+.003,v),at(u,v+.003)
      local ux,uy,uz=a[1]-p[1],a[2]-p[2],a[3]-p[3]
      local vx,vy,vz=b[1]-p[1],b[2]-p[2],b[3]-p[3]
      local ref=point(m,p,unit(uy*vz-uz*vy,uz*vx-ux*vz,ux*vy-uy*vx))
      if i>0 and j>0 then face(m,ref-22,ref-21,ref,ref-1) end
    end
  end
  return m
end

function M.land_height(x,z)
  local edge=math.max(math.abs(x)/15.4,math.abs(z)/11.5)
  local t=math.max(0,math.min(1,(edge-1)*.86))
  local lift=t*t*(3-2*t)
  local base=.12*math.sin(x*.71+z*.55)+.045*math.cos(x*1.89+z*2.51)
  local relief=.91*math.sin(x*.086+z*.095)*math.cos(x*.182-z*.115)
  local dune=math.max(0,math.sin(x*.19+z*.22+.70*math.sin(z*.068)))^4*.91
  local far=math.max(0,-z-28)*.023
  return -.035+(base+relief+dune+far)*lift
end

function M.landscape(s)
  local m=mesh()
  m.color={}
  local n=144
  local last=nil
  for j=0,n do
    local row={}
    for i=0,n do
      local x=(i/n-.5)*s.size[1]
      local z=(j/n-.5)*s.size[3]
      local y=M.land_height(x,z)-s.p[2]
      local nx=M.land_height(x-.04,z)-M.land_height(x+.04,z)
      local nz=M.land_height(x,z-.04)-M.land_height(x,z+.04)
      local v=.88+.08*math.sin(x*.52+z*.58+math.sin(z*.22))+.045*math.cos((x-2*z)*.89)+.022*math.cos(i*13.4+j*16.1)
      row[i+1]=point(m,{x,y,z},unit(nx,.08,nz))
      m.color[#m.color+1]={v,.92*v+.08,.83*v+.17}
      if last and i>0 then face(m,last[i],row[i],row[i+1],last[i+1]) end
    end
    last=row
  end
  return m
end

function M.build(s)
  if s.shape=="cylinder" then return M.cylinder(s) end
  if s.shape=="annulus" then return M.annulus(s) end
  if s.shape=="sphere" then return M.sphere(s) end
  if s.shape=="glazing" then return M.glazing(s) end
  if s.shape=="leaf" then return M.leaf(s) end
  if s.shape=="loft" then return M.loft(s) end
  if s.shape=="rail_profile" then return M.rail_profile(s) end
  if s.shape=="vault" then return M.vault(s) end
  if s.shape=="glass_panel" then return glass_panel(s) end
  if s.shape=="berm" then return M.berm(s) end
  if s.shape=="beam" then return M.beam(s) end
  if s.shape=="landscape" then return M.landscape(s) end
  return M.rounded_box(s)
end

return M
