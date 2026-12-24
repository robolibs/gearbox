"""Build a feathered, skinned lapwing and export its USD motion variants."""
import json
import math
from pathlib import Path
import random
import sys

import bpy
from mathutils import Matrix, Quaternion, Vector
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdSkel, UsdUtils, Vt

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "bin/gearbox/assets/animals/lapwing"
PREVIEW = ROOT / "target/bird-nest/lapwing-rebuild"
OUT.mkdir(parents=True,exist_ok=True)
PREVIEW.mkdir(parents=True,exist_ok=True)
random.seed(2067)
bpy.ops.wm.read_factory_settings(use_empty=True)
TAU = 2*math.pi


def material(name, roughness=.5, metallic=0., color=None):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nodes,links = mat.node_tree.nodes,mat.node_tree.links
    surface = nodes.get("Principled BSDF")
    surface.inputs["Roughness"].default_value = roughness
    surface.inputs["Metallic"].default_value = metallic
    surface.inputs["Specular IOR Level"].default_value = .12 if color is None else .5
    if color is None:
        vertex = nodes.new("ShaderNodeVertexColor")
        vertex.layer_name = "plumage"
        links.new(vertex.outputs["Color"],surface.inputs["Base Color"])
    else:
        surface.inputs["Base Color"].default_value = (*color,1)
    return mat


MATS = [material("plumage",.58,.05),material("down",.83),material("flight_feathers",.72),
        material("beak",.31),material("feet",.61),material("eyes",.12,0.,(.003,.002,.001))]
BLACK,WHITE = (.011,.016,.019),(.76,.73,.65)
OLIVE,TEAL,PURPLE = (.018,.045,.024),(.008,.035,.033),(.030,.012,.026)


class Surface:
    def __init__(self,name):
        self.name = name
        self.vertices,self.faces,self.colors,self.weights,self.materials = [],[],[],[],[]

    def vertex(self,point,color,weights):
        self.vertices.append(tuple(point))
        self.colors.append(tuple(color))
        self.weights.append(dict(weights))
        return len(self.vertices)-1

    def face(self,indices,mat=0):
        self.faces.append(tuple(indices))
        self.materials.append(mat)

    def finish(self):
        mesh = bpy.data.meshes.new(self.name)
        mesh.from_pydata(self.vertices,[],self.faces)
        mesh.update()
        for mat in MATS:
            mesh.materials.append(mat)
        attribute = mesh.color_attributes.new(name="plumage",type="FLOAT_COLOR",domain="POINT")
        attribute.data.foreach_set("color",[c for color in self.colors for c in (*color,1.)])
        for face,mat in zip(mesh.polygons,self.materials):
            face.material_index,face.use_smooth = mat,True
        obj = bpy.data.objects.new(self.name,mesh)
        bpy.context.collection.objects.link(obj)
        for bone in {b for weights in self.weights for b in weights}:
            group = obj.vertex_groups.new(name=bone)
            for i,weights in enumerate(self.weights):
                if weights.get(bone,0)>0:
                    group.add([i],weights[bone],"REPLACE")
        modifier = obj.modifiers.new("Anatomical skeleton","ARMATURE")
        modifier.object = RIG
        obj.parent = RIG
        return obj


BONES = [
    ("body",None,(0,0,.16),(.035,0,.20)),
    ("neck","body",(.035,0,.20),(.065,0,.25)),
    ("head","neck",(.065,0,.25),(.105,0,.271)),
    ("tail","body",(-.07,0,.16),(-.15,0,.145)),
]
for sign,side in ((1,"L"),(-1,"R")):
    BONES += [
        (f"wing_upper.{side}","body",(.025,sign*.043,.208),(-.005,sign*.120,.210)),
        (f"wing_fore.{side}",f"wing_upper.{side}",(-.005,sign*.120,.210),(.038,sign*.225,.215)),
        (f"wing_hand.{side}",f"wing_fore.{side}",(.038,sign*.225,.215),(-.025,sign*.350,.205)),
        (f"thigh.{side}","body",(.005,sign*.025,.14),(-.004,sign*.027,.100)),
        (f"shin.{side}",f"thigh.{side}",(-.004,sign*.027,.100),(.007,sign*.027,.014)),
        (f"foot.{side}",f"shin.{side}",(.007,sign*.027,.014),(.032,sign*.027,.006)),
    ]
bpy.ops.object.armature_add(enter_editmode=True)
RIG = bpy.context.object
RIG.name = "Lapwing_Rig"
armature = RIG.data
armature.edit_bones.remove(armature.edit_bones[0])
for name,parent,head,tail in BONES:
    bone = armature.edit_bones.new(name)
    bone.head,bone.tail = head,tail
    if parent:
        bone.parent = armature.edit_bones[parent]
bpy.ops.object.mode_set(mode="OBJECT")
RIG.show_in_front = True


def tube(surface,path,radii,color,weights,mat=0,sides=10):
    base = len(surface.vertices)
    for i,p in enumerate(path):
        tangent = Vector(path[min(i+1,len(path)-1)])-Vector(path[max(0,i-1)])
        tangent.normalize()
        axis = tangent.cross(Vector((0,0,1)))
        if axis.length<.1:
            axis = tangent.cross(Vector((0,1,0)))
        axis.normalize()
        other = tangent.cross(axis).normalized()
        radius = radii[i] if isinstance(radii,list) else radii
        for j in range(sides):
            v = Vector(p)+radius*(axis*math.cos(TAU*j/sides)+other*math.sin(TAU*j/sides))
            surface.vertex(v,color,weights)
    for i in range(len(path)-1):
        for j in range(sides):
            a,b = base+i*sides+j,base+i*sides+(j+1)%sides
            surface.face((a,b,b+sides,a+sides),mat)
    surface.face(tuple(base+j for j in reversed(range(sides))),mat)
    surface.face(tuple(base+(len(path)-1)*sides+j for j in range(sides)),mat)


def feather(surface,root,tip,width,color,bone,normal=(0,0,1),mat=0,rows=18,asymmetry=.7):
    root,tip,normal = Vector(root),Vector(tip),Vector(normal).normalized()
    axis = tip-root
    lateral = normal.cross(axis).normalized()
    base = len(surface.vertices)
    across = 8
    tone = random.uniform(.88,1.12)
    for i in range(rows+1):
        t = i/rows
        shape = max(.015,math.sin(math.pi*t)**.62)*(1-.27*t)
        for j in range(across+1):
            u = j/across*2-1
            side = asymmetry if u<0 else 1.
            notch = 1-.035*math.sin(t*105+abs(u)*4)**2
            point = root+axis*t+lateral*(u*width*shape*side*notch)
            point += normal*(.0005*math.sin(math.pi*t)*(1-u*u)-.0002*t*t)
            barb = .84+.16*math.cos(2*math.pi*(t*49-abs(u)*3.8))**6
            edge = abs(u)>.85 or t>.96
            tint = tuple(max(.001,c*tone*barb*(1.35 if edge else 1.)) for c in color)
            surface.vertex(point,tint,{bone:1.})
    for i in range(rows):
        for j in range(across):
            a=base+i*(across+1)+j
            surface.face((a,a+across+1,a+across+2,a+1),mat)
    shaft = [root+axis*t+normal*(.0005*math.sin(math.pi*t)+.00008) for t in np_linspace(0,.96,8)]
    tube(surface,shaft,[.00010*(1-i/8)+.00002 for i in range(8)],tuple(c*.5 for c in color),{bone:1.},mat,sides=4)


def np_linspace(a,b,n):
    return [a+(b-a)*i/(n-1) for i in range(n)]


PROFILE = [(-.115,.157,.003,.004),(-.095,.166,.031,.039),(-.066,.171,.048,.056),
           (-.025,.178,.055,.064),(.012,.188,.046,.054),(.040,.210,.032,.038),
           (.054,.234,.023,.030),(.066,.256,.026,.028),(.087,.272,.029,.026),
           (.106,.269,.018,.016),(.114,.265,.005,.006)]


def profile(t):
    x=t*(len(PROFILE)-1)
    i=min(int(x),len(PROFILE)-2)
    f=x-i
    a,b,c,d=[PROFILE[max(0,min(len(PROFILE)-1,j))] for j in (i-1,i,i+1,i+2)]
    return [.5*((2*b[k])+(-a[k]+c[k])*f+(2*a[k]-5*b[k]+4*c[k]-d[k])*f*f+(-a[k]+3*b[k]-3*c[k]+d[k])*f*f*f) for k in range(4)]


def body_color(p):
    x,y,z=p
    noise = .93+.07*math.sin(x*3100+y*1700+z*800)**2
    if z>.248 and x>.045:
        cheek = abs(y)>.012 and z<.282 and not (.272<z<.275 and x>.076)
        col = WHITE if cheek else BLACK
    elif x>.019 and .169<z<.25:
        col = (.009,.022,.025)
    elif z<.171:
        col=WHITE
    else:
        col=OLIVE
    return tuple(c*noise for c in col)


def skin_weights(t):
    if t<.48:
        return {"body":1.}
    if t<.68:
        f=(t-.48)/.20
        return {"body":1-f,"neck":f}
    if t<.79:
        f=(t-.68)/.11
        return {"neck":1-f,"head":f}
    return {"head":1.}


body = Surface("Continuous_body_neck_head")
rings,sides = 180,80
for i in range(rings+1):
    t=i/rings
    x,z,ry,rz=profile(t)
    before,after=profile(max(0,t-.002)),profile(min(1,t+.002))
    tangent=Vector((after[0]-before[0],0,after[1]-before[1])).normalized()
    vertical=tangent.cross(Vector((0,1,0))).normalized()
    for j in range(sides):
        a=TAU*j/sides
        point=Vector((x,0,z))+Vector((0,ry*math.cos(a),0))+vertical*(rz*math.sin(a))
        ripple=.00018*math.sin(230*t+3*a)*math.cos(a*21)
        point += (Vector((0,math.cos(a),0))+vertical*math.sin(a))*ripple
        body.vertex(point,body_color(point),skin_weights(t))
for i in range(rings):
    for j in range(sides):
        a,b=i*sides+j,i*sides+(j+1)%sides
        body.face((a,b,b+sides,a+sides),1)
body.face(tuple(reversed(range(sides))),1)
body.face(tuple(rings*sides+j for j in range(sides)),1)
OBJECTS=[body.finish()]

for sign,side in ((1,"L"),(-1,"R")):
    wing=Surface(f"Layered_wing_{side}")
    normal=Vector((.04,sign*.85,.53)).normalized()
    for i in range(10):
        root=(.002-i*.005,sign*(.057+i*.0015),.177+i*.001)
        tip=(-.183+i*.0025,sign*(.039+i*.0035),.137+i*.0015)
        feather(wing,root,tip,.009,BLACK,f"wing_hand.{side}",normal,2,rows=28,asymmetry=.53)
    for i in range(11):
        root=(.022-i*.008,sign*(.057+i*.0005),.204-i*.001)
        tip=(-.083-i*.007,sign*(.080-i*.0008),.150-i*.0008)
        feather(wing,root,tip,.010,TEAL,f"wing_fore.{side}",normal,0,rows=22)
    for row in range(5):
        for col in range(12-row):
            x=.031-col*.010-row*.006
            y=sign*(.049+row*.005+math.sin(col/12*math.pi)*.010)
            z=.230-row*.011-col*.0018
            colors=(OLIVE,OLIVE,(.026,.035,.020),(.025,.028,.030),(.016,.039,.035))
            feather(wing,(x,y,z),(x-.036-row*.002,y+sign*.004,z-.018),.0068,colors[row],
                f"wing_upper.{side}" if row<2 else f"wing_fore.{side}",normal,0,rows=14)
    OBJECTS.append(wing.finish())
    spread=Surface(f"Spread_wing_{side}")
    for i in range(16):
        t=i/15
        y=.057+.170*t
        x=.025-.030*min(t/.4,1)+.043*max(0,(t-.4)/.6)
        root=(x,sign*y,.210)
        tip=(x-.100-.040*math.sin(t*math.pi),sign*(y+.010),.200)
        color=WHITE if i<5 else BLACK
        feather(spread,root,tip,.010,color,f"wing_fore.{side}",rows=26,mat=2)
    for i in range(10):
        t=i/9
        root=(.038-.063*t,sign*(.225+.125*t),.212-.007*t)
        tip=(root[0]-.145+.108*t,sign*(.243+.152*t),.198)
        feather(spread,root,tip,.012,BLACK,f"wing_hand.{side}",rows=28,mat=2)
    for row in range(4):
        for column in range(26):
            t=column/25
            y=.050+.305*t
            x=.025-.030*min(t/.23,1)+.043*max(0,min((t-.23)/.34,1))-.063*max(0,(t-.57)/.43)
            x-=row*.019
            root=(x,sign*y,.215-row*.002)
            color=tuple(OLIVE[c]*(1-.40*t)+TEAL[c]*.40*t for c in range(3))
            feather(spread,root,(x-.037,sign*(y+.008),.213-row*.002),.008,color,f"wing_upper.{side}",rows=14)
    for point,weights in zip(spread.vertices,spread.weights):
        y=abs(point[1])
        if y<.105:
            weights.clear()
            weights[f"wing_upper.{side}"]=1.
        elif y<.145:
            f=(y-.105)/.04
            weights.clear()
            weights.update({f"wing_upper.{side}":1-f,f"wing_fore.{side}":f})
        elif y<.210:
            weights.clear()
            weights[f"wing_fore.{side}"]=1.
        elif y<.250:
            f=(y-.210)/.04
            weights.clear()
            weights.update({f"wing_fore.{side}":1-f,f"wing_hand.{side}":f})
        else:
            weights.clear()
            weights[f"wing_hand.{side}"]=1.
    OBJECTS.append(spread.finish())
    leg=Surface(f"Scaled_leg_and_toes_{side}")
    hip,knee,ankle=Vector((.005,sign*.025,.14)),Vector((-.004,sign*.027,.100)),Vector((.007,sign*.027,.014))
    tube(leg,[hip.lerp(knee,t) for t in np_linspace(0,1,9)],[.006*(1-t)+.0028*t for t in np_linspace(0,1,9)],WHITE,{f"thigh.{side}":1.},1)
    tube(leg,[knee.lerp(ankle,t) for t in np_linspace(0,1,16)],[.0028*(1+.11*math.cos(t*TAU*13)) for t in np_linspace(0,1,16)],(.22,.105,.075),{f"shin.{side}":1.},4)
    for toe,spread in enumerate((-.018,0,.019)):
        end=ankle+Vector((.028 if toe==1 else .023,spread,-.012))
        path=[ankle.lerp(end,t)+Vector((0,0,.003*math.sin(math.pi*t))) for t in np_linspace(0,1,12)]
        tube(leg,path,[.0018*(1-.65*t) for t in np_linspace(0,1,12)],(.24,.12,.09),{f"foot.{side}":1.},4,sides=8)
        claw=[end+Vector((t*.006,0,-.002*math.sin(t*math.pi))) for t in np_linspace(0,1,6)]
        tube(leg,claw,[.0007*(1-t)+.00005 for t in np_linspace(0,1,6)],BLACK,{f"foot.{side}":1.},3,sides=6)
    back=ankle+Vector((-.012,-sign*.005,-.008))
    tube(leg,[ankle,back],[.0016,.0006],(.24,.12,.09),{f"foot.{side}":1.},4)
    OBJECTS.append(leg.finish())

tail=Surface("Tail_fan")
for i in range(12):
    lateral=(i-5.5)/5.5
    feather(tail,(-.07,lateral*.022,.163),(-.171+abs(lateral)*.013,lateral*.039,.145),.007,
        BLACK,"tail",normal=(0,0,1),mat=2,rows=24)
OBJECTS.append(tail.finish())

details=Surface("Bill_eyes_and_crest")
for lower in (False,True):
    path=[(.108+t*.039,0,.265-.012*t-.0015*t*t-(.001 if lower else 0)) for t in np_linspace(0,1,18)]
    tube(details,path,[.006*(1-t)**.8+.0002 for t in np_linspace(0,1,18)],BLACK,{"head":1.},3,sides=16)
for sign in (-1,1):
    center=Vector((.087,sign*.032,.277))
    base=len(details.vertices)
    for i in range(13):
        a=math.pi*i/12
        for j in range(24):
            b=TAU*j/24
            point=center+Vector((.0043*math.sin(a)*math.cos(b),.0025*math.sin(a)*math.sin(b),.0043*math.cos(a)))
            details.vertex(point,(.003,.002,.001),{"head":1.})
    for i in range(12):
        for j in range(24):
            a,b=base+i*24+j,base+i*24+(j+1)%24
            details.face((a,b,b+24,a+24),5)
for i in range(5):
    root=Vector((.067-i*.001,(i-2)*.0015,.293))
    path=[root+Vector((-.035*t-.018*math.sin(t*math.pi),0,.075*t)) for t in np_linspace(0,1,30)]
    tube(details,path,[.0013*(1-t)**.8+.00004 for t in np_linspace(0,1,30)],BLACK,{"head":1.},0,sides=6)
OBJECTS.append(details.finish())

contour=Surface("Breast_scapular_and_head_contour_feathers")
for row,t in enumerate(np_linspace(.06,.94,55)):
    for column in range(64):
        azimuth=TAU*(column+.5*(row%2))/64
        base=len(contour.vertices)
        tone=random.uniform(.92,1.06)
        for i in range(8):
            u=i/7
            tp=max(.001,t-u*(.038 if t<.60 else .024))
            x,z,ry,rz=profile(tp)
            before,after=profile(max(0,tp-.002)),profile(min(1,tp+.002))
            tangent=Vector((after[0]-before[0],0,after[1]-before[1])).normalized()
            vertical=tangent.cross(Vector((0,1,0))).normalized()
            for j in range(5):
                side=j/2-1
                a=azimuth+side*.075*max(.02,math.sin(math.pi*u)**.7)
                normal=(Vector((0,math.cos(a),0))+vertical*math.sin(a)).normalized()
                point=Vector((x,ry*math.cos(a),z))+vertical*(rz*math.sin(a))
                point+=normal*(.00012+.00026*u*(1-side*side))
                color=tuple(c*tone*(.92+.08*math.cos(u*61-abs(side)*4)**4) for c in body_color(point))
                contour.vertex(point,color,skin_weights(tp))
        for i in range(7):
            for j in range(4):
                a=base+i*5+j
                contour.face((a,a+5,a+6,a+1),1)
OBJECTS.append(contour.finish())


def reset_pose():
    for bone in RIG.pose.bones:
        bone.rotation_mode="QUATERNION"
        bone.location=(0,0,0)
        bone.rotation_quaternion=(1,0,0,0)
        bone.scale=(1,1,1)


def rotate_world(name,axis,radians):
    bone=RIG.pose.bones[name]
    local_axis=bone.bone.matrix_local.to_quaternion().inverted() @ Vector(axis)
    bone.rotation_quaternion=Quaternion(local_axis,radians)


def point_bone(name,start,end):
    bone=RIG.pose.bones[name]
    rest=bone.bone.tail_local-bone.bone.head_local
    rotation=rest.rotation_difference(end-start).to_matrix().to_4x4()
    bone.matrix=Matrix.Translation(start) @ rotation @ bone.bone.matrix_local.to_quaternion().to_matrix().to_4x4()
    bpy.context.view_layer.update()


def plant_foot(side,ankle):
    thigh=RIG.pose.bones[f"thigh.{side}"]
    shin=RIG.pose.bones[f"shin.{side}"]
    hip=thigh.head.copy()
    delta=ankle-hip
    distance=min(delta.length,thigh.length+shin.length-.00001)
    direction=delta.normalized()
    along=(thigh.length**2-shin.length**2+distance**2)/(2*distance)
    height=math.sqrt(max(0,thigh.length**2-along**2))
    bend=Vector((direction.z,0,-direction.x)).normalized()
    knee=hip+direction*along+bend*height
    point_bone(f"thigh.{side}",hip,knee)
    point_bone(f"shin.{side}",knee,ankle)
    foot=RIG.data.bones[f"foot.{side}"]
    point_bone(f"foot.{side}",ankle,ankle+foot.tail_local-foot.head_local)


ACTIONS={}
for motion in ("idle","walk","peck","flap"):
    action=bpy.data.actions.new(motion)
    action.use_fake_user=True
    RIG.animation_data_create()
    RIG.animation_data.action=action
    for frame in range(49):
        t=frame/24
        reset_pose()
        rotate_world("neck",(0,1,0),math.radians(1.3)*math.sin(TAU*t))
        rotate_world("head",(0,0,1),math.radians(2)*math.sin(TAU*t))
        if motion=="walk":
            rotate_world("body",(0,1,0),.022*math.sin(TAU*4*t))
        elif motion=="peck":
            bend=(.5-.5*math.cos(TAU*t))**2
            rotate_world("body",(0,1,0),.90*bend)
            RIG.pose.bones["body"].location=RIG.data.bones["body"].matrix_local.to_quaternion().inverted() @ Vector((0,0,-.045*bend))
            rotate_world("neck",(0,1,0),.85*bend)
            rotate_world("head",(0,1,0),.35*bend)
        elif motion=="flap":
            for sign,side in ((1,"L"),(-1,"R")):
                rotate_world(f"wing_upper.{side}",(1,0,0),sign*(.15+.60*math.sin(TAU*3*t)))
                rotate_world(f"wing_fore.{side}",(0,0,1),sign*.10*math.sin(TAU*3*t))
                rotate_world(f"wing_hand.{side}",(0,0,1),-sign*.12*math.sin(TAU*3*t))
                rotate_world(f"thigh.{side}",(0,1,0),-.4)
                rotate_world(f"shin.{side}",(0,1,0),1.3)
                rotate_world(f"foot.{side}",(0,1,0),-.9)
        bpy.context.view_layer.update()
        if motion!="flap":
            for sign,side in ((1,"L"),(-1,"R")):
                phase=TAU*2*t+(0 if sign==1 else math.pi)
                ankle=Vector((.007,sign*.027,.014))
                if motion=="walk":
                    ankle.x+=.022*math.sin(phase)
                    ankle.z+=.014*max(0,math.cos(phase))
                plant_foot(side,ankle)
        for bone in RIG.pose.bones:
            bone.keyframe_insert("location",frame=frame)
            bone.keyframe_insert("rotation_quaternion",frame=frame)
            bone.keyframe_insert("scale",frame=frame)
        RIG["flight"]=1. if motion=="flap" else 0.
        RIG.keyframe_insert('["flight"]',frame=frame)
    ACTIONS[motion]=action

for obj in OBJECTS:
    if "wing" not in obj.name:
        continue
    for property in ("hide_render","hide_viewport"):
        driver=obj.driver_add(property).driver
        variable=driver.variables.new()
        variable.name="flight"
        variable.type="SINGLE_PROP"
        variable.targets[0].id=RIG
        variable.targets[0].data_path='["flight"]'
        driver.expression="flight < 0.5" if obj.name.startswith("Spread_") else "flight > 0.5"


def gf_matrix(matrix):
    return Gf.Matrix4d(*[matrix[j][i] for i in range(4) for j in range(4)])


stage=Usd.Stage.CreateNew(str(OUT / "lapwing.usda"))
UsdGeom.SetStageUpAxis(stage,"Z")
UsdGeom.SetStageMetersPerUnit(stage,1.)
stage.SetStartTimeCode(0)
stage.SetEndTimeCode(48)
stage.SetTimeCodesPerSecond(24)
root=UsdSkel.Root.Define(stage,"/bird")
stage.SetDefaultPrim(root.GetPrim())
body_api=UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
body_api.CreateKinematicEnabledAttr(True)
UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(.24)
root.GetPrim().CreateAttribute("gearbox:sensor:label",Sdf.ValueTypeNames.String,custom=True).Set("field_bird")
collider=UsdGeom.Sphere.Define(stage,"/bird/collider")
collider.CreateRadiusAttr(.22)
collider.AddTranslateOp().Set((0,0,.18))
collider.CreateVisibilityAttr("invisible")
UsdPhysics.CollisionAPI.Apply(collider.GetPrim())

names=[b[0] for b in BONES]
parents={name:parent for name,parent,_,_ in BONES}
joint_paths={}
for name in names:
    safe=name.replace(".","_")
    joint_paths[name]=joint_paths[parents[name]]+"/"+safe if parents[name] else safe
skeleton=UsdSkel.Skeleton.Define(stage,"/bird/rig/skeleton")
skeleton.CreateJointsAttr([joint_paths[n] for n in names])
bind=[RIG.data.bones[n].matrix_local.copy() for n in names]
rest=[bind[names.index(parents[n])].inverted() @ bind[i] if parents[n] else bind[i] for i,n in enumerate(names)]
skeleton.CreateBindTransformsAttr(Vt.Matrix4dArray([gf_matrix(m) for m in bind]))
skeleton.CreateRestTransformsAttr(Vt.Matrix4dArray([gf_matrix(m) for m in rest]))
usd_materials=[]
for i,mat in enumerate(MATS):
    path=f"/bird/materials/{mat.name}"
    target=UsdShade.Material.Define(stage,path)
    shader=UsdShade.Shader.Define(stage,path+"/surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    surface=mat.node_tree.nodes.get("Principled BSDF")
    shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(surface.inputs["Roughness"].default_value)
    shader.CreateInput("metallic",Sdf.ValueTypeNames.Float).Set(surface.inputs["Metallic"].default_value)
    if i==5:
        shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set((.003,.002,.001))
    else:
        reader=UsdShade.Shader.Define(stage,path+"/color")
        reader.CreateIdAttr("UsdPrimvarReader_float3")
        reader.CreateInput("varname",Sdf.ValueTypeNames.String).Set("displayColor")
        reader.CreateOutput("result",Sdf.ValueTypeNames.Float3)
        shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).ConnectToSource(reader.ConnectableAPI(),"result")
    shader.CreateOutput("surface",Sdf.ValueTypeNames.Token)
    target.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
    usd_materials.append(target)

for obj in OBJECTS:
    mesh=obj.data
    mesh.calc_loop_triangles()
    usd=UsdGeom.Mesh.Define(stage,"/bird/geometry/"+obj.name)
    usd.CreateSubdivisionSchemeAttr("none")
    usd.CreateDoubleSidedAttr(True)
    usd.CreatePointsAttr([tuple(v.co) for v in mesh.vertices])
    usd.CreateFaceVertexCountsAttr([3]*len(mesh.loop_triangles))
    usd.CreateFaceVertexIndicesAttr([i for tri in mesh.loop_triangles for i in tri.vertices])
    usd.CreateNormalsAttr([tuple(v.normal) for v in mesh.vertices])
    usd.SetNormalsInterpolation("vertex")
    UsdGeom.PrimvarsAPI(usd).CreatePrimvar("displayColor",Sdf.ValueTypeNames.Color3fArray,"vertex").Set([tuple(c.color[:3]) for c in mesh.color_attributes["plumage"].data])
    for i,mat in enumerate(usd_materials):
        faces=[j for j,tri in enumerate(mesh.loop_triangles) if tri.material_index==i]
        if faces:
            subset=UsdGeom.Subset.CreateGeomSubset(usd,"material_"+str(i),"face",faces,"materialBind")
            UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(mat)
    binding=UsdSkel.BindingAPI.Apply(usd.GetPrim())
    binding.CreateSkeletonRel().SetTargets([skeleton.GetPath()])
    binding.CreateGeomBindTransformAttr(Gf.Matrix4d(1.))
    indices,weights=[],[]
    for vertex in mesh.vertices:
        pairs=sorted([(names.index(obj.vertex_groups[g.group].name),g.weight) for g in vertex.groups],key=lambda p:-p[1])[:4]
        total=sum(p[1] for p in pairs)
        pairs += [(0,0.)]*(4-len(pairs))
        indices.extend(p[0] for p in pairs)
        weights.extend(p[1]/total for p in pairs)
    binding.CreateJointIndicesPrimvar(False,4).Set(indices)
    binding.CreateJointWeightsPrimvar(False,4).Set(weights)

variants=root.GetPrim().GetVariantSets().AddVariantSet("motion")
for motion,action in ACTIONS.items():
    animation=UsdSkel.Animation.Define(stage,"/bird/rig/animations/"+motion)
    animation.CreateJointsAttr([joint_paths[n] for n in names])
    RIG.animation_data.action=action
    for frame in range(49):
        bpy.context.scene.frame_set(frame)
        bpy.context.view_layer.update()
        translations,rotations,scales=[],[],[]
        for name in names:
            matrix=RIG.pose.bones[name].matrix.copy()
            if parents[name]:
                matrix=RIG.pose.bones[parents[name]].matrix.inverted() @ matrix
            t,q,s=matrix.decompose()
            translations.append(Gf.Vec3f(*t))
            rotations.append(Gf.Quatf(q.w,Gf.Vec3f(q.x,q.y,q.z)))
            scales.append(Gf.Vec3h(*s))
        animation.CreateTranslationsAttr().Set(translations,frame)
        animation.CreateRotationsAttr().Set(rotations,frame)
        animation.CreateScalesAttr().Set(scales,frame)
    variants.AddVariant(motion)
    variants.SetVariantSelection(motion)
    with variants.GetVariantEditContext():
        UsdSkel.BindingAPI.Apply(skeleton.GetPrim()).CreateAnimationSourceRel().SetTargets([animation.GetPath()])
        for obj in OBJECTS:
            if "wing" in obj.name:
                visible=obj.name.startswith("Spread_") == (motion=="flap")
                UsdGeom.Imageable(stage.GetPrimAtPath("/bird/geometry/"+obj.name)).CreateVisibilityAttr("inherited" if visible else "invisible")
variants.SetVariantSelection("idle")
stage.GetRootLayer().Save()
stage.GetRootLayer().Export(str(OUT / "lapwing.usdc"))
UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(OUT / "lapwing.usdc")),str(OUT / "lapwing.usdz"))

scene=bpy.context.scene
scene.render.engine="CYCLES"
scene.cycles.samples=48
scene.cycles.use_denoising=True
scene.render.resolution_x=1600
scene.render.resolution_y=1200
scene.render.resolution_percentage=100
scene.view_settings.view_transform="AgX"
scene.world=bpy.data.worlds.new("Studio_world")
scene.world.use_nodes=True
scene.world.node_tree.nodes.get("Background").inputs["Color"].default_value=(.20,.20,.20,1)
scene.world.node_tree.nodes.get("Background").inputs["Strength"].default_value=.12
bpy.ops.mesh.primitive_plane_add(size=200)
floor=bpy.context.object
floor.name="Preview_ground"
floor.data.materials.append(material("ground",.9,0.,(.075,.085,.06)))
for position,energy,size in (((.3,-.5,.8),8,.6),((-.5,.25,.5),6,.5),((.2,.5,.7),10,.4)):
    bpy.ops.object.light_add(type="AREA",location=position)
    light=bpy.context.object
    light.data.energy,light.data.size=energy,size
    light.rotation_euler=(Vector((0,0,.17))-light.location).to_track_quat("-Z","Y").to_euler()
bpy.ops.object.camera_add(location=(.28,-.8,.34))
camera=bpy.context.object
camera.rotation_euler=(Vector((-.01,0,.175))-camera.location).to_track_quat("-Z","Y").to_euler()
camera.data.type="ORTHO"
camera.data.ortho_scale=.54
scene.camera=camera
scene.frame_start,scene.frame_end=0,48
RIG.animation_data.action=ACTIONS["idle"]
scene.frame_set(0)
bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "lapwing.blend"))
for name,motion,frame in (("hero","idle",0),("walking","walk",3),("pecking","peck",12),("wings","flap",2)):
    if "hero-only" in sys.argv and name!="hero":
        continue
    RIG.animation_data.action=ACTIONS[motion]
    scene.frame_set(frame)
    if motion=="flap":
        camera.location=(.85,-.65,.55)
        camera.rotation_euler=(Vector((0,0,.24))-camera.location).to_track_quat("-Z","Y").to_euler()
    camera.data.ortho_scale=.92 if motion=="flap" else .54
    scene.render.filepath=str(PREVIEW / f"{name}.png")
    bpy.ops.render.render(write_still=True)
manifest=dict(vertices=sum(len(o.data.vertices) for o in OBJECTS),triangles=sum(len(o.data.loop_triangles) for o in OBJECTS),
    skeleton_joints=len(names),meshes=len(OBJECTS),motion_variants=list(ACTIONS),asset=str(OUT / "lapwing.usdz"),
    reference="https://ebird.org/species/norlap/",source="Original procedural mesh and rig; no third-party geometry or photo textures")
(PREVIEW / "manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
print(json.dumps(manifest))
