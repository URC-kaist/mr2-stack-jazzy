"""Generate a portable Gazebo Harmonic asset and geometry metadata for verification.
Local face coordinates: u to the right, d outward, z up. All sizes in m.
"""
from math import sin, cos, tan, atan2, hypot, pi, sqrt, radians as rad
from pathlib import Path
import argparse
import json
import cv2
import numpy as np
import xml.etree.ElementTree as E
from PIL import Image, ImageDraw, ImageFont

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--drive-world', type=Path,
                    help='Write the 2 ms V3 driving world here and leave servicing.sdf unchanged')
args = parser.parse_args()
OUT = Path(__file__).resolve().parent
ASSET = OUT/'urc_lander'
ASSET.mkdir(exist_ok=True)
# The panel template and SI hardware are distinct. Anchor the shell and legs
# in the measured frame instead of scaling keys, connectors or mechanical gaps.
fit=json.loads((OUT/'fit.json').read_text())
dims=fit['lander']
S=1.32
R,B,Z,foot=[dims[k]/S for k in ('side','base','eave','footRadius')]
TOP=dims['height']/S-.012
H=Z-B
D=sqrt(3)*R/2
door_z=.765/S
tray_z=.768/S
mount_shift=.028/S
foot_shift=foot-.631
white, blue, dark, red, silver = 'f6f6f2','184783','192431','bb2035','bbc5cf'
navy, gray, black, gold = '0e2851','828d99','10151b','ce9a48'
scene = dict(links=[], shapes=[], meshes={})

def tag(parent, key, value=None, **attrs):
    node=E.SubElement(parent,key,attrs)
    if value is not None:
        node.text=vec(value) if isinstance(value,(list,tuple)) else str(value)
    return node

def vec(t):
    return ' '.join(f'{n:.8g}' for n in t)

def xyz(u,d,z,a):
    return [u*cos(a)+d*sin(a),u*sin(a)-d*cos(a),z]

def obj(name,vertices,faces,uv=None):
    vertices=[[v*S for v in point] for point in vertices]
    lines=['v '+vec(p) for p in vertices]
    if uv:
        lines+=['vt '+vec(p) for p in uv]
    for k,(i,j,l) in enumerate(faces,1):
        u=[a-b for a,b in zip(vertices[j],vertices[i])]
        v=[a-b for a,b in zip(vertices[l],vertices[i])]
        n=[u[t-2]*v[t-1]-u[t-1]*v[t-2] for t in range(3)]
        lines.append('vn '+vec([x/hypot(*n) for x in n]))
        lines.append('f '+' '.join(f'{q+1}/{q+1 if uv else ""}/{k}' for q in (i,j,l)))
    (ASSET/(name+'.obj')).write_text('\n'.join(lines)+'\n')
    scene['meshes'][name]=[vertices,faces,uv]

def frustum(name,r1,r2,h):
    vs=[xyz(r*sin(i*pi/3),r*cos(i*pi/3),z,0) for r,z in [(r1,0),(r2,h)] for i in range(6)]
    # Point the flat faces toward the panels.
    vs=[xyz(x,-y,z,pi/6) for x,y,z in vs]
    fs=[]
    for i in range(6):
        j=(i+1)%6
        fs.extend([(i,j,j+6),(i,j+6,i+6)])
    for i in range(1,5):
        fs.extend([(0,i+1,i),(6,6+i,7+i)])
    obj(name,vs,fs)

def print_panel(name,w,h,rows,bg=white):
    # Unit quad with UV, drawn to scale in the face plane.
    obj(name,[[-w/2,0,-h/2],[w/2,0,-h/2],[w/2,0,h/2],[-w/2,0,h/2]],
        [(0,1,2),(0,2,3)],[(0,0),(1,0),(1,1),(0,1)])
    canvas=Image.new('RGB',(1024,round(1024*h/w)),'#'+bg)
    pen=ImageDraw.Draw(canvas)
    for txt,cy,size,c in rows:
        font=ImageFont.truetype('/usr/share/fonts/truetype/liberation/LiberationSansNarrow-Bold.ttf',round(size*1024))
        pen.text((512,canvas.height*cy),txt,font=font,anchor='mm',fill='#'+c)
    canvas.save(ASSET/(name+'.png'))

frustum('cap',R+.003,.075,TOP-Z)
frustum('base',R-.006,R-.006,.021)
frustum('tip',.075,.068,.012)
def insignia(name,w,h,rows,cy,size):
    print_panel(name,w,h,rows)
    im=Image.open(ASSET/(name+'.png'))
    pen=ImageDraw.Draw(im)
    y=round(im.height*cy)
    for i in [-1,0,1]:
        x=512+i*3*size
        for r,color in [(size,black),(size*.62,white)]:
            if i: pen.rounded_rectangle((x-r,y-r,x+r,y+r),size*.18,fill='#'+color)
            else: pen.polygon([(x,y-r*1.34),(x+r*1.2,y),(x,y+r*1.34),(x-r*1.2,y)],fill='#'+color)
    im.save(ASSET/(name+'.png'))
series=[('ROVER',.40,.141,dark),('CHALLENGE',.514,.079,dark),('SERIES',.623,.122,dark)]
insignia('hatch_label',.29,.207,[('University Rover Challenge',.14,.081,'873e39'),('ROVER',.44,.105,dark),('CHALLENGE',.56,.056,dark),('SERIES',.67,.093,dark),('PROTOCASE',.915,.034,navy)],.833,19)
insignia('series',.292,.36,[('THE MARS SOCIETY',.1,.075,dark),('University Rover Challenge',.23,.079,'873e39'),*series,('PROTOCASE',.90,.042,dark)],.79,31)
# The USB fitting sits in the gap between SERIES and the three sponsor symbols.
insignia('usb_face',.31,.49,[('University Rover Challenge',.12,.084,'873e39'),('THE MARS SOCIETY',.255,.071,dark),
    ('ROVER',.419,.144,dark),('CHALLENGE',.50,.083,dark),('SERIES',.58,.12,dark),('PROTOCASE',.94,.045,black)],.853,30)
insignia('bottom_logo',.104,.047,[],.5,84)

print_panel('society',.25,.032,[('T H E   M A R S   S O C I E T Y',.5,.082,black)])
print_panel('sponsor',.30,.042,[('P R O T O C A S E',.5,.12,black)])
print_panel('hot',.07,.026,[('HOT',.5,.29,dark)])
sdf=E.Element('sdf',version='1.9')
model=tag(sdf,'model',name='urc_lander')
tag(model,'self_collide','false')
tag(model,'allow_auto_disable','false')

def link(name,origin=(0,0,0),yaw=0,mass=50,com=(0,0,.75),size=(.7,.7,1)):
    global current
    origin=[v*S for v in origin]
    com=[v*S for v in com]
    size=[v*S for v in size]
    current=tag(model,'link',name=name)
    tag(current,'pose',list(origin)+[0,0,yaw])
    node=tag(current,'inertial')
    tag(node,'mass',mass)
    tag(node,'pose',list(com)+[0,0,0])
    I=tag(node,'inertia')
    for i,k in enumerate(['ixx','iyy','izz']):
        tag(I,k,mass*(size[(i+1)%3]**2+size[(i+2)%3]**2)/12)
    scene['links'].append(dict(name=name,origin=origin,yaw=yaw))

def joint(name,axis,hi,damping,friction=0,spring=0,slide=False,parent='body'):
    if slide and name=='drawer': hi*=S
    j=tag(model,'joint',name=name,type='prismatic' if slide else 'revolute')
    tag(j,'parent',parent)
    tag(j,'child',current.get('name'))
    ax=tag(j,'axis')
    tag(ax,'xyz',axis)
    lim=tag(ax,'limit')
    for k,v in [('lower',0),('upper',hi),('effort',80),('velocity',1 if slide else 5)]:
        tag(lim,k,v)
    dyn=tag(ax,'dynamics')
    for k,v in [('damping',damping),('friction',friction),('spring_reference',0),('spring_stiffness',spring)]:
        tag(dyn,k,v)
    scene['links'][-1].update(parent=parent,joint=name,axis=axis,hi=hi,slide=slide)
    p=tag(model,'plugin',filename='gz-sim-apply-joint-force-system',name='gz::sim::systems::ApplyJointForce')
    tag(p,'joint_name',name)

def part(kind,center,size,c,hit=False,a=0,rx=0,ry=0,rz=0,texture=False):
    pos=[v*S for v in xyz(*center,a)]
    size=[v*S for v in size]
    rot=[rx,ry,a+rz]
    idx=len(scene['shapes'])
    for mode in (['visual'] if c else [])+(['collision'] if hit else []):
        el=tag(current,mode,name=mode+str(idx))
        tag(el,'pose',pos+rot)
        geom=tag(el,'geometry')
        if kind=='box':
            tag(tag(geom,'box'),'size',size)
        elif kind=='cylinder':
            g=tag(geom,'cylinder')
            tag(g,'radius',size[0])
            tag(g,'length',size[1])
        else:
            tag(tag(geom,'mesh'),'uri','model://urc_lander/'+kind+'.obj')
        if mode=='collision':
            continue
        mat=tag(el,'material')
        rgb=[int(c[i:i+2],16)/255 for i in (0,2,4)]
        tag(mat,'ambient',rgb+[1])
        tag(mat,'diffuse',rgb+[1])
        tag(mat,'specular',[.18,.18,.18,1])
        if texture:
            metal=tag(tag(mat,'pbr'),'metal')
            tag(metal,'albedo_map','model://urc_lander/'+('keys' if kind.startswith('legend') else kind)+'.png')
            tag(metal,'metalness',0)
            tag(metal,'roughness',.83)
        scene['shapes'].append([current.get('name'),kind,pos,rot,size,c,texture])
    if not c:
        scene['shapes'].append(None)

def box(u,d,z,w,t,h,c,hit=False,a=0,**kw):
    part('box',(u,d,z),(w,t,h),c,hit,a,**kw)

def cyl(u,d,z,r,l,c,hit=False,a=0,**kw):
    part('cylinder',(u,d,z),(r,l),c,hit,a,**kw)

def label(name,u,d,z,a=0):
    part(name,(u,d,z),[], 'ffffff',a=a,texture=True)

def profile(name,width,dz):
    # Extrude a convex profile along the pin axis. Input coordinates are outward and up.
    n=len(dz)
    ring=[(-d,z) for d,z in dz]
    if sum(y*ring[(i+1)%n][1]-z*ring[(i+1)%n][0] for i,(y,z) in enumerate(ring))<0:
        ring.reverse()
    faces=[]
    for i in range(1,n-1):
        faces.extend([(0,i+1,i),(n,n+i,n+i+1)])
    for i in range(n):
        j=(i+1)%n
        faces.extend([(i,j,n+j),(i,n+j,n+i)])
    obj(name,[[x,y,z] for x in [-width/2,width/2] for y,z in ring],faces)

def screw(u,d,z,a=0,r=.0023):
    cyl(u,d,z,r,.0016,silver,a=a,rx=pi/2)
    box(u,d+.0009,z,r*1.4,.0003,r*.32,dark,a=a,ry=.45)

def side_plate():
    # Two smooth, concentric outlines around the cut-out in each aluminium leg.
    # The long outside bow and the short inside bow meet at the foot plate.
    def bez(a,b,c,t):
        return tuple((1-t)**2*x+2*t*(1-t)*y+t*t*z for x,y,z in zip(a,b,c))
    rings=[]
    for inside in [False,True]:
        a,b,c,d,e,f,g,h,i,j=(
            [(.602,.114),(.589,.233),(.410,.412),(.410,.548),(.411,.594),
             (.445,.570),(.628,.389),(.660,.122),(.660,.113),(.650,.113)]
            if inside else
            [(.549,.099),(.538,.234),(.355,.381),(.355,.719),(.355,.747),
             (.383,.736),(.669,.513),(.710,.106),(.712,.067),(.675,.067)])
        ring=[bez(a,b,c,n/20) for n in range(20)]+[c,d]
        ring += [bez(d,e,f,n/8) for n in range(1,8)]
        ring += [bez(f,g,h,n/36) for n in range(36)]
        ring += [bez(h,i,j,n/6) for n in range(7)]
        if not inside: ring += [(.577,.067),(.555,.075)]
        else: ring += [(.610,.113),(.605,.113)]
        # Taper the correction from the bracket to the foot.
        rings.append([(d+foot_shift*max(0,min(1,(.65-z)/.54)),
                       z+mount_shift*max(0,min(1,(z-.12)/.52))) for d,z in ring])
    n=len(ring)
    vertices=[[x,-d,z] for x in [-.005,.005] for ring in rings for d,z in ring]
    faces=[]
    def quad(i,j,k,m):
        faces.extend([(i,j,k),(i,k,m)])
    for i in range(n):
        j=(i+1)%n
        quad(i,j,n+j,n+i)
        quad(2*n+i,3*n+i,3*n+j,2*n+j)
        quad(i,2*n+i,2*n+j,j)
        quad(n+i,n+j,3*n+j,3*n+i)
    obj('leg_plate',vertices,[(a,c,b) for a,b,c in faces])
    # Collision rails follow the centreline, preserving the opening for the arm.
    return [((a+c)/2,(b+d)/2) for (a,b),(c,d) in zip(*rings)]

def pin_ring():
    vertices=[]
    faces=[]
    for i in range(32):
        for j in range(6):
            r=.020+.0013*cos(j*pi/3)
            vertices.append([.0013*sin(j*pi/3),r*cos(i*pi/16),r*sin(i*pi/16)])
            a=i*6+j;b=i*6+(j+1)%6
            faces.extend([(a,(a+6)%192,(b+6)%192),(a,(b+6)%192,b)])
    obj('pin_ring',vertices,faces)
rail=side_plate()
pin_ring()
link('body')
base=tag(model,'joint',name='anchor',type='fixed')
tag(base,'parent','world')
tag(base,'child','body')
for mesh,z,c in [('cap',Z,white),('tip',TOP,white),('base',B-.021,dark)]:
    part(mesh,(0,0,z),[],c,True)
# Thin walls around the two real openings, with a recessed inner wall.
for side in range(6):
    a=side*pi/3
    if side in [0,4]:
        w,h,z=(.312,.232,door_z) if side==0 else (.350,.246,tray_z)
        for s in [-1,1]:
            box(s*(R+w)/4,D-.008,B+H/2,(R-w)/2,.016,H,white,True,a)
        for lo,hi in [(B,z-h/2),(z+h/2,Z)]:
            box(0,D-.008,(lo+hi)/2,w,.016,hi-lo,white,True,a)
        depth=.189 if side==0 else .320
        box(0,D-depth,z,w,.012,h,dark,True,a)
        # Stop the pocket lining behind the 16 mm template skin. Coplanar
        # lining and fascia would produce a false raised edge in side views.
        for sign in [-1,1]:
            box(sign*(w/2+.004),D-(depth+.016)/2,z,.008,depth-.016,h,gray,True,a)
            if side==4:
                box(sign*(w/2-.0014),D-.157,z-.0765,.0028,.310,.027,silver,True,a)
        box(0,D-(depth+.016)/2,z-h/2-.006,w,depth-.016,.012,gray,True,a)
    else:
        box(0,D-.008,B+H/2,R,.016,H,white,True,a)
    for i in range(5):
        box(R/2-.009,D+.001,B+(i+.5)*H/5,.021,.006,H/5-.004,blue,a=a)
    box(-R/2+.006,D+.001,B+H/2,.013,.006,H-.008,blue,a=a)
    for u in [-.115,.115]:
        for z in [Z-.035,Z-.008,B+.047]:
            cyl(u,D+.001,z,.0025,.003,gray,a=a,rx=pi/2)
    for i in range(1,5):
        for sg in [-1,1]:
            screw(sg*.191,D+.0046,B+i*H/5,a,.003)
    for u in [-.14,0,.14]:
        screw(u,D+.001,Z-.018,a)
    # Folded seams at the roof edges.
    angle=a+pi/6
    box(0,(R+.075)/2,(Z+TOP)/2,.003,.003,hypot(R-.075,TOP-Z),'d8d7cf',a=angle,
        rx=atan2(.075-R,TOP-Z))
    if side%2==0:
        continue
    # Paired curved, open trusses at alternating 120 degree intervals.
    box(0,D+.008,.695+mount_shift,.12,.024,.104,navy,True,a)
    box(0,D+.008,.447+mount_shift,.12,.024,.093,navy,True,a)
    for sign in (-1,1):
        u=sign*.058
        part('leg_plate',(u,0,0),[],blue,a=a)
        for lo,hi,stride,width in [(0,20,4,.046),(20,21,1,.053),(21,29,4,.09),(29,65,4,.047)]:
            for i in range(lo,hi,stride):
                d,z=rail[i]
                e,k=rail[i+stride]
                box(u,(d+e)/2,(z+k)/2,.010,width,hypot(e-d,k-z)+.004,None,
                    True,a,rx=atan2(d-e,z-k))
        box(u,foot,.089,.010,.141,.043,None,True,a)
        for z in [.704+mount_shift,.443+mount_shift]:
            part('pin_ring',(.083*sign,D+.022,z-.019),[],gray,a=a)
            cyl(.077*sign,D+.022,z,.0048,.014,silver,a=a,ry=pi/2)
        for i in [6,16,37,51,61]:
            d,z=rail[i]
            cyl(.064*sign,d,z,.0052,.003,navy,a=a,ry=pi/2)
            cyl(.066*sign,d,z,.003,.002,silver,a=a,ry=pi/2)
    for i in [16,37,51]:
        d,z=rail[i]
        cyl(0,d,z,.0067,.128,silver,True,a,ry=pi/2)
    for z in [.704+mount_shift,.443+mount_shift]:
        cyl(0,D+.022,z,.008,.161,silver,True,a,ry=pi/2)
    box(0,foot,.084,.118,.111,.018,blue,True,a)
    for z,r,h,c in [(.008,.124,.016,blue),(.020,.048,.011,silver),(.041,.032,.037,silver),(.068,.011,.027,gray)]:
        cyl(0,foot,z,r,h,c,True,a)
    for u in [-.087,.087]:
        cyl(u,foot,.018,.008,.005,dark,a=a)
# Service panel in metres, independent of the body scale. DJI 03:45.2, homography
# referenced to the four corners of the 406.56 x 300.96 mm hatch. All heights
# below are measured from its opening’s top edge. Use the same centres for static and moving parts.
SHELL=S
face=D*SHELL
hatch_top=(door_z+.232/2)*SHELL
columns=[-.168,-.117,-.065,.013,.064,.116]
stations=[(x,hatch_top+.129) for x in columns]+[(columns[0],hatch_top+.052)]
S=1
for i,x in enumerate(columns):
    z=hatch_top+.183
    box(x,face+.0015,z,.027,.003,.027,'28272d')
    cyl(x,face+.003,z,.0125,.004,gray,rx=pi/2)
    cyl(x,face+.006,z,.011,.004,[red,'e8b324','27865a'][i%3],rx=pi/2)
    name='light_'+str(i)
    print_panel(name,.033,.008,[(['RED','YELLOW','GREEN'][i%3],.48,.14,black)])
    label(name,x,face+.0006,z-.019)
for i,x in enumerate([columns[1],columns[4]]):
    name='group_'+str(i)
    print_panel(name,.113,.012,[(['POWER STATUS','SYSTEM CONTROL STATUS'][i],.48,.062,black)])
    label(name,x,face+.0006,hatch_top+.210)
for x,z in stations:
    box(x,face+.001,z-.017,.015,.002,.041,black,True)
    for sg in (-1,1):
        box(x+sg*.0076,face+.004,z,.0013,.008,.008,black,True)
        cyl(x+sg*.0076,face+.008,z,.004,.0015,black,ry=pi/2)
    cyl(x,face+.003,z-.023,.0065,.004,gray,True,rx=pi/2)
    cyl(x,face+.005,z-.023,.0054,.003,silver,rx=pi/2)
    cyl(x,face+.007,z-.023,.0034,.002,black,rx=pi/2)
box(.091,face+.003,hatch_top+.029,.048,.006,.028,black,True)
box(.091,face+.006,hatch_top+.029,.042,.001,.022,'161518')
box(.167,face+.002,hatch_top+.095,.033,.004,.050,gold)
cyl(.167,face+.006,hatch_top+.105,.017,.012,black,rx=pi/2)
S=SHELL
label('society',0,D+.001,B+.026)
# The closed door skin sits exactly on the wall plane. Only the hinge
# hardware projects from it. Both sets of knuckles share a single pin axis.
pin_d=.003
pin_r=.003
for z in [door_z-.081,door_z+.081]:
    box(-.162,D+.001,z,.012,.002,.034,black,True)
    for sign in (-1,1):
        cyl(-.154,D+pin_d,z+sign*.0116,pin_r,.0105,'262b33',True)
        cyl(-.154,D+pin_d,z+sign*.0176,.0024,.0016,silver)
        screw(-.163,D+.0025,z+.011*sign,r=.0019)
    cyl(-.154,D+pin_d,z,.0015,.035,gray)
# Frame-mounted keeper stays on the wall as the door swings.
box(.161,D+.0035,door_z,.009,.007,.021,gray,True)
# Drawer face on the left, separate connector face on the right.
a=4*pi/3
label('series',0,D+.001,.893,a)
label('sponsor',0,D+.001,B+.032,a)
a=2*pi/3
label('usb_face',0,D+.0006,.829,a)
label('bottom_logo',0,D+.001,B+.025,a)
for sg in [-1,1]:
    screw(sg*.163,D+.002,.615,a)
    screw(sg*.163,D+.002,1.014,a)
# The lower dark rectangle is distinct from the circular fitting. Its function is unknown.
box(0,D+.003,.536,.143,.006,.051,'23242a',True,a)
box(0,D+.0062,.536,.132,.001,.042,'090a0e',a=a)
for sg in [-1,1]:
    for zz in [.518,.554]:
        screw(sg*.067,D+.0066,zz,a,r=.0016)

# Underbody thermal housing.
box(0,0,B-.032,.32,.32,.046,dark,True)
box(0,0,B-.058,.317,.317,.008,red)
label('hot',0,.161,B-.032)
# At 01:45 / 03:41 a short cross-piece feeds a 90 degree elbow.
# Local +u is to the right, +d points out along the leg, away from the lander.
a=pi/3
pipe_u,tip_d,pipe_z=[abs(k)/S for k in fit['valveTip']]
pipe_shift=tip_d-.782
elbow_d=.604+pipe_shift
box(.058,elbow_d+.035,pipe_z,.016,.149,.105,blue,True,a)
for u,r,l,c in [(.069,.054,.015,silver),(.085,.032,.019,gray),
                ((pipe_u+.101)/2,.020,pipe_u-.101,silver),(pipe_u,.026,.034,gray)]:
    cyl(u,elbow_d,pipe_z,r,l,c,True,a,ry=pi/2)
for d,r,l,c in [(.612,.026,.047,gray),(.655,.018,.055,silver),
                (.688,.021,.016,gray),(.711,.024,.042,gold),
                (.736,.021,.014,silver),(.758,.019,.037,black)]:
    cyl(pipe_u,d+pipe_shift,pipe_z,r,l,c,True,a,rx=pi/2)
# Dark recessed bore, silver edge and ridges on the push-on coupling.
for d,r,l,c in [(.776,.0195,.004,silver),(.779,.017,.003,black),
                (.781,.01905/S,.002,'050608'),(.745,.021,.006,black)]:
    cyl(pipe_u,d+pipe_shift,pipe_z,r,l,c,a=a,rx=pi/2)
cyl(pipe_u+.030,.712+pipe_shift,pipe_z,.009,.036,silver,True,a,ry=pi/2)
# Vertical keyboard and USB-C panel. Dimensions below are SI, independent of the shell.
S=1
dc=face
kc=door_z*SHELL-.03
kd=dc-.037
box(0,dc-.063,door_z*SHELL,.410,.009,.304,'242a31',True)
box(0,kd-.011,kc,.354,.022,.123,black,True)
box(0,kd-.008,kc+.116,.112,.026,.066,black,True)
box(0,kd+.006,kc+.116,.096,.004,.052,'d8dfce',True)
print_panel('display',.091,.044,[('LAUNCH KEY',.28,.091,gray),('_ _ _ _ _ _',.64,.133,dark)])
label('display',0,kd+.0083,kc+.116)
# DJI 03:30. Central round bulkhead, four 10 mm markers on the same exterior panel.
usb_a=2*pi/3
usb_z=.721*SHELL
scene['usb']={'center':xyz(0,dc+.009,usb_z,usb_a),'yaw':usb_a}
for r,d,t,c in [(.020,.002,.003,'474b52'),(.019,.004,.003,'c5cbd1'),(.016,.0056,.0015,gray),(.0148,.0066,.0015,silver)]:
    cyl(0,dc+d,usb_z,r,t,c,True,usb_a,rx=pi/2)
for r,dep,c in [(.0036,.0076,'303640'),(.00235,.0082,'c5c9c9'),(.00172,.0088,'080a0c')]:
    box(0,dc+dep,usb_z,.0056,.00065,r*2,c,a=usb_a)
    for sign in [-1,1]:
        cyl(.0028*sign,dc+dep,usb_z,r,.00065,c,a=usb_a,rx=pi/2)
box(0,dc+.0092,usb_z,.006,.0004,.00072,gray,a=usb_a)
dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
for kind,edge,dx,dz,cx,cz,order in [('kb',.020,.190,.074,0,kc,[1,4,2,3]),('usb',.010,.021,.021,0,usb_z,[4,1,2,3])]:
    for (sx,sz),n in zip([(-1,1),(1,1),(-1,-1),(1,-1)],order):
        x,z=cx+sx*dx,cz+sz*dz
        name=kind+str(n)
        e=edge/2
        obj(name,[[-e,0,-e],[e,0,-e],[e,0,e],[-e,0,e]],[(0,1,2),(0,2,3)],[(0,0),(1,0),(1,1),(0,1)])
        mark=(cv2.aruco.generateImageMarker(dictionary,n,240) if hasattr(cv2.aruco,'generateImageMarker')
              else cv2.aruco.drawMarker(dictionary,n,240))
        cv2.imwrite(str(ASSET/(name+'.png')),mark)
        if kind=='usb':
            label(name,x,dc+.0014,z,usb_a)
        else:
            box(x,kd-.006,z,edge*1.36,.028,edge*1.36,white,True)
            label(name,x,kd+.0085,z)
# ANSI tenkeyless, 6 rows. Split the cursor island from the main keys.
rows=[
    ['Esc',None,'F1','F2','F3','F4',.5,'F5','F6','F7','F8',.5,'F9','F10','F11','F12',.25,'Prt','Scr','Pau'],
    list('`1234567890-=')+[('Back',2),.25,'Ins','Home','PgUp'],
    [('Tab',1.5)]+list('QWERTYUIOP[]')+[(chr(92),1.5),.25,'Del','End','PgDn'],
    [('Caps',1.75)]+list("ASDFGHJKL;'")+[('Enter',2.25)],
    [('Shift',2.25)]+list('ZXCVBNM,./')+[('Shift',2.75),1.25,'Up'],
    [('Ctrl',1.25),('Win',1.25),('Alt',1.25),('Space',6.25),('Alt',1.25),('Fn',1.25),('Menu',1.25),('Ctrl',1.25),.25,'Left','Down','Right']]
keys=[]
for row,items in enumerate(rows):
    u=-9.125
    for item in items:
        if item is None or isinstance(item,float):
            u+=item or 1
            continue
        name,width=item if isinstance(item,tuple) else (item,1.)
        keys.append((name,(u+width/2)*.019,kc+.052-row*.019-(.004 if row else 0),width*.019-.002))
        u+=width
assert len(keys)==87
# One atlas keeps legends legible without 87 separate texture files.
atlas=Image.new('RGB',(2048,2048),'#272b32')
pen=ImageDraw.Draw(atlas)
for i,(name,x,z,w) in enumerate(keys):
    x0,y0=i%8*256,i//8*176
    special=dict(zip("`1234567890-=[]"+chr(92)+";',./", '~!@#$%^&*()_+{}|:'+chr(34)+'<>?'))
    glyph={'Left':'← A','Right':'→ D','Up':'↑ W','Down':'↓ S','Back':'←','Enter':'↵','Space':'—',
           'Prt':'PrtSc','Pau':'Pause','Scr':'ScrLk','Win':'⊞','Menu':'▤'}.get(name,name)
    if name in special:
        glyph=name+' '+special[name]
    font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',76 if len(glyph)==1 else (58 if len(glyph)<=3 else 43))
    pen.text((x0+128,y0+62),glyph,font=font,anchor='mm',fill='#ff635e')

    e=min(w*.46,.0145)
    uv=[((x0+a)/2048,1-(y0+b)/2048) for a,b in [(2,174),(254,174),(254,2),(2,2)]]
    obj('legend'+str(i),[[-e,0,-.0075],[e,0,-.0075],[e,0,.0075],[-e,0,.0075]],[(0,1,2),(0,2,3)],uv)
atlas.save(ASSET/'keys.png')
scene['keyboard']=[]
for i,(name,x,z,w) in enumerate(keys):
    active=(name.isalpha() and len(name)==1) or name in ('Back','Del')
    scene['keyboard'].append(dict(name=name,x=x,z=z,width=w,active=active))
    if not active:
        box(x,kd+.007,z,w,.014,.017,'272b32',True)
        label('legend'+str(i),x,kd+.0145,z)
for i,(name,x,z,w) in enumerate(keys):
    if not scene['keyboard'][i]['active']:
        continue
    link('cap_'+name,(x,-kd-.007,z),mass=.008,com=(0,0,0),size=(w,.014,.017))
    joint('key_'+name,[0,1,0],.004,1.65,0,235,True)
    box(0,0,0,w,.014,.017,'272b32',True)
    label('legend'+str(i),0,.0075,0)
S=SHELL
# Moving links use their pivot as local origin.
skin=.006
link('door',xyz(-.154,D+pin_d,door_z,0),mass=1.4,com=(.154,pin_d+skin/2,0),size=(.308,skin,.228))
joint('hatch',[0,0,-1],rad(105),.27,.065)
box(.154,-pin_d-skin/2,0,.308,skin,.228,white,True)
label('hatch_label',.154,-pin_d+.00015,0)
for z in (-.081,.081):
    box(.008,.001-pin_d,z,.012,.002,.034,black,True)
    cyl(0,0,z,pin_r,.012,'252a31',True)
    for sign in (-1,1):
        screw(.009,.0025-pin_d,z+.011*sign,r=.0019)
# Latch base, folded sides and pivot move with the door.
box(.289,.002-pin_d,0,.037,.004,.024,silver,True)
for sign in (-1,1):
    box(.292,.010-pin_d,sign*.011,.031,.012,.002,gray)
    screw(.28,.0046-pin_d,sign*.006,r=.0018)
link('latch_handle',xyz(.138,D+.015,door_z,0),mass=.09,com=(-.04,0,0),size=(.104,.014,.016))
joint('latch',[0,0,1],rad(75),.045,.046,parent='door')
box(-.041,.003,0,.108,.008,.016,'c7c3b8',True)
for sign in (-1,1):
    box(-.039,0,sign*.007,.103,.012,.002,silver)
    cyl(0,0,sign*.012,.004,.002,silver)
    screw(-.013,.0075,sign*.004,r=.0015)
cyl(0,0,0,.005,.024,gray,True)
box(-.089,.006,0,.016,.011,.016,silver,True)
a=4*pi/3
# Drawer and liner in SI units. The long side of the case runs along the rails.
S=1
# DJI 03:50 / 05:00 show exposed bent red guides and a proud black pull.
# Keep the face flush. The open cache position remains unchanged.
front=.010
travel=.333
link('tray',xyz(0,face-front,tray_z*SHELL,a),a,3.1,(0,.125,0),(.454,.297,.317))
joint('drawer',[0,-1,0],travel,14,1.7,slide=True)
box(0,front-.010,0,.454,.020,.3168,white,True)
grip_z=-.038
grip_front=front+.050
pad_d0=-.148
pad_z=-.134
pad_w,pad_d=.400,.262
top=.150
box(0,pad_d0,pad_z-.005,.422,.277,.010,gray,True)
box(0,-.283,.008,.416,.007,.284,white,True)
for sg in (-1,1):
    box(.205*sg,pad_d0,.008,.009,.278,.284,white,True)
    # The moving rails still overlap the wall guides at full extension.
    box(.214*sg,-.191,-.101,.010,.342,.031,gray,True)
    box(.222*sg,-.191,-.101,.006,.342,.016,silver,True)
    for z in (-.112,-.09):
        box(.220*sg,-.191,z,.004,.342,.004,silver)
    for dd in [-.258,-.148,-.033]:
        cyl(.225*sg,dd,-.101,.004,.002,gray,ry=pi/2)
    x=sg*.141
    box(x,front+.040,-.012,.032,.004,.083,'ab2032',True)
    for q in (-1,1):
        z=-.012+q*.04
        box(x,front+.020,z,.032,.040,.004,red,True)
        box(x,front+.002,z-q*.006,.031,.004,.016,red,True)
        screw(x,front+.005,z-q*.009,r=.003)
    box(x,front+.0424,-.012,.013,.0006,.003,white)
    if sg>0: box(x,front+.0424,-.012,.003,.0006,.013,white)
    x=.102*sg
    box(x,front+.003,grip_z,.029,.006,.031,'171a1d',True)
    box(x,front+.0245,grip_z,.014,.037,.022,'101318',True)
    cyl(x,grip_front-.007,grip_z,.007,.022,'101318',True)
    for dz in (-.011,.011):
        screw(x,front+.0065,grip_z+dz,r=.002)
box(0,grip_front-.007,grip_z,.204,.014,.022,'101318',True)
box(0,grip_front-.007,grip_z+.011,.191,.010,.0006,'26292e')
cyl(0,front+.0004,.149,.006,.0008,black,rx=pi/2)
screw(0,front+.001,.149,r=.003)
case_w,case_d,case_h=.220,.120,.157
clearance=.003
hole_w,hole_d=case_d+2*clearance,case_w+2*clearance
rim=.211
floor=top-pad_z-rim
foam='ca782a'
scene['drawer']={'travel':travel,'pullGap':grip_front-.014-front,'projection':grip_front-front,'top':top,'depth':rim,'pad':[pad_w,pad_d,top-pad_z]}
box(0,pad_d0,pad_z+floor/2,pad_w,pad_d,floor,'81471c',True)
for side in [-1,1]:
    box(side*(pad_w+hole_w)/4,pad_d0,pad_z+floor+rim/2,
        (pad_w-hole_w)/2,pad_d,rim,foam,True)
    box(0,pad_d0+side*(pad_d+hole_d)/4,pad_z+floor+rim/2,
        hole_w,(pad_d-hole_d)/2,rim,foam,True)
# Mottled foam surface. Four solid walls remain the actual contact geometry.
verts=[]
faces=[]
for sign in [-1,1]:
    for x,y,w,h in [(sign*(pad_w+hole_w)/4,0,(pad_w-hole_w)/2,pad_d),
                    (0,sign*(pad_d+hole_d)/4,hole_w,(pad_d-hole_d)/2)]:
        j=len(verts)
        verts.extend([[x+dx*w/2,y+dy*h/2,0] for dx,dy in [(-1,-1),(1,-1),(1,1),(-1,1)]])
        faces.extend([(j,j+1,j+2),(j,j+2,j+3)])
obj('foam',verts,faces,[(x/pad_w+.5,y/pad_d+.5) for x,y,_ in verts])
grain=np.random.default_rng(13).normal(0,20,(390,600,1))
Image.fromarray((grain+[235,150,57]).clip(0,255).astype('uint8')).save(ASSET/'foam.png')
label('foam',0,pad_d0,pad_z+floor+rim+.00015)
S=SHELL
# Toggle guards. 16 mm folded red shell with an open back, 18 mm pin.
# The rolled lower edge is 45 mm below the pin. Opening about -X lifts the lip.
S=1
profile('guard_cheek',.0018,[(-.003,.001),(.003,.003),(.012,.001),(.018,-.008),
    (.018,-.038),(.014,-.042),(.007,-.040),(.002,-.029),(-.003,-.005)])
profile('guard_spine',.0154,[(.003,.003),(.012,.001),(.018,-.008),(.016,-.010),(.003,.000)])
profile('guard_toe',.016,[(.014,-.039),(.018,-.037),(.021,-.041),(.021,-.044),(.017,-.044),(.014,-.042)])
for i,(x,z) in enumerate(stations,1):
    link('guard_'+str(i),xyz(x,face+.008,z,0),mass=.015,com=(0,-.012,-.020),size=(.016,.021,.049))
    joint('cover_'+str(i),[-1,0,0],rad(108),.011,.013)
    lacquer='ac1024'
    for sign in (-1,1):
        part('guard_cheek',(sign*.0068,0,0),[],lacquer,True)
        cyl(sign*.0084,0,0,.0037,.0009,'20212a',ry=pi/2)
        cyl(sign*.0088,0,0,.002,.0004,silver,ry=pi/2)
    part('guard_spine',(0,0,0),[],lacquer,True)
    part('guard_toe',(0,0,0),[],lacquer,True)
    box(0,.017,-.023,.0154,.002,.031,lacquer,True)
    cyl(0,.019,-.043,.002,.016,red,True,ry=pi/2)
    cyl(0,0,0,.002,.017,silver,ry=pi/2)
    for j in range(-3,4):
        cyl(.00136*j,0,0,.0036,.0011,'292931',ry=pi/2)
    # Effective inertia includes the moving hardware inside the panel.
    link('toggle_'+str(i),xyz(x,face+.006,z-.023,0),mass=.014,com=(0,-.01056,-.00396),size=(.00924,.02508,.01188))
    joint('switch_'+str(i),[-1,0,0],rad(50),.004,.003)
    # Shaft rests at -25 degrees, reaching +25 degrees when raised.
    cyl(0,.00634,-.00296,.002,.014,silver,True,rx=rad(115))
    cyl(0,.01224,-.00571,.0031,.005,'c6c7cb',True,rx=rad(115))
    cyl(0,.01450,-.00676,.0027,.0006,'858b91',rx=rad(115))
link('plunger',xyz(.167,face+.020,hatch_top+.105,0),mass=.05,com=(0,0,0),size=(.031,.020,.031))
joint('button',[0,1,0],.009,5,0,520,True)
cyl(0,0,0,.015,.020,red,True,rx=pi/2)
S=SHELL
a=pi/3
# Video 01:45: points back toward the elbow. At 03:30 the grip hangs down.
link('tap',xyz(pipe_u+.048,.712+pipe_shift,pipe_z,a),a,.095,(.008,.051,0),(.022,.112,.016))
joint('valve',[-1,0,0],pi/2,.05,.086)
cyl(0,0,0,.011,.018,silver,True,ry=pi/2)
box(.005,-.016,0,.012,.035,.014,silver,True,rz=-.32)
box(.012,-.067,0,.009,.083,.017,white,True)
cyl(.012,-.108,0,.0085,.009,white,True,ry=pi/2)
tag(model,'plugin',filename='libLanderInterlocks.so',name='LanderInterlocks')
p=tag(model,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
tag(p,'topic','/lander/joints')
for l in scene['links'][1:]:
    tag(p,'joint_name',l['joint'])
E.indent(sdf)
E.ElementTree(sdf).write(ASSET/'model.sdf',encoding='unicode')
# A free rigid body so a robot can remove, carry, and reinsert the cache.
# Origin on bottom of case, model pose in servicing.sdf expressed in tray frame.
S=1
cache=E.Element('sdf',version='1.9')
model=tag(cache,'model',name='sample_cache')
link('cache',mass=.62,com=(-.005,0,.064),size=(case_w,case_d,case_h))
cache_link=scene['links'][-1]
tray=next(l for l in scene['links'] if l['name']=='tray')
offset=[0,-pad_d0,pad_z+floor]
cache_link.update(parent='tray',origin=[v+t for v,t in zip(tray['origin'],xyz(0,pad_d0,offset[2],tray['yaw']))],yaw=tray['yaw']+pi/2)
scene['cache']={'size':[case_w,case_d,case_h],'hole':[hole_w,hole_d],'trayOffset':offset}
# Hollow folded steel case. Local +X points from the hinge to the lock.
paint='1e2126'
steel='444952'
tag(model,'self_collide','false')
tag(model,'allow_auto_disable','false')
box(0,0,.003,.213,.118,.006,'111317',True)
for sign in (-1,1):
    box(0,sign*.0555,.074,.207,.003,.136,paint,True)
    box(0,sign*.056,.141,.211,.005,.003,'101215',True)
    for x in [-.098,.098]:
        box(x,sign*.057,.072,.005,.002,.13,'292c31')
    box(sign*.102,0,.074,.003,.108,.136,paint,True)
    for d in (-.039,.039):
        box(sign*.104,d,.096,.002,.003,.085,'0d1012')
        cyl(sign*.105,d,.127,.0026,.002,gray,ry=pi/2)
# Fixed knuckles at the left and the keeper under the right lip.
box(-.105,0,.129,.002,.082,.021,steel,True)
for d in (-.03,0,.03):
    cyl(-.106,d,.143,.0039,.014,steel,True,rx=pi/2)
box(.096,0,.1395,.009,.038,.005,'6b7077',True)
for d in [-.013,.013]:
    cyl(.104,d,.138,.002,.002,gray,ry=pi/2)
# White stencil with an original rover outline, as seen at 00:05.
print_panel('case_label',.185,.079,[],paint)
im=Image.open(ASSET/'case_label.png')
pen=ImageDraw.Draw(im)
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',165)
pen.text((767,211),'URC',font=font,anchor='mm',fill='#f3f2eb')
for x in (96,242,388):
    pen.ellipse((x-40,281,x+40,361),outline='#d4d6d4',width=10)
    pen.line([(x,321),(240,234)],'#e5e6e2',8)
pen.polygon([(70,171),(396,171),(357,246),(110,246)],outline='#f4f4f4',width=9)
pen.line([(190,171),(190,63),(291,63)],'#e1e3e2',10)
pen.rectangle((154,43,289,81),outline='white',width=7)
pen.line([(350,171),(395,90),(462,156),(476,128)],'#e2e2e1',10)
im.save(ASSET/'case_label.png')
for sg in [-1,1]:
    label('case_label',0,.0574,.072,0 if sg>0 else pi)
# The tipped case at 01:23 exposes 8 square sockets across and 4 down.
# Row 1 is the far row when looking from the URC stencil side.
rows=['...XX./.', '.XX.X..X', 'X.X.XX.X', '.X.X..X.']
pitch=.020
x0=-.080
d0=-.030
holes=[]
# Only the thin upper sheet separates the sockets. Below it all rods share
# a single cavity from the inner floor to the bottom of the sheet.
foam='303238'
deck=.098
thickness=.002
bed=.014
radius=.0063
depth=deck-thickness/2
box(0,0,.010,.201,.108,.008,'121417',True)
for x,w in [(-.09625,.0085),(.08625,.0285)]:
    box(x,0,depth,w,.108,thickness,foam,True)
for sg in (-1,1):
    box(-.010,sg*.048,depth,.164,.012,thickness,foam,True)
for i in range(9):
    box(x0+(i-.5)*pitch,0,depth,.004,.084,thickness,foam,True)
for i in range(5):
    for col in range(8):
        box(x0+col*pitch,d0+(i-.5)*pitch,depth,.016,.004,thickness,foam,True)
# The 15 preloaded rods are separate free models in servicing.sdf. Transform
# a point on the rod axis at the sheet mid-plane to the centre of its base.
world_file=OUT/'servicing.sdf'
world_text=world_file.read_text()
marker='  <!-- generated tubes -->'
end_marker='  <!-- end generated tubes -->'
prefix,rest=world_text.split(marker)
suffix=rest.split(end_marker)[1]
world=prefix+marker+'\n'
for row,pattern in enumerate(rows):
    for col,state in enumerate(pattern):
        x,d=x0+col*pitch,d0+row*pitch
        hole=dict(row=row+1,col=col+1,xyz=[x,-d,deck],state=state)
        holes.append(hole)
        if state=='.':
            continue
        dx,dy=(.505,-.19) if state=='/' else (0.,0.)
        slope=hypot(dx,dy)
        lean=atan2(slope,1)
        z=bed+radius*sin(lean)
        pose=[x-dx*(depth-z),-d-dy*(depth-z),z,0,lean,atan2(dy,dx)]
        name=f'tube_{row+1}_{col+1}'
        hole.update(name=name,pose=pose)
        world+=('    <include><uri>model://urc_lander/rack_tube.sdf</uri>'
                f'<name>{name}</name><pose relative_to="sample_cache">{vec(pose)}</pose></include>\n')
generated_world = world + end_marker + suffix
if args.drive_world:
    # Five physics steps per 100 Hz controller update on the laptop.
    drive = E.fromstring(generated_world)
    drive.find('world/physics/max_step_size').text = '0.002'
    E.ElementTree(drive).write(args.drive_world, encoding='unicode')
else:
    world_file.write_text(generated_world)
scene['cache'].update(holes=holes,unlockDeg=88,openDeg=210,bed=bed,rackZ=depth,
                      thickness=thickness,aperture=.016,tubeRadius=radius,length=.115)

# Lid and its hardware move about the pin, including the carrying grip.
link('cache_top',(-.106,0,.143),mass=.242,com=(.103,0,.015),size=(.216,.120,.037))
joint('cache_lid',[0,-1,0],rad(210),.085,.32,parent='cache')
box(.106,0,.007,.216,.120,.014,'2b2f35',True)
box(.106,0,-.0001,.211,.116,.0002,'15171a')
for sg in [-1,1]:
    box(.106,sg*.057,.005,.213,.004,.011,'191d23')
    box(.106,sg*.042,.014,.179,.006,.002,'373b40')
    cyl(0,sg*.015,0,.004,.015,gray,True,rx=pi/2)
    box(.006,sg*.015,.003,.013,.014,.004,steel)
    x=.080+sg*.064
    box(x,0,.017,.021,.041,.005,black,True)
    for d in (-.013,.013):
        cyl(x,d,.020,.0027,.002,gray)
        cyl(x,d,-.0008,.0027,.0015,gray)
    box(x,0,.035,.007,.013,.036,'24282f',True)
    cyl(x,0,.021,.004,.028,gray,rx=pi/2)
    cyl(x,0,.052,.004,.015,gray,rx=pi/2)
cyl(.080,0,.052,.004,.128,gray,True,ry=pi/2)
cyl(.080,0,.052,.009,.111,black,True,ry=pi/2)
for j in range(-6,7):
    cyl(.080+.008*j,0,.052,.0093,.0011,'32373e',ry=pi/2)
# Quarter-turn cam. At zero the tongue sits under the keeper. At 90 degrees
# it points toward the stencil side, as seen under the open lid at 01:23.
cyl(.177,0,.015,.011,.002,steel,True)
cyl(.177,0,-.002,.009,.004,gray,True)
for x,d in [(.190,0),(.177,.013)]:
    cyl(x,d,.0145,.0017,.001,gold)
link('cache_rotor',(.071,0,.143),mass=.028,com=(.002,0,.008),size=(.051,.051,.045))
joint('cache_lock',[0,0,-1],pi/2,.007,.009,parent='cache_top')
cyl(0,0,.005,.0055,.034,silver,True)
cyl(0,0,.021,.008,.010,silver,True)
box(0,0,.030,.007,.034,.016,'aab2bb',True)
box(0,0,.038,.007,.012,.001,gold)
box(.010,0,-.009,.030,.009,.004,'b9c3cc',True)
cyl(.025,0,-.009,.004,.004,silver,True)
cyl(0,0,-.012,.004,.002,steel)
# The tongue ends at 100 mm, short of the 100.5 mm inner wall.
tag(model,'plugin',filename='libLanderInterlocks.so',name='LanderInterlocks')
p=tag(model,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
tag(p,'topic','/sample_cache/joints')
for key in ('cache_lock','cache_lid'):
    tag(p,'joint_name',key)
E.indent(cache)
E.ElementTree(cache).write(ASSET/'sample_cache.sdf',encoding='unicode')
# Both versions have the same mass, continuous body and capped end. The
# amber ring identifies the practice piece. No tube has a joint or a guide.
for practice in (False, True):
    loose=E.Element('sdf',version='1.9')
    tube_model='sample_tube' if practice else 'rack_tube'
    model=tag(loose,'model',name=tube_model)
    link('practice_tube' if practice else 'rack_tube',mass=.024,com=(0,0,.056),size=(.014,.014,.115))
    cyl(0,0,.053,radius,.106,'c9d0d4',True)
    cyl(0,0,.105,.00665,.002,'db8f26' if practice else 'a0adb5')
    cyl(0,0,.1105,.0071,.009,'f3f0e5',True)
    cyl(0,0,.115,.0063,.0005,'dfded8')
    cyl(0,0,.11535,.0026,.0003,'777677')
    cyl(0,0,.1156,.00175,.00025,'363436')
    E.indent(loose)
    E.ElementTree(loose).write(ASSET/(tube_model+'.sdf'),encoding='unicode')
scene['shapes']=[s for s in scene['shapes'] if s]
(OUT/'geometry.json').write_text(json.dumps(scene))
print(len(scene['shapes']),'visuals,',len(sdf.findall('.//collision'))+len(cache.findall('.//collision'))+16*len(loose.findall('.//collision')),'collisions')
