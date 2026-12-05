# frame_mount_module draft 6 — parametric (CadQuery). Shared robot frame:
# x from centreline, y from sensor row (rear +), z = main-board underside 0, floor at -15.1.
import cadquery as cq, math
FLOOR=-15.1
WHEEL_OD=30.0            # incl. O-rings
YA=171.6                 # axle y (motor front 0.6 mm behind board rear edge 158.5)
ZA=FLOOR+WHEEL_OD/2      # axle height
R_MOT=12.5; R_IN=12.75; R_OUT=15.0
BAT=(17.1,19.3,54.1)     # CODDAR 3S 350 measured 54.1 x 17.1 x 19.3, standing upright, lead out the top
MOTOR_L=55.8             # gearbox face -> encoder magnet end (measured)
GEAR_L=13.9; R_GEAR=12.3; R_CAN=12.0; ENC_PCB=50.1
CUP_W=1.5
GAP=BAT[0]+0.8+2*CUP_W+2*1.0   # cup between the motor ends, 1 mm clear of each encoder magnet
FACE_X=GAP/2+MOTOR_L     # gearbox face x
BRK_T=2.5                # face bracket thickness
FACE_HOLE_SP=17.0        # face M3 spacing, est. from photo (MEASURE)
SHAFT_L=12.3
WHEEL_W=12.0
YMAX=YA+15.0             # rear limit (wheel rear)
ZMIN=FLOOR+2.0           # nothing printed lower than 2 mm above floor
PL_TOP=-2.5; PL_T=3.0    # plate under board, clears pin tails (max 1.8 below board)
HOLES=[(25.6,144.5),(-25.6,144.5),(15,151.5),(-15,151.5)]
S45=math.sqrt(0.5)

def box(x0,x1,y0,y1,z0,z1):
    return cq.Workplane().box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def tube_x(x0,x1,r_out,r_in=0,y=YA,z=ZA):
    w=cq.Workplane("YZ").workplane(offset=x0).center(y,z).circle(r_out)
    if r_in: w=w.circle(r_in)
    return w.extrude(x1-x0)
def local(shape):  # local (x, radial@45deg, normal) -> global, about the axle
    return shape.rotate((0,0,0),(1,0,0),45).translate((0,YA,ZA))
def keep(shape):   # floor and length trims
    return shape.intersect(box(-200,200,0,YMAX,ZMIN,100))

def station(side):  # side=+1 right, -1 left ; returns fixed half (with face bracket), cap
    def X(a,b): return (min(side*a,side*b),max(side*a,side*b))
    # fixed upper-front half of the ring over the gearbox
    xa,xb=X(GAP/2+0.8,FACE_X)   # draft 6: full-length sleeve (reference idea)
    ring=tube_x(xa,xb,R_OUT,R_IN)
    half_up=local(cq.Workplane().box(400,100,100).translate((0,0,50)))
    fixed=ring.intersect(half_up)
    # face bracket disc with shaft clearance and 2x M3
    fa,fb=X(FACE_X,FACE_X+BRK_T)
    br=tube_x(fa,fb,R_OUT).cut(tube_x(fa-1,fb+1,4.0))
    for dy in (-FACE_HOLE_SP/2,FACE_HOLE_SP/2):
        br=br.cut(tube_x(fa-1,fb+1,1.7,y=YA+dy))
    fixed=fixed.union(br)
    # tabs on the 45 deg split plane: rear-top (+) and front-bottom (-)
    cap=tube_x(*X(GAP/2+0.8,FACE_X-2.3),R_OUT,R_IN).intersect(local(cq.Workplane().box(400,100,100).translate((0,0,-50))))
    for cx in (side*(FACE_X-6.8), side*(GAP/2+20.0)):
      for s in (1,-1):
          r0,r1=(R_IN-0.5,18.5)
          ylo,yhi=(r0,r1) if s>0 else (-r1,-r0)
          tf=local(cq.Workplane().box(9,yhi-ylo,3.5,centered=False).translate((cx-4.5,ylo,0)))
          tc=local(cq.Workplane().box(9,yhi-ylo,3.5,centered=False).translate((cx-4.5,ylo,-3.5)))
          hole=local(cq.Workplane().circle(1.2).extrude(20).translate((cx,s*16.3,-10)))
          nut=local(cq.Workplane().polygon(6,4.2/math.cos(math.pi/6)).extrude(1.9).translate((cx,s*16.3,3.5-1.9)))
          fixed=fixed.union(tf).cut(hole).cut(nut)
          cap=cap.union(tc).cut(hole)
        # keep the motor bore clear
    fixed=fixed.cut(tube_x(*X(GAP/2-1,FACE_X),R_IN))
    px=sorted((side*(FACE_X-ENC_PCB-2.6),side*(FACE_X-ENC_PCB+5.0)))
    fixed=fixed.cut(box(px[0],px[1],YA-7.6,YA+7.6,ZA+5,ZA+30))   # encoder plug window
    cap=cap.cut(tube_x(*X(GAP/2-1,FACE_X),R_IN))
    return keep(fixed),keep(cap)

# plate: front pad under the board + cross strip to both stations, rib below
plate=box(-32,32,141,158.8,PL_TOP-PL_T,PL_TOP)
plate=plate.union(box(-FACE_X-BRK_T,FACE_X+BRK_T,152,158.8,PL_TOP-PL_T,PL_TOP))
for s in (1,-1):
    x0,x1=sorted((s*20,s*(FACE_X-GEAR_L-1)))
    plate=plate.union(box(x0,x1,153.5,157.5,PL_TOP-PL_T-4,PL_TOP-PL_T))
plate=plate.cut(box(-8,8,143,150,PL_TOP-PL_T-1,PL_TOP+1))   # weight / wiring window
for (hx,hy) in HOLES:
    boss=cq.Workplane().circle(3.25).extrude(-PL_TOP).translate((hx,hy,PL_TOP))
    plate=plate.union(boss)
    plate=plate.cut(cq.Workplane().circle(1.65).extrude(20).translate((hx,hy,-10)))
    plate=plate.cut(cq.Workplane().polygon(6,5.7/math.cos(math.pi/6)).extrude(2.5).translate((hx,hy,PL_TOP-PL_T)))
# upright battery cup between the motor ends; the lead comes out of the top
cx0=BAT[0]/2+0.4; cy0=BAT[1]/2+0.4
CUP_B=ZMIN; CUP_TOP=ZMIN+2.0+30.0               # walls hold the lower 30 mm of the pack
cup=box(-cx0-CUP_W,cx0+CUP_W,YA-cy0-CUP_W,YA+cy0+CUP_W,CUP_B,CUP_TOP)
cup=cup.cut(box(-cx0,cx0,YA-cy0,YA+cy0,CUP_B+2.0,CUP_TOP+1))
cup=cup.cut(box(-cx0-CUP_W-1,cx0+CUP_W+1,YA-5,YA+5,CUP_B+8,CUP_TOP-6))   # side windows (weight, and hand access)
for zs in (CUP_B+3.0, CUP_TOP-5.0):                                       # velcro strap slots front and rear walls
    cup=cup.cut(box(-6,6,YA-cy0-CUP_W-1,YA+cy0+CUP_W+1,zs,zs+2.2))
cup=cup.cut(box(-5,5,YA-cy0+3,YA+cy0-3,CUP_B-1,CUP_B+3))                  # floor window
bridge=box(-cx0-CUP_W,cx0+CUP_W,152,YA-cy0-CUP_W+0.1,PL_TOP-PL_T,PL_TOP)  # ties the cup to the cross strip under the board edge
bridge=bridge.union(box(-cx0-CUP_W,cx0+CUP_W,158.7,YA-cy0-CUP_W+0.1,CUP_B,PL_TOP))
plate=plate.union(cup).union(bridge)
BATTERY=box(-BAT[0]/2,BAT[0]/2,YA-BAT[1]/2,YA+BAT[1]/2,CUP_B+2.0,CUP_B+2.0+BAT[2])
caps=[]
for s in (1,-1):
    f,c=station(s); plate=plate.union(f); caps.append(c)
plate=keep(plate)
plate=plate.cut(box(-44.6,44.6,155.5,158.8,-1.8,4.0))   # clear the main board rear edge + pin tails (sleeves run under it)

def wheel(side):
    x0=side*(FACE_X+BRK_T+0.5)   # 0.5 mm gap to bracket
    xs=sorted((x0, x0+side*WHEEL_W))
    a,b=xs
    rim=tube_x(a,b,(WHEEL_OD-1.6)/2-0.0, (WHEEL_OD-1.6)/2-2.0)
    web=tube_x(*( (a,a+3) if side>0 else (b-3,b) ),(WHEEL_OD-1.6)/2-1.0,5.5)
    hl=sorted((x0, side*(FACE_X+SHAFT_L)))
    hub=tube_x(hl[0],hl[1],6.0)
    w=rim.union(web).union(hub)
    # D bore 4 mm, flat at 3.5
    bore=tube_x(hl[0]-1,hl[1]+1,2.05).intersect(box(-200,200,YA-3,YA+3.4-2.0+0.05,-50,50))
    w=w.cut(bore)
    # O-ring grooves (2 mm cord): groove bottom r = OD/2 - 2
    rr=(WHEEL_OD-1.6)/2
    for off in (3.0,WHEEL_W-3.0):
        g0=sorted((x0+side*(off-1.1), x0+side*(off+1.1)))
        w=w.cut(tube_x(g0[0],g0[1],rr+1,WHEEL_OD/2-2.0))
    # lightening holes in web
    for k in range(5):
        t=2*math.pi*k/5
        w=w.cut(tube_x(a-1,b+1,2.4,y=YA+9.0*math.cos(t),z=ZA+9.0*math.sin(t)).intersect(
            box(min(a,b)-1, min(a,b)+18,-1e3,1e3,-1e3,1e3)) if False else
            cq.Workplane("YZ").workplane(offset=(a if side>0 else b-3)-1).center(YA+9.0*math.cos(t),ZA+9.0*math.sin(t)).circle(2.3).extrude(5))
    # M2 set screw pilot (radial, from top)
    w=w.cut(cq.Workplane().circle(0.85).extrude(10).translate((x0+side*5,YA,ZA)))
    return w

wheels=[wheel(1),wheel(-1)]
def motor(side):
    e=sorted((side*(FACE_X-MOTOR_L),side*(FACE_X-ENC_PCB))); a=sorted((side*(FACE_X-ENC_PCB),side*(FACE_X-GEAR_L))); g=sorted((side*(FACE_X-GEAR_L),side*FACE_X)); sh=sorted((side*FACE_X,side*(FACE_X+SHAFT_L)))
    m=tube_x(*e,7.5).union(tube_x(*a,R_CAN)).union(tube_x(*g,R_GEAR)).union(tube_x(*sh,2.0))
    pcb=sorted((side*(FACE_X-ENC_PCB),side*(FACE_X-ENC_PCB-1.6)))
    m=m.union(tube_x(*pcb,12.6))
    plug=box(min(side*(FACE_X-ENC_PCB-1.6),side*(FACE_X-ENC_PCB+4)),max(side*(FACE_X-ENC_PCB-1.6),side*(FACE_X-ENC_PCB+4)),YA-6.85,YA+6.85,ZA+10,ZA+17.5)
    return m.union(plug)
motors=[motor(1),motor(-1)]

def to_step(s):  # shared -> board STEP coords (origin H1, y flipped)
    return s.mirror("XZ",(0,37.5,0)).translate((6,0,0))
out="/mnt/project-files/frame-mount/draft6/"
import os
A=cq.Assembly(name="frame_draft6")
A.add(to_step(plate),name="frame_plate",color=cq.Color(0.9,0.45,0.1,1))
A.add(to_step(caps[0]),name="motor_cap_R",color=cq.Color(0.95,0.75,0.2,1))
A.add(to_step(caps[1]),name="motor_cap_L",color=cq.Color(0.95,0.75,0.2,1))
A.add(to_step(wheels[0]),name="wheel_R",color=cq.Color(0.15,0.15,0.15,1))
A.add(to_step(wheels[1]),name="wheel_L",color=cq.Color(0.15,0.15,0.15,1))
A.add(to_step(motors[0]),name="REF_motor_R",color=cq.Color(0.7,0.7,0.75,1))
A.add(to_step(motors[1]),name="REF_motor_L",color=cq.Color(0.7,0.7,0.75,1))
A.add(to_step(BATTERY),name="REF_battery_CODDAR350_55x19x17",color=cq.Color(0.95,0.8,0.1,1))
A.save(out+"frame_draft6_assembly.step")
cq.exporters.export(to_step(plate),out+"frame_plate.stl",tolerance=0.02,angularTolerance=0.1)
cq.exporters.export(to_step(plate),out+"frame_plate.step")
cq.exporters.export(caps[0],out+"motor_cap_x2.stl",tolerance=0.02,angularTolerance=0.1)
cq.exporters.export(wheels[0],out+"wheel_x2.stl",tolerance=0.02,angularTolerance=0.1)
cq.exporters.export(wheels[0],out+"wheel.step")
cq.exporters.export(caps[0],out+"motor_cap.step")
for n,s in [("plate",plate),("cap",caps[0]),("wheel",wheels[0])]:
    bb=s.val().BoundingBox(); print(n,'valid',s.val().isValid(),'x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f vol %.1f cm3'%(bb.xmin,bb.xmax,bb.ymin,bb.ymax,bb.zmin,bb.zmax,s.val().Volume()/1000))
