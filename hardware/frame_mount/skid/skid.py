# Printed skid for the wing caster holes H15/H16 (M2, 13.46 apart at x +-6.73, y 42.35 shared).
# Local frame: z=0 wing underside, -z toward the floor. H = wing underside to floor.
# v2: M2x10 button head from BELOW, head recessed in a boss, M2 nut on the wing top.
import cadquery as cq
HOLE_SP=13.46; R_DOME=8.0; FL_T=2.5
HEAD_SEAT=6.3      # head seat depth below wing underside: 10 - 6.3 = 3.7 -> 2.1 above wing top for the nut
def skid(H):
    flange=cq.Workplane().box(22,10,FL_T,centered=(True,True,False)).translate((0,0,-FL_T)).edges("|Z").fillet(2)
    dome=cq.Workplane().sphere(R_DOME).translate((0,0,-H+R_DOME)).intersect(cq.Workplane().box(40,40,H,centered=(True,True,False)).translate((0,0,-H)))
    s=flange.union(dome)
    if H>R_DOME: s=s.union(cq.Workplane().circle(R_DOME).extrude(-(H-R_DOME)))
    boss_bot=H-1.5
    for x in (-HOLE_SP/2,HOLE_SP/2):
        s=s.union(cq.Workplane().circle(3.0).extrude(-boss_bot).translate((x,0,0)))
    s=s.intersect(cq.Workplane().box(40,10.4,40).translate((0,0,-10)))   # 0.4 mm clear of J1 tails
    for x in (-HOLE_SP/2,HOLE_SP/2):
        s=s.cut(cq.Workplane().circle(1.1).extrude(-HEAD_SEAT-0.1).translate((x,0,0.05)))          # 2.2 clearance
        s=s.cut(cq.Workplane().circle(2.0).extrude(boss_bot-HEAD_SEAT+1).translate((x,0,-boss_bot-1)))  # head counterbore 4.0
    return s
out='/mnt/project-files/frame-mount/skid/'
if __name__=='__main__':
    for H in (9.0,9.5,10.0,10.5):
        s=skid(H); tag=('%.1f'%H).replace('.','p')
        cq.exporters.export(s.rotate((0,0,0),(1,0,0),180),out+'skid_%smm.stl'%tag,tolerance=0.01,angularTolerance=0.1)
        cq.exporters.export(s,out+'skid_%smm.step'%tag)
        bb=s.val().BoundingBox(); print(H,s.val().isValid(),'%.2f..%.2f'%(bb.zmin,bb.zmax))
