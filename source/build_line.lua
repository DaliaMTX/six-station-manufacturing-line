-- Builds the complete line. Globals: DIR, DOUBLE_GRIPPER, OUTFILE
for _,f in ipairs{'config','kin','tools'} do dofile(DIR..'/'..f..'.lua') end
local function rd(f) local h=assert(io.open(DIR..'/'..f)); local s=h:read'a'; h:close(); return s end
for _,h in ipairs(sim.getObjectsInTree(sim.handle_scene)) do if sim.isHandle(h) and sim.getObjectAlias(h)=='Floor' then sim.removeModel(h) end end
sim.setBoolParam(sim.boolparam_dynamics_handling_enabled,false)
local COL,DET=sim.objectspecialproperty_collidable,sim.objectspecialproperty_detectable
local function dummy(n,p,m) local d=sim.createDummy(.01); sim.setObjectAlias(d,n); sim.setObjectInt32Param(d,sim.objintparam_visibility_layer,0); if p then sim.setObjectParent(d,p,true) end; if m then sim.setObjectMatrix(d,m) end; return d end
local root=dummy'Manufacturing_Line'
local G={}; for k,n in pairs{conv='Station1_Input_conveyor',mag='Station1_Magazine',sen='Station1_Sensors',cnc='Station2_CNC_cell',insp='Station3_Inspection_sorting',asm='Station4_Assembly',weld='Station5_Laser_welding',pal='Station6_Palletizing',safe='Safety',ctl='Control'} do G[k]=dummy(n,root) end
dummy('Parts',root)
local function fin(h,n,g,c,tr,prop)
    sim.setObjectAlias(h,n); if g then sim.setObjectParent(h,g,true) end
    sim.setShapeColor(h,nil,sim.colorcomponent_ambient_diffuse,c); if tr and tr>0 then sim.setShapeColor(h,nil,sim.colorcomponent_transparency,{tr}) end
    sim.setObjectInt32Param(h,sim.shapeintparam_static,1); sim.setObjectInt32Param(h,sim.shapeintparam_respondable,0); sim.setObjectSpecialProperty(h,prop or COL); return h
end
local function box(n,g,c,x0,y0,z0,x1,y1,z1,tr,prop)
    local h=sim.createPrimitiveShape(sim.primitiveshape_cuboid,{math.abs(x1-x0),math.abs(y1-y0),math.abs(z1-z0)},0)
    sim.setObjectPosition(h,{(x0+x1)/2,(y0+y1)/2,(z0+z1)/2}); return fin(h,n,g,c,tr,prop)
end
local function cyl(n,g,c,p,d,l,axis)
    local h=sim.createPrimitiveShape(sim.primitiveshape_cylinder,{d,d,l},0); sim.setObjectPosition(h,p)
    if axis=='x' then sim.setObjectOrientation(h,{0,math.pi/2,0}) elseif axis=='y' then sim.setObjectOrientation(h,{math.pi/2,0,0}) end; return fin(h,n,g,c)
end
local dark,alu,blue,yel,blk,steel,white={.22,.25,.28},{.78,.80,.82},{.10,.30,.60},{.98,.78,.05},{.07,.07,.08},{.62,.64,.67},{.86,.87,.86}
box('Floor',G.safe,{.50,.52,.51},-8.6,-5.2,-.05,8.6,14.0,-.001)
-- conveyor (same position and size as the midterm: x -7.00 .. -1.15, belt top 0.85)
box('Belt',G.conv,blk,-7,-.23,.838,-1.15,.23,.85)
box('Frame_right',G.conv,alu,-7.04,-.28,.73,-1.11,-.23,.87); box('Frame_left',G.conv,alu,-7.04,.23,.73,-1.11,.28,.87)
cyl('Drum_in',G.conv,steel,{-7,0,.777},.12,.45,'y'); cyl('Drum_out',G.conv,steel,{-1.15,0,.777},.12,.45,'y')
for i=0,4 do local x=-6.9+i*1.4125
    box('Leg_R'..i,G.conv,dark,x-.03,-.27,0,x+.03,-.21,.73); box('Leg_L'..i,G.conv,dark,x-.03,.21,0,x+.03,.27,.73); box('Brace'..i,G.conv,dark,x-.02,-.21,.30,x+.02,.21,.34) end
box('Drive_motor',G.conv,blue,-1.40,.28,.62,-1.12,.46,.80)
for i=0,9 do box('Belt_mark_'..i,G.conv,{.35,.35,.37},-6.956+i*.575,-.2,.8500,-6.944+i*.575,.2,.8510) end
-- magazine feeder at x = -6.65
local X=-6.65
box('Slide_plate',G.mag,steel,X-.06,-.05,.850,X+.06,.05,.853)
box('Guide_right',G.mag,{.55,.75,.90},X-.06,-.062,.856,X+.06,-.054,1.72,.6); box('Guide_left',G.mag,{.55,.75,.90},X-.06,.054,.856,X+.06,.062,1.72,.6)
box('Guide_front',G.mag,{.55,.75,.90},X+.054,-.054,.908,X+.060,.054,1.72,.6); box('Guide_back',G.mag,{.55,.75,.90},X-.060,-.054,.908,X-.054,.054,1.72,.6)
box('Post_right',G.mag,dark,X-.10,-.36,0,X+.10,-.29,1.80); box('Post_left',G.mag,dark,X-.10,.29,0,X+.10,.36,1.80)
box('Top_beam',G.mag,blue,X-.14,-.38,1.80,X+.14,.38,1.92)
box('Hold_right',G.mag,dark,X-.02,-.29,1.55,X+.02,-.062,1.59); box('Hold_left',G.mag,dark,X-.02,.062,1.55,X+.02,.29,1.59)
box('Pusher_blade',G.mag,{.9,.55,.1},X-.281,-.04,.856,X-.051,.04,.902)
box('Pusher_cylinder',G.mag,blue,X-.75,-.06,.853,X-.30,.06,.955); box('Pusher_bracket',G.mag,dark,X-.72,-.05,0,X-.62,.05,.853)
cyl('Pusher_rod',G.mag,steel,{X-.285,0,.879},.02,.03,'x')
-- sensors: rays across the belt
local function ray(n,x,z,span)
    local h=sim.createProximitySensor(sim.proximitysensor_ray,16,1,{32,32,1,1,1,1,0,0},{0,2*span,.01,.01,.01,.01,0,0,0,0,0,0,.008,0,0})
    sim.setObjectAlias(h,n); sim.setObjectPosition(h,{x,-span,z}); sim.setObjectOrientation(h,{-math.pi/2,0,0}); sim.setObjectParent(h,G.sen,true)
end
local function heads(n,x,z,y)
    box(n..'_emitter',G.sen,{.95,.55,.05},x-.015,-y-.04,z-.013,x+.015,-y,z+.02); box(n..'_receiver',G.sen,dark,x-.015,y,z-.013,x+.015,y+.04,z+.02)
end
local PICK=-1.35; local xs1=PICK+.05-.019
ray('S0_infeed_clear',X+.30,.885,.235); heads('S0',X+.30,.885,.237)
ray('S1_part_at_pick',xs1,.885,.235); heads('S1',xs1,.885,.237)
box('S1_beam',G.sen,{1,.15,.1},xs1-.002,-.237,.883,xs1+.002,.237,.887)
ray('S2_blank_in_magazine',X,.879,.10); heads('S2',X+.02,.879,.075)
ray('S3_magazine_low',X,.879+4*.051,.10); heads('S3',X+.02,.879+4*.051,.075)
sim.setObjectSpecialProperty(sim.getObject'/S1_beam',0)
box('Estop_post',G.safe,yel,-6.04,-.94,0,-5.96,-.86,1.0); box('Estop_box',G.safe,yel,-6.08,-.98,1.0,-5.92,-.82,1.14); cyl('Estop_button',G.safe,{.85,.05,.05},{-6,-1.0,1.07},.08,.05,'y')
cyl('Tower_pole',G.ctl,dark,{X,-.32,2.02},.03,.20); cyl('Lamp_green',G.ctl,{.1,1,.2},{X,-.32,2.16},.08,.09); cyl('Lamp_amber',G.ctl,{.3,.2,0},{X,-.32,2.25},.08,.09); cyl('Lamp_red',G.ctl,{.3,.03,.02},{X,-.32,2.34},.08,.09)
-- rays (sensors, light curtains): from point a along direction 'x' or 'y'
local function rayd(n,g,p,len,axis) local h=sim.createProximitySensor(sim.proximitysensor_ray,16,1,{32,32,1,1,1,1,0,0},{0,len,.01,.01,.01,.01,0,0,0,0,0,0,.008,0,0})
    sim.setObjectAlias(h,n); sim.setObjectPosition(h,p); sim.setObjectOrientation(h,axis=='x' and {0,math.pi/2,0} or {-math.pi/2,0,0}); sim.setObjectParent(h,g,true) end
-- robots
local function robot(n,g)
    local c=CFG.robots[n]; local h=sim.loadModel(sim.getStringParam(sim.stringparam_application_path)..'/models/robots/non-mobile/ABB IRB 4600-40-255.ttm')
    local del,js={},{}
    for _,o in ipairs(sim.getObjectsInTree(h)) do local a,t=sim.getObjectAlias(o),sim.getObjectType(o)
        if t==sim.sceneobject_joint and a=='joint' then js[#js+1]=o elseif t==sim.sceneobject_script or a=='auxJoint' or a=='IkTarget' or a=='IkTip' or a=='connection' then del[#del+1]=o end end
    sim.removeObjects(del)
    table.sort(js,function(a,b) local function d(o) local k=0; while o~=-1 do o=sim.getObjectParent(o); k=k+1 end; return k end; return d(a)<d(b) end)
    for i,j in ipairs(js) do sim.setObjectAlias(j,n..'_j'..i); sim.setJointPosition(j,0) end
    for _,o in ipairs(sim.getObjectsInTree(h,sim.sceneobject_shape)) do local a=sim.getObjectAlias(o)
        sim.setObjectInt32Param(o,sim.shapeintparam_static,1); sim.setObjectInt32Param(o,sim.shapeintparam_respondable,0)
        sim.setObjectSpecialProperty(o,a:find'_visible' and COL or 0); if a:find'_visible' then sim.setObjectAlias(o,n..'_'..a) end end
    sim.setObjectAlias(h,n..'_base'); sim.setModelProperty(h,0)
    sim.setObjectMatrix(h,mul(baseMatrix(c),trans(-K.ax,0,0))); sim.setObjectParent(h,g,true)
    local last=js[6]; local link=sim.getObjectChild(last,0)
    dummy(n..'_flange',link~=-1 and link or last,mul(mul(baseMatrix(c),trans(K.a1+K.dx+K.wf,0,K.h+K.l1+K.dz)),F0))
    box(n..'_pedestal',g,dark,c[1]-.33,c[2]-.33,0,c[1]+.33,c[2]+.33,c[4])
end
-- box given in the axes of a tool frame
local function tbox(n,f,c,x0,y0,z0,x1,y1,z1) local h=box(n,nil,c,x0,y0,z0,x1,y1,z1); sim.setObjectMatrix(h,mul(sim.getObjectMatrix(f),sim.getObjectMatrix(h))); sim.setObjectParent(h,f,true); return h end
local function gripper(n,f,L)
    tbox(n..'_body',f,{.15,.32,.62},-.095,-.045,L-.158,.095,.045,L-.105); tbox(n..'_rail',f,alu,-.115,-.03,L-.105,.115,.03,L-.092)
    tbox(n..'_finger1',f,{.9,.55,.1},.076,-.02,L-.09,.090,.02,L+.02); tbox(n..'_finger2',f,{.9,.55,.1},-.090,-.02,L-.09,-.076,.02,L+.02)
end
robot('R1',G.cnc); robot('R2',G.insp); robot('R3',G.asm); robot('R4',G.pal)
local fl=sim.getObject'/R1_flange'
if DOUBLE_GRIPPER then
    tbox('R1_bracket',fl,dark,-.05,-.06,.001,.05,.06,.075)
    for _,s in ipairs{{'R1A',45},{'R1B',-45}} do local f=dummy(s[1]..'_frame',fl,mul(sim.getObjectMatrix(fl),rotx(rad(s[2])))); gripper(s[1],f,.24) end
else tbox('R1_adapter',fl,dark,-.05,-.05,.001,.05,.05,.022); gripper('R1S',dummy('R1S_frame',fl,sim.getObjectMatrix(fl)),.18) end
fl=sim.getObject'/R2_flange'; tbox('R2_adapter',fl,dark,-.05,-.05,.001,.05,.05,.022); gripper('R2S',dummy('R2S_frame',fl,sim.getObjectMatrix(fl)),.18)
fl=sim.getObject'/R3_flange'; tbox('R3_adapter',fl,dark,-.05,-.05,.001,.05,.05,.022); gripper('R3A',dummy('R3A_frame',fl,sim.getObjectMatrix(fl)),.18)
-- R4: tool changer master on the flange, two tools in the stand
fl=sim.getObject'/R4_flange'; tbox('R4_changer_master',fl,steel,-.05,-.05,.001,.05,.05,.0295)
local st=dummy('Tool_stand',G.pal)
for i,d in ipairs(CFG.dock) do local x,y,z=d[1],d[2],CFG.dockZ
    for _,s in ipairs{-1,1} do box('Dock'..i..'_fork',st,yel,x+s*.058,y-.07,z-.045,x+s*.085,y+.24,z-.021) end
    box('Dock'..i..'_back',st,dark,x-.10,y+.24,z-.10,x+.10,y+.28,z-.01); box('Dock'..i..'_post',st,dark,x-.04,y+.28,0,x+.04,y+.36,z) end
local function toolBase(n,i) local f=dummy(n,st,down(CFG.dock[i][1],CFG.dock[i][2],CFG.dockZ,rad(90))); tbox(n..'_plate',f,steel,-.05,-.09,.0005,.05,.09,.020); return f end
local function handles(n,f) tbox(n..'_neck',f,dark,-.03,-.03,.020,.03,.03,.05) end
local t1=toolBase('Tool_gripper',1); handles('Tool_gripper',t1); gripper('R4G',dummy('R4G_frame',t1,sim.getObjectMatrix(t1)),.20)
local t2=toolBase('Tool_vacuum',2); handles('Tool_vacuum',t2); local vf=dummy('R4V_frame',t2,sim.getObjectMatrix(t2))
tbox('Vacuum_neck',vf,dark,-.03,-.03,.05,.03,.03,.10); tbox('Vacuum_frame',vf,alu,-.16,-.16,.10,.16,.16,.125)
for _,a in ipairs{{-.13,-.13},{-.13,.13},{.13,-.13},{.13,.13}} do tbox('Vacuum_cup',vf,blk,a[1]-.02,a[2]-.02,.125,a[1]+.02,a[2]+.02,.1695) end
local mm=mul(sim.getObjectMatrix(fl),trans(0,0,.03)); sim.setObjectMatrix(t1,mm); sim.setObjectParent(t1,fl,true)
-- CNC machines (front opening towards Robot 1)
for n=1,2 do local s=n==1 and 1 or -1; local N='CNC'..n
    local function b(a,c,x0,y0,z0,x1,y1,z1,tr) return box(N..a,G.cnc,c,s*x0,s*y0,z0,s*x1,s*y1,z1,tr) end
    b('_front_left',white,-1.3,1.0,0,-.65,1.04,2.5); b('_front_right',white,.65,1.0,0,1.3,1.04,2.5); b('_front_low',white,-.65,1.0,0,.65,1.04,.80); b('_lintel',blue,-.65,1.0,2.1,.65,1.04,2.5)
    b('_side_left',white,-1.3,1.04,0,-1.26,3.0,2.5,.5); b('_side_right',white,1.26,1.04,0,1.3,3.0,2.5,.5); b('_back',white,-1.26,2.96,0,1.26,3.0,2.5); b('_roof',dark,-1.3,1.0,2.5,1.3,3.0,2.54,.6)
    b('_table',steel,-.5,1.08,0,.5,2.0,.86); b('_vise',dark,-.13,1.26,.86,.13,1.44,.948); b('_column',dark,-.25,2.2,0,.25,2.7,2.4)
    b('_jaw1',steel,.064,1.305,.949,.104,1.395,.985); b('_jaw2',steel,-.104,1.305,.949,-.064,1.395,.985)
    b('_door1',{.55,.75,.9},-1.3,.97,.80,-.65,.996,2.1,.5); b('_door2',{.55,.75,.9},.65,.97,.80,1.3,.996,2.1,.5)
    cyl(N..'_spindle',G.cnc,steel,{0,s*1.75,1.93},.12,.36); cyl(N..'_lamp',G.cnc,{1,.65,0},{s*1.1,s*1.2,2.62},.08,.16); end
-- inspection
local ix=CFG.insp[1]
box('Inspection_table',G.insp,white,ix-.22,-.40,0,ix+.22,.40,.86); box('Inspection_nest',G.insp,steel,ix-.10,-.10,.86,ix+.10,.10,.880)
box('Nest_stop1',G.insp,dark,ix-.03,.0515,.880,ix+.03,.065,.90); box('Nest_stop2',G.insp,dark,ix-.03,-.065,.880,ix+.03,-.0515,.90)
box('Micrometer_emitter',G.insp,yel,ix-.03,.30,.86,ix+.03,.38,.93); box('Micrometer_receiver',G.insp,dark,ix-.03,-.38,.86,ix+.03,-.30,.93)
box('Camera_post',G.insp,dark,ix-.03,.72,0,ix+.03,.78,1.55); box('Camera',G.insp,blue,ix-.05,.62,1.45,ix+.05,.80,1.55)
box('Laser_beam',G.insp,{1,.1,.1},ix-.003,-.30,.903,ix+.003,.30,.909,0,0); box('Camera_view',G.insp,{.4,.8,1},ix-.05,.03,.94,ix+.05,.05,1.6,.6,0)
local cv=sim.getObject'/Camera_view'; sim.setObjectPosition(cv,{ix,.33,1.19}); sim.setObjectOrientation(cv,{-.86,0,0})
for _,n in ipairs{'Laser_beam','Camera_view'} do sim.setObjectInt32Param(sim.getObject('/'..n),sim.objintparam_visibility_layer,0) end
cyl('Inspection_lamp',G.insp,{1,.65,0},{ix,.75,1.63},.08,.16)
-- belts along y: good parts and reject
local function ybelt(n,x,y0,y1,c,gr) local G={insp=gr or G.insp}; box(n..'_belt',G.insp,blk,x-.23,y0,.838,x+.23,y1,.85); box(n..'_frameL',G.insp,c,x-.28,y0-.03,.73,x-.23,y1+.03,.87); box(n..'_frameR',G.insp,c,x+.23,y0-.03,.73,x+.28,y1+.03,.87)
    for i=0,2 do local y=y0+.15+i*(y1-y0-.3)/2; for _,s in ipairs{-1,1} do box(n..'_leg',G.insp,dark,x+s*.24-.03,y-.03,0,x+s*.24+.03,y+.03,.73) end end end
ybelt('Good',2.8,1.05,4.60,{.15,.55,.25},G.asm); ybelt('Mid',2.8,4.67,6.40,{.15,.55,.25},G.weld); ybelt('Final',2.8,6.47,8.70,{.15,.55,.25},G.pal)
-- station 4: assembly stop with side clamps, cover magazine with lift
local function stop(n,g,p) local y=p[2]+.031; rayd(n,g,{2.8-.235,y,.885},.47,'x'); box(n..'_emitter',g,{.95,.55,.05},2.8-.277,y-.015,.872,2.8-.237,y+.015,.905); box(n..'_receiver',g,dark,2.8+.237,y-.015,.872,2.8+.277,y+.015,.905) end
stop('S4_part_at_assembly',G.asm,CFG.asm); stop('S5_part_at_weld',G.weld,CFG.weld)
for i,sg in ipairs{1,-1} do box('Asm_clamp'..i,G.asm,steel,2.8+sg*.075,CFG.asm[2]-.03,.853,2.8+sg*.135,CFG.asm[2]+.03,.880); box('Asm_clamp_body'..i,G.asm,blue,2.8+sg*.17,CFG.asm[2]-.04,.852,2.8+sg*.225,CFG.asm[2]+.04,.878) end
do local c=CFG.cover; box('Cover_table',G.asm,dark,c[1]-.22,c[2]-.22,0,c[1]+.22,c[2]+.22,.64); local w={.55,.75,.90}
   box('Cover_guide1',G.asm,w,c[1]-.062,c[2]-.062,.64,c[1]-.054,c[2]+.062,.875,.6); box('Cover_guide2',G.asm,w,c[1]+.054,c[2]-.062,.64,c[1]+.062,c[2]+.062,.875,.6)
   box('Cover_guide3',G.asm,w,c[1]-.054,c[2]-.062,.64,c[1]+.054,c[2]-.054,.875,.6); box('Cover_guide4',G.asm,w,c[1]-.054,c[2]+.054,.64,c[1]+.054,c[2]+.062,.875,.6) end
-- station 5: closed laser welding cell over the belt, shutters at both openings
do local y=CFG.weld[2]; local x0,x1,y0,y1=2.8-.50,2.8+.50,y-.36,y+.36
   box('Weld_wall1',G.weld,white,x0-.03,y0,0,x0,y1,1.95); box('Weld_wall2',G.weld,white,x1,y0,0,x1+.03,y1,1.95); box('Weld_roof',G.weld,blue,x0-.03,y0,1.95,x1+.03,y1,1.99)
   for i,q in ipairs{{y0,y0+.02},{y1-.02,y1}} do box('Weld_front'..i,G.weld,{.55,.75,.9},x0,q[1],1.20,x1,q[2],1.95,.5) end
   box('Weld_door1',G.weld,{.95,.55,.05},2.8-.22,y0-.02,1.21,2.8+.22,y0-.004,1.53); box('Weld_door2',G.weld,{.95,.55,.05},2.8-.22,y1+.004,1.21,2.8+.22,y1+.02,1.53)
   box('Weld_rail',G.weld,alu,x0,y-.03,1.50,x1,y+.03,1.56); box('Weld_head',G.weld,dark,2.8-.04,y-.04,1.16,2.8+.04,y+.04,1.48)
   box('Weld_beam',G.weld,{1,.35,.1},2.8-.003,y-.003,.912,2.8+.003,y+.003,1.16,0,0); sim.setObjectInt32Param(sim.getObject'/Weld_beam',sim.objintparam_visibility_layer,0)
   cyl('Weld_lamp',G.weld,{1,.65,0},{2.8+.40,y,2.07},.08,.16) end; ybelt('Reject',2.8,-3.15,-1.05,{.75,.12,.10})
local ys=CFG.goodPick[2]+.031; rayd('S6_part_at_palletizer',G.pal,{2.8-.235,ys,.885},.47,'x')
box('S6_emitter',G.pal,{.95,.55,.05},2.8-.277,ys-.015,.872,2.8-.237,ys+.015,.905); box('S6_receiver',G.pal,dark,2.8+.237,ys-.015,.872,2.8+.277,ys+.015,.905)
for _,q in ipairs{{2.4,-3.95,3.2,-3.92},{2.4,-3.38,3.2,-3.35},{2.4,-3.95,2.43,-3.35},{3.17,-3.95,3.2,-3.35}} do box('Reject_bin',G.insp,{.8,.1,.08},q[1],q[2],0,q[3],q[4],.6) end
-- palletizing: roller conveyor, pallets, layer sheets
local px=CFG.pallet[1]
box('Pallet_conveyor_L',G.pal,alu,px-.50,4.0,.40,px-.44,13.3,.498); box('Pallet_conveyor_R',G.pal,alu,px+.44,4.0,.40,px+.50,13.3,.498)
for i=0,30 do cyl('Roller',G.pal,steel,{px,4.1+i*.30,.462},.07,.88,'x') end
for i=0,4 do for _,s in ipairs{-1,1} do box('Pallet_conveyor_leg',G.pal,dark,px+s*.47-.03,4.1+i*2.25,0,px+s*.47+.03,4.16+i*2.25,.40) end end
do local w={.72,.55,.33}; local L={}; for i=0,4 do L[#L+1]=box('p',nil,w,px-.40+i*.17,-.5,.622,px-.28+i*.17,.5,.644) end
   for i=0,2 do L[#L+1]=box('p',nil,w,px-.40,-.5+i*.45,.600,px+.40,-.40+i*.45,.622); L[#L+1]=box('p',nil,w,px-.40+i*.35,-.5,.499,px-.30+i*.35,.5,.600) end
   local h=sim.groupShapes(L,true); fin(h,'Pallet_template',G.pal,w); sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,0); sim.setObjectSpecialProperty(h,0) end
local s=CFG.sheet; box('Sheet_table',G.pal,dark,s[1]-.30,s[2]-.22,0,s[1]+.30,s[2]+.22,.70); box('Sheet_stack',G.pal,{.80,.66,.45},s[1]-.33,s[2]-.23,.70,s[1]+.33,s[2]+.23,.749)
local h=box('Sheet_template',G.pal,{.85,.70,.48},s[1]-.33,s[2]-.23,s[3]-.0015,s[1]+.33,s[2]+.23,s[3]+.0015); sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,0); sim.setObjectSpecialProperty(h,0)
-- safety fence
local function fence(x0,y0,x1,y1) local d=math.sqrt((x1-x0)^2+(y1-y0)^2); local n=math.max(1,math.ceil(d/1.5))
    for i=0,n do local x,y=x0+(x1-x0)*i/n,y0+(y1-y0)*i/n; box('Fence_post',G.safe,yel,x-.03,y-.03,0,x+.03,y+.03,2.2) end
    if x0==x1 then box('Fence_panel',G.safe,{.15,.15,.17},x0-.004,math.min(y0,y1),.15,x0+.004,math.max(y0,y1),2.15,.7) else box('Fence_panel',G.safe,{.15,.15,.17},math.min(x0,x1),y0-.004,.15,math.max(x0,x1),y0+.004,2.15,.7) end end
for _,f in ipairs{{-2.7,-2.3,-2.7,-.45},{-2.7,.45,-2.7,2.3},{-2.7,2.3,-1.36,2.3},{-2.7,-2.3,-1.36,-2.3},{1.36,-2.3,2.35,-2.3},{3.25,-2.3,4.7,-2.3},{4.7,-2.3,4.7,5.7},{4.7,5.7,5.25,5.7},{6.45,5.7,7.3,5.7},{7.3,5.7,7.3,11.1},{6.45,11.1,7.3,11.1},{1.9,11.1,5.25,11.1},{1.9,7.0,1.9,11.1},{-.2,7.0,1.9,7.0},{-.2,3.1,-.2,7.0},{-.2,3.1,1.9,3.1},{1.9,2.3,1.9,3.1},{1.36,2.3,1.9,2.3}} do fence(table.unpack(f)) end
box('Curtain_header',G.safe,yel,-2.73,-.48,1.30,-2.67,.48,1.36); box('Curtain_in_R',G.safe,blk,-2.75,-.42,.90,-2.65,-.395,1.28); box('Curtain_in_L',G.safe,blk,-2.75,.395,.90,-2.65,.42,1.28)
for i,z in ipairs{.96,1.10,1.24} do rayd('LC_in'..i,G.safe,{-2.70,-.39,z},.78,'y') end
for _,c in ipairs{{'LC_pin',5.7},{'LC_pout',11.1}} do box(c[1]..'_R',G.safe,blk,5.25+.04,c[2]-.05,.5,5.25+.08,c[2]+.05,1.7); box(c[1]..'_L',G.safe,blk,6.37,c[2]-.05,.5,6.41,c[2]+.05,1.7)
    for i,z in ipairs{.60,1.0,1.4} do rayd(c[1]..i,G.safe,{5.34,c[2],z},1.02,'x') end end
local ta=box('Test_arm',G.safe,{.86,.66,.52},-4.28,.16,1.06,-3.52,.24,1.14,0,DET); sim.setObjectInt32Param(ta,sim.objintparam_visibility_layer,0)
for i,e in ipairs{{1.9+1.6,-2.62},{7.62,6.5},{-.55,5.0}} do box('Estop_post',G.safe,yel,e[1]-.04,e[2]-.04,0,e[1]+.04,e[2]+.04,1.0); box('Estop_box',G.safe,yel,e[1]-.08,e[2]-.08,1.0,e[1]+.08,e[2]+.08,1.14); cyl('Estop_button',G.safe,{.85,.05,.05},{e[1],e[2]-.10,1.07},.08,.05,'y') end
-- control cabinet and operator
box('Control_cabinet',G.ctl,white,-5.2,2.2,0,-3.4,2.7,2.0); box('Cabinet_screen',G.ctl,{.05,.2,.4},-4.6,2.19,1.2,-4.0,2.2,1.6)
local bill=sim.loadModel(sim.getStringParam(sim.stringparam_application_path)..'/models/people/Standing Bill.ttm'); local del={}
for _,o in ipairs(sim.getObjectsInTree(bill)) do if sim.getObjectType(o)==sim.sceneobject_script then del[#del+1]=o else sim.setObjectSpecialProperty(o,0); if sim.getObjectType(o)==sim.sceneobject_shape then sim.setObjectInt32Param(o,sim.shapeintparam_static,1) end end end
for _,o in ipairs(del) do sim.setObjectStringParam(o,sim.scriptstringparam_text,'') end; sim.setObjectPosition(bill,{-4.3,1.3,sim.getObjectPosition(bill)[3]}); sim.setObjectAlias(bill,'Operator'); sim.setObjectParent(bill,G.ctl,true)
-- blank template
local t=box('Blank_template',G.ctl,{.55,.40,.28},-.05,-.05,-.025,.05,.05,.025,0,0); sim.setObjectPosition(t,{-6.65,0,-1}); sim.setObjectInt32Param(t,sim.objintparam_visibility_layer,0)
local t2c=box('Cover_template',G.ctl,{.80,.81,.84},-.05,-.05,-CFG.coverH/2,.05,.05,CFG.coverH/2,0,0); sim.setObjectPosition(t2c,{1.3,5.6,-1}); sim.setObjectInt32Param(t2c,sim.objintparam_visibility_layer,0)
-- merge objects that never move, so the collision monitor has less to go through
local gr={}; for _,o in ipairs(sim.getObjectsInTree(root,sim.sceneobject_shape)) do local a=sim.getObjectAlias(o); for _,k in ipairs{'Fence_post','Fence_panel','Roller','Pallet_conveyor_leg','Reject_bin','Good_leg','Mid_leg','Final_leg','Reject_leg','Estop_post','Estop_box'} do if a==k then gr[k]=gr[k] or {}; table.insert(gr[k],o) end end end
for k,l in pairs(gr) do local p=sim.getObjectParent(l[1]); local h=sim.groupShapes(l,true); sim.setObjectAlias(h,k); sim.setObjectParent(h,p,true); sim.setObjectSpecialProperty(h,COL); sim.setObjectInt32Param(h,sim.shapeintparam_static,1); sim.setObjectInt32Param(h,sim.shapeintparam_respondable,0) end
-- scripts
local pre='DOUBLE_GRIPPER='..tostring(DOUBLE_GRIPPER)..'   -- false = before, true = after the improvement\n'
for _,q in ipairs{{'Feeder_controller',rd'feeder_controller.lua'},{'Line_controller',pre..rd'config.lua'..rd'kin.lua'..rd'tools.lua'..rd'line_controller.lua'}} do local h=sim.createScript(sim.scripttype_simulation,q[2],0,'lua'); sim.setObjectAlias(h,q[1]); sim.setObjectParent(h,G.ctl,true) end
sim.setFloatParam(sim.floatparam_simulation_time_step,.01)
local function aim(h,e,t)
    local z={t[1]-e[1],t[2]-e[2],t[3]-e[3]}; local l=math.sqrt(z[1]^2+z[2]^2+z[3]^2); for i=1,3 do z[i]=z[i]/l end
    local x={-z[2],z[1],0}; l=math.sqrt(x[1]^2+x[2]^2); x={x[1]/l,x[2]/l,0}
    local y={z[2]*x[3]-z[3]*x[2],z[3]*x[1]-z[1]*x[3],z[1]*x[2]-z[2]*x[1]}
    sim.setObjectMatrix(h,{x[1],y[1],z[1],e[1],x[2],y[2],z[2],e[2],x[3],y[3],z[3],e[3]})
end
local cam=sim.getObject('/DefaultCamera',{noError=true}); if cam and cam~=-1 then aim(cam,{-5.5,-9.5,10.5},{1.2,2.6,.3}) end
sim.saveScene(OUTFILE)
