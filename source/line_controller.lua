-- LINE CONTROLLER (soft PLC): Robots 1-4, CNC 1-2, inspection, assembly, laser welding, belts, palletizing, safety
function sig(n) return sim.getIntProperty(sim.handle_scene,'signal.'..n,{noError=true}) or 0 end
function set(n,v) sim.setIntProperty(sim.handle_scene,'signal.'..n,v) end
function obj(n) return sim.getObject('/'..n) end
function smooth(u) u=math.max(0,math.min(1,u)); return u*u*(3-2*u) end
function paint(h,c) sim.setShapeColor(h,nil,sim.colorcomponent_ambient_diffuse,c) end
function show(h,on) sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,on and 1 or 0) end
function event(name,id,x) if LOG then LOG:write(string.format('%.2f,%s,%s,%s\n',sim.getSimulationTime(),name,tostring(id or ''),tostring(x or ''))) end end

---------------------------------------------------------------- tasks
-- CoppeliaSim can interrupt a long calculation inside a coroutine. Only yields marked PAUSE let time pass;
-- anything else is resumed at once, so planning a move never costs simulated time.
PAUSE='pause'
function resume(co) local ok,e; repeat ok,e=coroutine.resume(co) until not ok or e==PAUSE or coroutine.status(co)=='dead'; return ok,e end
function sleep(t) local e=clk+t; while clk<e-1e-9 do coroutine.yield(PAUSE) end end
function anim(t,f) local a=clk; while clk-a<t-1e-9 do f(smooth((clk-a)/t)); coroutine.yield(PAUSE) end; f(1) end
function unit(n) U[n]={state='busy',busy=0,starved=0,blocked=0}; return U[n] end
function waitfor(u,f,why) while not f() do u.state=why; coroutine.yield(PAUSE) end; u.state='busy' end

---------------------------------------------------------------- robots
function newRobot(n,az,rad0,z0,home,tool)
    local r={n=n,c=CFG.robots[n],J={},az=az,rv=rad0,zv=z0,pre={},clear={},hold={},u=unit(n),ov=1}
    r.binv=inv(baseMatrix(r.c)); for i=1,6 do r.J[i]=obj(n..'_j'..i) end
    r.flange=obj(n..'_flange'); r.tool=tool; r.m=polar(r.c,home[1],az,home[2])
    r.q=assert(ik(r,r.m,TOOL[tool],{0,0,0,0,rad(80),0}))
    for i=1,6 do sim.setJointPosition(r.J[i],r.q[i]) end
    return r
end
function move(r,segs)
    local all=r.pre; r.pre={}
    for _,s in ipairs(segs or {}) do all[#all+1]=s end
    if #all==0 then return end
    local t0=clk; local t,q,m,ends=plan(r,r.q,r.m,all,dt); if clk~=t0 then error('planning was interrupted') end; if not t then error(r.n..' '..q) end
    r.segs=all; r.ends=ends; r.sg=0; r.u.state='busy'; r.tr=t; r.k=0; r.m=m; r.tool=all[#all].tname or r.tool
    while r.tr do coroutine.yield(PAUSE) end
end
function robotWait(r,f,why) if not f() then move(r) end; waitfor(r.u,f,why) end
function J(m,t,z,n) return {kind='J',m=m,tool=TOOL[t],tname=t,z=z,name=n} end
function L(m,t,z,v,n) return {kind='L',m=m,tool=TOOL[t],tname=t,z=z,v=v,name=n} end
-- via points on a small circle around the robot, so the arm never swings through a machine
function vias(r,az,t)
    local s=r.pre; local d=az-r.az; local n=math.floor(math.abs(d)/45+.01)
    for i=1,n do local a=r.az+(d>0 and 45 or -45)*i; if math.abs(a-az)>1 then s[#s+1]=J(polar(r.c,r.rv,a,r.zv),t,CFG.zoneBig,'via '..a) end end
    r.az=az; return s
end
function goAbove(r,az,m,t,up) vias(r,az,t); r.above=shift(m,0,0,up or .22); r.pre[#r.pre+1]=J(r.above,t,CFG.zone,'above') end
function goFront(r,az,m,t) vias(r,az,t); local a=rad(az); r.front=shift(m,-.62*math.cos(a),-.62*math.sin(a),.30)
    r.above=shift(m,0,0,.25); r.pre[#r.pre+1]=J(r.front,t,CFG.zone,'front') end
function down1(r,m,t) r.pre[#r.pre+1]=L(m,t,0,CFG.vslow,'down') end
function up(r,t) r.pre[#r.pre+1]=L(r.above,t,CFG.zone,CFG.vlin,'up') end
function out(r,t) r.pre[#r.pre+1]=L(r.front,t,CFG.zone,CFG.vlin,'out') end
function fingers(g,a,b,t) anim(t,function(u) local x=a+(b-a)*u; sim.setObjectPosition(g.fa,{x+.007,0,g.z},g.frame); sim.setObjectPosition(g.fb,{-x-.007,0,g.z},g.frame) end) end
function grip(r,g,h) fingers(G[g],.076,.0505,CFG.grip_t); sim.setObjectParent(h,G[g].frame,true); r.hold[g]=h end
function release(r,g,parent) local h=r.hold[g]; sim.setObjectParent(h,parent or parts,true); r.hold[g]=nil; fingers(G[g],.0505,.076,CFG.open_t); return h end
function when(r,test,act) r.clear[#r.clear+1]={test,act} end
function fpos(r) return sim.getObjectPosition(r.flange) end
function az(a) return rad(a) end

-- text of the running move, shown on the panel: type, target, programmed speed limit, zone, tool
function show_instr(r)
    local s
    if fault~='' then s='STOPPED: '..fault
    elseif r.tr then
        local i=1; while i<#r.ends and r.k>r.ends[i] do i=i+1 end; local g=r.segs[i]
        s=string.format('Move%s %s  %s  z=%.0f mm  tool %s',g.kind,g.name or '-',g.kind=='J' and string.format('v=%d deg/s',CFG.vj[1]) or string.format('v=%.0f mm/s',(g.v or CFG.vlin)*1000),(g.z or 0)*1000,g.tname)
    elseif r.u.state=='starved' then s='WaitDI part ready' elseif r.u.state=='blocked' then s='WaitDI next place free' else s='SetDO gripper / tool' end
    if s~=r.instr then r.instr=s; sim.setStringProperty(sim.handle_scene,'signal.'..r.n..'_instr',s) end
end
---------------------------------------------------------------- parts
function part(h)
    if not P[h] then
        local id=tonumber(sim.getObjectAlias(h):match'(%d+)')
        -- quality depends only on the part number, so every run sees the same parts
        local function rnd(k) local x=math.sin(id*12.9898+k*78.233)*43758.5453; return x-math.floor(x) end
        local d=CFG.nominal+.012*math.sqrt(-2*math.log(rnd(1)+1e-9))*math.cos(2*math.pi*rnd(2))
        if rnd(3)<CFG.defect then d=d+(rnd(4)<.5 and -1 or 1)*(.09+.06*rnd(5)) end
        P[h]={id=id,d=d}
    end
    return P[h]
end

---------------------------------------------------------------- CNC machines
function cncTask(n)
    local c=C[n]; local s=n==1 and 1 or -1; local T=CFG.cnc[n]
    local function door(o) sim.setObjectPosition(c.dl,{-s*(.325+.65*o),s*.983,1.45}); sim.setObjectPosition(c.dr,{s*(.325+.65*o),s*.983,1.45}) end
    local home,work={0,s*1.75,1.93},{0,s*1.35,1.182}
    local function sp(a,b,u) sim.setObjectPosition(c.sp,{a[1]+(b[1]-a[1])*u,a[2]+(b[2]-a[2])*u,a[3]+(b[3]-a[3])*u}) end
    door(1); sp(home,home,0); paint(c.lamp,{1,.65,0})
    while true do
        waitfor(c.u,function() return c.state=='loaded' end,'starved')
        c.state='machining'; paint(c.lamp,{.1,1,.2}); event('CNC'..n..'_start',P[c.part].id)
        anim(CFG.door,function(u) door(1-u) end)
        anim(.15*T,function(u) sp(home,work,u) end)
        local q={{0,0},{-.035,-.035},{.035,-.035},{.035,.035},{-.035,.035},{0,0}}
        for i=2,6 do local a,b=q[i-1],q[i]; anim(.7*T/5,function(u) sp({a[1],work[2]+a[2],work[3]},{b[1],work[2]+b[2],work[3]},u) end) end
        paint(c.part,n==1 and {.60,.62,.65} or {.85,.87,.92})
        anim(.15*T,function(u) sp(work,home,u) end)
        anim(CFG.door,door); paint(c.lamp,{1,.65,0}); c.state='done'; event('CNC'..n..'_done',P[c.part].id)
        waitfor(c.u,function() return c.state~='done' end,'blocked')
    end
end
function jaws(c,close) anim(CFG.vise_t,function(u) local x=close and .064-.0135*u or .0505+.0135*u; for i,h in ipairs(c.jaw) do local s=i==1 and 1 or -1; sim.setObjectPosition(h,{s*(x+.02),c.y,.967}) end end) end
function loadIn(r,n,g,t)    -- robot already holds the part above the vise
    local c=C[n]; down1(r,c.m,t); move(r); jaws(c,true); c.part=release(r,g); up(r,t); out(r,t)
    when(r,function() return math.abs(fpos(r)[2])<.80 end,function() c.state='loaded' end)
end
function takeOut(r,n,g,t) local c=C[n]; r.pre[#r.pre+1]=L(r.above,t,CFG.zone,nil,'in'); down1(r,c.m,t); move(r); grip(r,g,c.part); c.part=nil; jaws(c,false); up(r,t) end
function free(r,n) local c=C[n]; when(r,function() return math.abs(fpos(r)[2])<.80 end,function() c.state='empty' end) end

---------------------------------------------------------------- Robot 1
function pickRaw(r,g,t)
    goAbove(r,180,down(CFG.conv[1],CFG.conv[2],CFG.conv[3],math.pi),t); move(r)
    robotWait(r,function() return sig'FEED_part_ready'==1 end,'starved')
    local h=sig'FEED_part_handle'; set('R1_in_zone',1)
    down1(r,down(CFG.conv[1],CFG.conv[2],CFG.conv[3],math.pi),t); move(r); grip(r,g,h); event('PICK_RAW',part(h).id)
    set('R1_part_taken',1); up(r,t)
    when(r,function() return fpos(r)[3]>1.18 end,function() set('R1_in_zone',0) end)
end
function toInspection(r,g,t)
    robotWait(r,function() return Q.state=='empty' and Q.lock==nil end,'blocked'); Q.lock=r.n
    local m=down(CFG.insp[1],CFG.insp[2],CFG.insp[3],0); goAbove(r,0,m,t); down1(r,m,t); move(r)
    Q.part=release(r,g); up(r,t)
    when(r,function() return CFG.insp[1]-fpos(r)[1]>.45 or math.abs(fpos(r)[2])>.45 end,function() Q.lock=nil; Q.state='loaded' end)
end
function robot1single()
    local r=R.R1; local g,t='R1S','single'
    while true do
        robotWait(r,function() return C[1].state=='empty' end,'blocked')
        pickRaw(r,g,t); goFront(r,90,C[1].m,t); r.pre[#r.pre+1]=L(r.above,t,CFG.zone,nil,'in'); loadIn(r,1,g,t)
        if C[2].part then
            goFront(r,-90,C[2].m,t); robotWait(r,function() return C[2].state=='done' end,'starved')
            takeOut(r,2,g,t); out(r,t); free(r,2); toInspection(r,g,t)
        end
        goFront(r,90,C[1].m,t); robotWait(r,function() return C[1].state=='done' end,'starved')
        takeOut(r,1,g,t); out(r,t); free(r,1)
        goFront(r,-90,C[2].m,t); r.pre[#r.pre+1]=L(r.above,t,CFG.zone,nil,'in'); loadIn(r,2,g,t)
    end
end
function robot1double()     -- exchange finished and new part in one visit
    local r=R.R1; local h=r.hold
    while true do
        pickRaw(r,'R1A','A')
        for n=1,2 do
            local new,old= n==1 and 'A' or 'B', n==1 and 'B' or 'A'
            if h['R1'..new] then
                local c=C[n]; local a=n==1 and 90 or -90
                goFront(r,a,c.m,c.part and old or new)
                robotWait(r,function() return c.state=='done' or c.state=='empty' end,'starved')
                if c.part then takeOut(r,n,'R1'..old,old); r.pre[#r.pre+1]=J(r.above,new,0,'swap')
                else r.pre[#r.pre+1]=L(r.above,new,CFG.zone,nil,'in') end
                loadIn(r,n,'R1'..new,new)
            end
        end
        if h.R1A then toInspection(r,'R1A','A') end
    end
end

---------------------------------------------------------------- inspection
function inspectionTask()
    while true do
        waitfor(Q.u,function() return Q.state=='loaded' end,'starved')
        Q.state='inspecting'; show(Q.beam,true); show(Q.cone,true); paint(Q.lamp,{1,.65,0}); sleep(CFG.insp_t)
        local p=P[Q.part]; p.pass=math.abs(p.d-CFG.nominal)<=CFG.tol
        show(Q.beam,false); show(Q.cone,false); paint(Q.lamp,p.pass and {.1,1,.2} or {1,.1,.05}); paint(Q.part,p.pass and {.55,.85,.60} or {.90,.25,.20})
        N[p.pass and 'pass' or 'fail']=N[p.pass and 'pass' or 'fail']+1
        event(p.pass and 'PASS' or 'FAIL',p.id,string.format('%.3f',p.d)); Q.state='done'
        waitfor(Q.u,function() return Q.state~='done' end,'blocked')
    end
end

---------------------------------------------------------------- Robot 2: sorting
function robot2()
    local r=R.R2; local t='single'; local mi=down(CFG.insp[1],CFG.insp[2],CFG.insp[3],math.pi)
    while true do
        vias(r,135,t); r.pre[#r.pre+1]=J(polar(r.c,.9,135,1.3),t,CFG.zone,'home')
        robotWait(r,function() return Q.state=='done' and Q.lock==nil end,'starved'); Q.lock='R2'
        goAbove(r,180,mi,t); down1(r,mi,t); move(r); grip(r,'R2S',Q.part); local h=Q.part; Q.part=nil; up(r,t)
        when(r,function() return fpos(r)[1]-CFG.insp[1]>.45 or math.abs(fpos(r)[2])>.45 end,function() Q.lock=nil; Q.state='empty' end)
        local ok=P[h].pass; local b=ok and B.good or B.rej; local p=ok and CFG.good or CFG.rej; local a=ok and 90 or 270
        local m=down(p[1],p[2],p[3],rad(a)); goAbove(r,a,m,t)
        robotWait(r,function() return beltFree(b) end,'blocked'); b.hold=true; robotWait(r,function() return b.v==0 end,'blocked')
        down1(r,m,t); move(r); release(r,'R2S'); b.items[#b.items+1]={h=h,s=0}; up(r,t); event(ok and 'SORT_GOOD' or 'SORT_REJECT',P[h].id)
        when(r,function() return fpos(r)[3]>1.18 end,function() b.hold=false end)
    end
end

---------------------------------------------------------------- belts
-- a belt stops when its sensor sees a part. The part leaves when the station there is done and the next belt has room.
function beltFree(b) for _,i in ipairs(b.items) do if i.s<CFG.dropFree then return false end end; return true end
function front(b) local k; for j,i in ipairs(b.items) do if not k or i.s>b.items[k].s then k=j end end; return k,b.items[k] end
function atStop(b) return b.on and b.v==0 and not b.done and not b.release end
function belt(b)
    b.on=b.sensor and sim.checkProximitySensor(b.sensor,sim.handle_all)>0
    if b.done and not b.release and beltFree(b.next) then b.release=true end
    local run=fault=='' and (not b.on or b.release) and not b.hold and #b.items>0
    b.v=run and math.min(CFG.belt,b.v+CFG.beltA*dt) or math.max(0,b.v-CFG.beltA*dt)
    if b.v>0 then for _,i in ipairs(b.items) do i.s=i.s+b.v*dt; sim.setObjectPosition(i.h,{b.p[1],b.p[2]+b.dir*i.s,b.p[3]}) end end
    if b.release then local k,i=front(b); local y=b.p[2]+i.s
        if y>=b.next.p[2] then table.remove(b.items,k); b.next.items[#b.next.items+1]={h=i.h,s=y-b.next.p[2]}; b.release=false; b.done=false end end
end
function rejectTask()
    local bin={}; local n=0
    while true do
        local i=B.rej.items[1]
        if i and CFG.rej[2]-i.s<CFG.rejEnd then
            table.remove(B.rej.items,1); local k=n%12; n=n+1
            if bin[k] then sim.removeObjects({bin[k]}) end; bin[k]=i.h
            local a=sim.getObjectPosition(i.h); local e={2.8+(k%3-1)*.2,-3.65+(k//3%2)*.2-.1,.1+(k//6)*.06}
            anim(.6,function(u) sim.setObjectPosition(i.h,{a[1]+(e[1]-a[1])*u,a[2]+(e[2]-a[2])*math.min(1,u*1.6),a[3]+(e[3]-a[3])*u*u}) end)
        end
        coroutine.yield(PAUSE)
    end
end

---------------------------------------------------------------- station 4: Robot 3 puts a cover on the part
function coverPose(i) return {CFG.cover[1],CFG.cover[2],CFG.cover[3]-(i-1)*CFG.coverPitch} end
function fillCovers()
    while #COV.s<CFG.coverCap do local h=sim.copyPasteObjects({coverT},0)[1]; COV.n=COV.n+1; sim.setObjectAlias(h,string.format('Cover_%03d',COV.n)); show(h,true)
        sim.setObjectSpecialProperty(h,sim.objectspecialproperty_collidable); sim.setObjectParent(h,parts,true); COV.s[#COV.s+1]=h; sim.setObjectPosition(h,coverPose(#COV.s)) end
end
function coverTask()      -- magazine lift: brings the next cover up after each pick
    while true do
        while not COV.taken do coroutine.yield(PAUSE) end
        COV.ready=false; table.remove(COV.s,1); COV.taken=false; local s={table.unpack(COV.s)}; sleep(.6)
        anim(.4,function(u) for i,h in ipairs(s) do local p=coverPose(i+1-u); sim.setObjectPosition(h,p) end end); COV.ready=#COV.s>0
    end
end
function clamps(close) anim(CFG.clamp_t,function(u) local x=close and .105-.0245*u or .0805+.0245*u; for i,h in ipairs(CL) do sim.setObjectPosition(h,{CFG.asm[1]+(i==1 and x or -x),CFG.asm[2],.8665}) end end) end
function robot3()
    local r=R.R3; local t='single'; local b=B.good; local mc=down(CFG.cover[1],CFG.cover[2],CFG.cover[3],rad(90)); local ma=down(CFG.asm[1],CFG.asm[2],CFG.asm[3]+.025+CFG.coverH/2+.0003,0)
    while true do
        goAbove(r,90,mc,t); robotWait(r,function() return COV.ready end,'starved')
        down1(r,mc,t); move(r); local c=COV.s[1]; grip(r,'R3A',c); COV.taken=true; up(r,t)
        goAbove(r,0,ma,t); robotWait(r,function() return atStop(b) end,'starved')
        local _,i=front(b); clamps(true); down1(r,ma,t); move(r); release(r,'R3A',i.h); P[i.h].cover=c
        local p,q=sim.getObjectPosition(c),sim.getObjectPosition(i.h); event('ASSEMBLED',P[i.h].id,string.format('%.3f',1000*math.sqrt((p[1]-q[1])^2+(p[2]-q[2])^2)))
        clamps(false); up(r,t); when(r,function() return fpos(r)[3]>1.20 end,function() b.done=true end)
    end
end

---------------------------------------------------------------- station 5: laser welding of the cover
function weldTask()
    local b=B.mid; local x,y=CFG.weld[1],CFG.weld[2]
    local function doors(u) for i,h in ipairs(W.door) do local p=sim.getObjectPosition(h); sim.setObjectPosition(h,{p[1],p[2],1.37-.337*u}) end end
    while true do
        waitfor(W.u,function() return atStop(b) end,'starved'); local _,i=front(b); local c=P[i.h].cover
        paint(W.lamp,{1,.1,.05}); anim(CFG.weldDoor,doors); W.on=true; show(W.beam,true)
        local q={{-.045,-.045},{.045,-.045},{.045,.045},{-.045,.045},{-.045,-.045}}
        for k=1,4 do local a,e=q[k],q[k+1]; anim(CFG.weldSide,function(u) local px,py=x+a[1]+(e[1]-a[1])*u,y+a[2]+(e[2]-a[2])*u; sim.setObjectPosition(W.head,{px,py,1.32}); sim.setObjectPosition(W.beam,{px,py,1.036}) end) end
        W.on=false; show(W.beam,false); paint(c,{.45,.60,.78}); anim(CFG.weldDoor,function(u) doors(1-u) end); paint(W.lamp,{1,.65,0})
        event('WELDED',P[i.h].id); b.done=true; waitfor(W.u,function() return not b.done end,'blocked')
    end
end

---------------------------------------------------------------- Robot 4: palletizing with tool changer
function dockPose(i) return down(CFG.dock[i][1],CFG.dock[i][2],CFG.dockZ,rad(90)) end
function toolIs(r,t) r.m=mul(mul(r.m,inv(TOOL[r.tool])),TOOL[t]); r.tool=t end
function putTool(r,i,t)
    local d=dockPose(i); local real=mul(mul(d,inv(TOOL.none)),TOOL[t])
    vias(r,90,t); for _,s in ipairs{J(shift(real,0,-.40,.012),t,CFG.zone,'dock pre'),L(shift(real,0,0,.012),t,0,nil,'dock in'),L(real,t,0,.1,'dock down')} do r.pre[#r.pre+1]=s end
    move(r); sleep(CFG.lock_t); sim.setObjectParent(TL[i],stand,true); toolIs(r,'none')
    r.pre[#r.pre+1]=L(shift(d,0,0,.15),'none',0,nil,'undock up')
end
function getTool(r,i,t)
    local d=dockPose(i); for _,s in ipairs{J(shift(d,0,0,.15),'none',0,'dock over'),L(d,'none',0,.15,'couple')} do r.pre[#r.pre+1]=s end
    move(r); sleep(CFG.lock_t); sim.setObjectParent(TL[i],r.flange,true); toolIs(r,t); event('TOOL',t)
    r.pre[#r.pre+1]=L(shift(r.m,0,0,.012),t,0,.1,'lift tool'); r.pre[#r.pre+1]=L(shift(r.m,0,-.40,.012),t,CFG.zone,nil,'dock out')
end
function robot4()
    local r=R.R4; local t='grip3'; local mp=down(CFG.goodPick[1],CFG.goodPick[2],CFG.goodPick[3],rad(-180)); local b=B.fin
    local layer,k=0,0
    while true do
        goAbove(r,-180,mp,t)
        robotWait(r,function() return b.on and b.v==0 and not b.hold end,'starved'); b.hold=true
        table.sort(b.items,function(x,y) return x.s>y.s end); local h=b.items[1].h
        down1(r,mp,t); move(r); grip(r,'R4G',h); table.remove(b.items,1); up(r,t)
        when(r,function() return fpos(r)[3]>1.22 end,function() b.hold=false end)
        local s=CFG.slots[k+1]; local m=down(CFG.pallet[1]+s[1],CFG.pallet[2]+s[2],CFG.palletTop+.026+layer*CFG.pitch,0)
        goAbove(r,0,m,t,.25); robotWait(r,function() return PAL.ready end,'blocked')
        down1(r,m,t); move(r); release(r,'R4G',PAL.cur); N.pallet=N.pallet+1; event('PALLETIZED',P[h].id,string.format('L%d-%d',layer+1,k+1)); up(r,t)
        k=k+1
        if k==#CFG.slots then
            k=0; layer=layer+1
            if layer<CFG.layers then
                putTool(r,1,'grip3'); getTool(r,2,'vac')
                local sh=sim.copyPasteObjects({sheetT},0)[1]; show(sh,true); sim.setObjectSpecialProperty(sh,sim.objectspecialproperty_collidable); sim.setObjectPosition(sh,CFG.sheet)
                local ms=down(CFG.sheet[1],CFG.sheet[2],CFG.sheet[3]+.002,rad(-90)); goAbove(r,-90,ms,'vac'); down1(r,ms,'vac'); move(r)
                sleep(.4); sim.setObjectParent(sh,G.R4V.frame,true); up(r,'vac')
                local pz=CFG.palletTop+.0635+(layer-1)*CFG.pitch; local ps=down(CFG.pallet[1],CFG.pallet[2],pz+.002,rad(0)); goAbove(r,0,ps,'vac'); down1(r,ps,'vac'); move(r)
                sleep(.3); sim.setObjectParent(sh,PAL.cur,true); up(r,'vac'); event('SHEET',layer)
                putTool(r,2,'vac'); getTool(r,1,'grip3')
            else layer=0; when(r,function() return fpos(r)[1]<5.0 end,function() PAL.full=true end); PAL.ready=false end
        end
    end
end
function newPallet(y) local h=sim.copyPasteObjects({palletT},0)[1]; sim.setObjectParent(h,parts,true); show(h,true); sim.setObjectAlias(h,'Pallet'); sim.setObjectSpecialProperty(h,sim.objectspecialproperty_collidable|sim.objectspecialproperty_detectable); local p=sim.getObjectPosition(h); sim.setObjectPosition(h,{CFG.pallet[1],y,p[3]}); return h end
function palletTask()
    while true do
        while not PAL.full do coroutine.yield(PAUSE) end
        PAL.full=false; mute=true; event('PALLET_FULL'); local a,b=PAL.cur,PAL.next; local z=sim.getObjectPosition(a)[3]
        local y0,y1,yi=CFG.pallet[2],CFG.palletOut,CFG.palletIn; local s=0
        while y0+s<y1 do s=s+CFG.palletV*dt; sim.setObjectPosition(a,{CFG.pallet[1],math.min(y1,y0+s),z}); sim.setObjectPosition(b,{CFG.pallet[1],math.min(y0,yi+s),z})
            if yi+s>=y0 and not PAL.ready then PAL.cur=b; PAL.ready=true end; coroutine.yield(PAUSE) end
        if PAL.gone then sim.removeObjects(sim.getObjectsInTree(PAL.gone)) end; PAL.gone=a; PAL.next=newPallet(yi); mute=false; N.pallets=N.pallets+1; event('PALLET_OUT',N.pallets)
    end
end

---------------------------------------------------------------- main
function start(n,f,...) local a={...}; tasks[#tasks+1]={n=n,co=coroutine.create(function() f(table.unpack(a)) end)} end
function sysCall_init()
    dt=sim.getSimulationTimeStep(); clk=0; noMonitor=sig'TEST_monitor_off'==1; fault=''; mute=false; step=0; resetHold=0
    U,P,R,G,C,tasks={},{},{},{},{},{}; N={pass=0,fail=0,pallet=0,pallets=0}
    local f=sim.getStringProperty(sim.handle_scene,'signal.LOG',{noError=true}); if f and #f>0 then LOG=io.open(f,'w') end
    parts=obj'Parts'; stand=obj'Tool_stand'; TL={obj'Tool_gripper',obj'Tool_vacuum'}; sheetT=obj'Sheet_template'; palletT=obj'Pallet_template'; coverT=obj'Cover_template'
    for _,g in ipairs(DOUBLE_GRIPPER and {'R1A','R1B','R2S','R3A','R4G'} or {'R1S','R2S','R3A','R4G'}) do G[g]={frame=obj(g..'_frame'),fa=obj(g..'_finger1'),fb=obj(g..'_finger2')}; G[g].z=sim.getObjectPosition(G[g].fa,G[g].frame)[3] end
    G.R4V={frame=obj'R4V_frame'}
    for n=1,2 do C[n]={state='empty',u=unit('CNC'..n),dl=obj('CNC'..n..'_door1'),dr=obj('CNC'..n..'_door2'),sp=obj('CNC'..n..'_spindle'),lamp=obj('CNC'..n..'_lamp'),jaw={obj('CNC'..n..'_jaw1'),obj('CNC'..n..'_jaw2')},y=CFG.vise[n][2]}
        C[n].m=down(CFG.vise[n][1],CFG.vise[n][2],CFG.vise[n][3],rad(n==1 and 90 or -90)) end
    Q={state='empty',u=unit'INSPECT',beam=obj'Laser_beam',cone=obj'Camera_view',lamp=obj'Inspection_lamp'}
    CL={obj'Asm_clamp1',obj'Asm_clamp2'}; COV={s={},n=0,ready=true}; fillCovers(); W={u=unit'WELD',door={obj'Weld_door1',obj'Weld_door2'},head=obj'Weld_head',beam=obj'Weld_beam',lamp=obj'Weld_lamp',on=false}
    B={good={p=CFG.good,dir=1,items={},v=0,sensor=obj'S4_part_at_assembly'},mid={p=CFG.mid,dir=1,items={},v=0,sensor=obj'S5_part_at_weld'},fin={p=CFG.fin,dir=1,items={},v=0,sensor=obj'S6_part_at_palletizer'},rej={p=CFG.rej,dir=-1,items={},v=0}}
    B.good.next=B.mid; B.mid.next=B.fin
    PAL={ready=true,cur=newPallet(CFG.pallet[2]),next=newPallet(CFG.palletIn)}
    R.R1=newRobot('R1',135,.75,1.3,{.75,1.3},DOUBLE_GRIPPER and 'A' or 'single'); R.R2=newRobot('R2',135,.9,1.3,{.9,1.3},'single')
    R.R3=newRobot('R3',45,.95,1.3,{.95,1.3},'single')
    sim.setObjectParent(TL[1],R.R4 and R.R4.flange or obj'R4_flange',true); R.R4=newRobot('R4',-135,1.0,1.35,{1.0,1.35},'grip3')
    start('R1',DOUBLE_GRIPPER and robot1double or robot1single); start('R2',robot2); start('R3',robot3); start('COVERS',coverTask); start('WELD',weldTask); start('R4',robot4); start('CNC1',cncTask,1); start('CNC2',cncTask,2); start('INSPECT',inspectionTask); start('REJECT',rejectTask); start('PALLET',palletTask)
    -- collision monitor: each robot (arm, tool, held part) against the other robots, all parts, the tool stand
    -- and every fixed object within REACH of its axis 1. Checked every 40 ms.
    local REACH=3.0; coll={}
    local moving={}; for _,n in ipairs{'R1_base','R2_base','R3_base','R4_base','Parts','Tool_stand'} do for _,o in ipairs(sim.getObjectsInTree(obj(n))) do moving[o]=true end end
    for _,n in ipairs{'R1','R2','R3','R4'} do
        local c,w=sim.createCollection(0),sim.createCollection(0); sim.addItemToCollection(c,sim.handle_tree,obj(n..'_base'),0)
        for _,m in ipairs{'R1','R2','R3','R4'} do if m~=n and not (n..m=='R1R4' or n..m=='R4R1' or n..m=='R2R4' or n..m=='R4R2') then   -- Robot 4 is more than 8 m away from Robots 1 and 2
            sim.addItemToCollection(w,sim.handle_tree,obj(m..'_base'),0) end end
        sim.addItemToCollection(w,sim.handle_tree,parts,0); sim.addItemToCollection(w,sim.handle_tree,stand,0); local k=0
        for _,o in ipairs(sim.getObjectsInTree(obj'Manufacturing_Line',sim.sceneobject_shape)) do
            if not moving[o] and sim.getObjectSpecialProperty(o)&sim.objectspecialproperty_collidable>0 then
                -- distance from axis 1 to the object's world bounding box (seen from above)
                local m=sim.getObjectMatrix(o); local lo={sim.getObjectFloatParam(o,sim.objfloatparam_objbbox_min_x),sim.getObjectFloatParam(o,sim.objfloatparam_objbbox_min_y),sim.getObjectFloatParam(o,sim.objfloatparam_objbbox_min_z)}
                local hi={sim.getObjectFloatParam(o,sim.objfloatparam_objbbox_max_x),sim.getObjectFloatParam(o,sim.objfloatparam_objbbox_max_y),sim.getObjectFloatParam(o,sim.objfloatparam_objbbox_max_z)}
                local d=0
                for a=0,1 do local ce,ha=m[4*a+4],0; for j=1,3 do ce=ce+m[4*a+j]*(lo[j]+hi[j])/2; ha=ha+math.abs(m[4*a+j])*(hi[j]-lo[j])/2 end
                    local g=math.max(0,math.abs(ce-CFG.robots[n][a+1])-ha); d=d+g*g end
                if math.sqrt(d)<REACH then sim.addItemToCollection(w,sim.handle_single,o,0); k=k+1 end
            end end
        coll[#coll+1]={n,c,w}; event('MONITOR',n,k..' fixed objects')
    end
    curtains={}; for _,n in ipairs{'LC_in','LC_pin','LC_pout'} do for i=1,3 do curtains[#curtains+1]={h=obj(n..i),m=n~='LC_in',n=n} end end
    for _,n in ipairs{'OP_estop','OP_reset','OP_curtain','LINE_stop'} do set(n,0) end
    openPanel()
end
function sysCall_actuation()
    step=step+1; local t=sim.getSimulationTime()
    -- safety: E-stop, light curtains, collision monitor
    if sig'OP_estop'==1 and fault=='' then fault='E-STOP'; event('ESTOP') end
    if sig'OP_curtain'~=armIn then armIn=sig'OP_curtain'; local arm=obj'Test_arm'; show(arm,armIn==1); sim.setObjectPosition(arm,{armIn==1 and -2.95 or -3.90,.20,1.10}) end
    if step%2==0 then broken=nil; for _,c in ipairs(curtains) do if not (c.m and mute) and sim.checkProximitySensor(c.h,sim.handle_all)>0 then broken=c.n end end
        if broken and fault=='' then fault='LIGHT CURTAIN '..broken; event('CURTAIN',broken) end end
    if not noMonitor then local c=coll[step%#coll+1]; local hit,p=sim.checkCollision(c[2],c[3])
        if hit>0 then N.coll=(N.coll or 0)+1; local s=sim.getObjectAlias(p[1])..' / '..sim.getObjectAlias(p[2]); if fault=='' then fault='COLLISION '..s; event('COLLISION',c[1],s) end end end
    if sig'OP_reset'==1 then resetHold=resetHold+1; if resetHold==3 then set('OP_reset',0); resetHold=0; if sig'OP_estop'==0 and not broken then if fault~='' then event('RESET') end; fault='' end end end
    set('LINE_stop',fault~='' and 1 or 0)
    -- robots: a stop ramps the speed down along the programmed path
    for _,r in pairs(R) do
        r.ov=fault=='' and math.min(1,r.ov+dt/.3) or math.max(0,r.ov-dt/.25)
        if r.tr then
            r.k=math.min(#r.tr,r.k+r.ov); local i=math.floor(r.k); local a,b=r.tr[math.max(1,i)],r.tr[math.min(#r.tr,i+1)]; if i==0 then a=r.q end
            for j=1,6 do sim.setJointPosition(r.J[j],a[j]+(b[j]-a[j])*(r.k-i)) end
            if r.k>=#r.tr then r.q=r.tr[#r.tr]; r.tr=nil end
        end
        for i=#r.clear,1,-1 do if r.clear[i][1]() then local f=r.clear[i][2]; table.remove(r.clear,i); f() end end
    end
    local lz=W.on and fault=='' ; if lz~=W.lz then W.lz=lz; show(W.beam,lz) end   -- any stop switches the laser off
    belt(B.fin); belt(B.mid); belt(B.good); belt(B.rej)
    local mg=sig'FEED_magazine'; if mg>(lastMag or 99)+2 then fillCovers(); if not COV.taken and #COV.s>0 then COV.ready=true end end; lastMag=mg   -- the operator refills both magazines
    if fault=='' then
        clk=clk+dt
        for _,k in ipairs(tasks) do local ok,e=resume(k.co); if not ok then fault='PROGRAM '..k.n; event('ERROR',k.n,e); sim.addLog(sim.verbosity_scripterrors,k.n..': '..tostring(e)) end end
        for _,u in pairs(U) do u[u.state]=u[u.state]+dt end
        if LOG and step%1000==0 then for n,u in pairs(U) do event('STAT',n,string.format('%.2f;%.2f;%.2f',u.busy,u.starved,u.blocked)) end; LOG:flush() end
    end
    local w=''; for _,n in ipairs{'R1','CNC1','CNC2','INSPECT','R2','R3','WELD','R4'} do w=w..(fault~='' and 'x' or U[n].state:sub(1,2)=='st' and 's' or U[n].state:sub(1,2)=='bl' and 'w' or 'b') end; sim.setStringProperty(sim.handle_scene,'signal.LINE_states',w)
    set('LINE_pass',N.pass); set('LINE_fail',N.fail); set('LINE_palletized',N.pallet); set('LINE_collisions',N.coll or 0); set('LINE_curtain',broken and 1 or 0); set('LINE_monitor',noMonitor and 0 or 1)
    for _,r in pairs(R) do show_instr(r) end
    local io={sig'FEED_part_ready'==1,sig'R1_in_zone'==1,sig'FEED_belt_run'==1,C[1].state=='loaded' or C[1].state=='machining',C[1].state=='done',C[2].state=='loaded' or C[2].state=='machining',C[2].state=='done',Q.state=='loaded' or Q.state=='inspecting',Q.state=='done',B.good.v>0,B.rej.v>0,B.fin.on and true or false,PAL.ready,mute,sig'OP_estop'==1,broken~=nil,fault~='',not noMonitor,COV.ready,B.good.on and true or false,B.good.done and true or false,W.lz and true or false,B.mid.done and true or false}
    local w=''; for _,v in ipairs(io) do w=w..(v and '1' or '0') end
    if w~=lastIO then lastIO=w; sim.setStringProperty(sim.handle_scene,'signal.LINE_io',w) end
    if ui and step%20==0 then
        simUI.setLabelText(ui,1,'Line: '..(fault=='' and 'RUNNING' or fault))
        simUI.setLabelText(ui,2,string.format('Feeder: %d blanks%s',sig'FEED_magazine',sig'FEED_low'==1 and '  (LOW - refill)' or ''))
        simUI.setLabelText(ui,3,string.format('CNC 1: %s   CNC 2: %s   Inspection: %s   Laser: %s   Covers: %d',C[1].state,C[2].state,Q.state,W.lz and 'ON' or 'off',#COV.s))
        simUI.setLabelText(ui,4,string.format('Pass: %d   Reject: %d   On pallet: %d   Full pallets: %d',N.pass,N.fail,N.pallet,N.pallets))
        simUI.setLabelText(ui,5,string.format('Collision check: %s   Collisions detected: %d',noMonitor and 'OFF' or 'ON',N.coll or 0))
        for i,n in ipairs{'R1','R2','R3','R4'} do simUI.setLabelText(ui,5+i,'Robot '..i..': '..(R[n].instr or '')) end
    end
end
function openPanel()
    if sim.getBoolParam(sim.boolparam_headless) then return end
    local ok,m=pcall(require,'simUI'); if not ok then return end; simUI=m
    ui=simUI.create([[<ui title="Manufacturing line" closeable="false" resizable="false" placement="relative" position="20,20"><label id="1" text=""/><label id="2" text=""/><label id="3" text=""/><label id="4" text=""/><label id="5" text=""/><label id="6" text=""/><label id="7" text=""/><label id="8" text=""/><label id="9" text=""/>
      <group layout="hbox" flat="true"><button text="E-STOP" on-click="uiStop"/><button text="Break light curtain" on-click="uiArm"/><button text="Reset" on-click="uiReset"/><button text="Refill feeder" on-click="uiRefill"/></group></ui>]])
end
function uiStop() set('OP_estop',1) end
function uiArm() set('OP_curtain',1) end
function uiReset() set('OP_estop',0); set('OP_curtain',0); set('OP_reset',1) end
function uiRefill() set('OP_refill',1) end
function sysCall_cleanup() if ui then simUI.destroy(ui) end; if LOG then for n,u in pairs(U) do event('STAT',n,string.format('%.2f;%.2f;%.2f',u.busy,u.starved,u.blocked)) end; LOG:close() end end
