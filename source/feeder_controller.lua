-- STATION 1 - FEEDING: magazine feeder + indexing belt + sensors (metres, seconds)
-- Signals to/from Robot 1 (scene signals):
--   FEED_part_ready, FEED_part_handle  feeder -> robot   part stopped at the pick position
--   R1_in_zone                         robot  -> feeder  belt is blocked while 1
--   R1_part_taken                      robot  -> feeder  pulse, feeder resets it
-- Operator signals: OP_estop (1 = pressed), OP_reset (pulse), OP_refill (pulse)
sim=require'sim'

BELT_V=0.38; BELT_A=3.8          -- belt speed, ramp
PITCH=1.10                       -- distance between blanks on the belt
STROKE=0.17                      -- pusher stroke
T_EXT,T_RET,T_DROP=0.6,0.4,0.3   -- pusher out, back, stack drop
CAPACITY=14; STACK=0.051
JAM_TIME=20                      -- belt running this long without S1 = jam
PICK_S=5.30                      -- belt distance from magazine to pick position
LOW_DELAY=0.5                    -- S3 must be clear this long (ignores gaps while the stack drops)
SPAWN_X=-6.65; Z_PLATE=0.879; Z_BELT=0.876

function sig(n) return sim.getIntProperty(sim.handle_scene,'signal.'..n,{noError=true}) or 0 end
function set(n,v) sim.setIntProperty(sim.handle_scene,'signal.'..n,v) end
function smooth(u) u=math.max(0,math.min(1,u)); return u*u*(3-2*u) end

function newBlank(x,z)
    local h=sim.copyPasteObjects({template},0)[1]
    count=count+1
    sim.setObjectAlias(h,string.format('Blank_%03d',count))
    sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,1)
    sim.setObjectSpecialProperty(h,sim.objectspecialproperty_detectable|sim.objectspecialproperty_collidable)
    sim.setObjectPosition(h,{x,0,z}); sim.setObjectParent(h,sim.getObject'/Parts',true)
    return h
end

function refill()
    while #stack<CAPACITY do stack[#stack+1]=newBlank(SPAWN_X,Z_PLATE+#stack*STACK) end
end

function lamp(g,a,r)
    local function c(h,on,col)
        local k=on and 1 or 0.22
        sim.setShapeColor(h,nil,sim.colorcomponent_ambient_diffuse,{col[1]*k,col[2]*k,col[3]*k})
    end
    c(L.g,g,{0.1,1,0.2}); c(L.a,a,{1,0.65,0}); c(L.r,r,{1,0.1,0.05})
end

function sysCall_init()
    template=sim.getObject('/Blank_template')
    blade=sim.getObject('/Pusher_blade')
    bladeHome=sim.getObjectPosition(blade)
    S={S0=sim.getObject('/S0_infeed_clear'),S1=sim.getObject('/S1_part_at_pick'),
       S2=sim.getObject('/S2_blank_in_magazine'),S3=sim.getObject('/S3_magazine_low')}
    L={g=sim.getObject('/Lamp_green'),a=sim.getObject('/Lamp_amber'),r=sim.getObject('/Lamp_red')}
    beam=sim.getObject('/S1_beam')
    stripes={}
    for i=0,9 do stripes[#stripes+1]=sim.getObject('/Belt_mark_'..i) end
    count=0; stack={}; line={}         -- line: blanks past the pusher {h,s}
    v=0; travel=0; lastLaunch=-PITCH; runTime=0
    push='idle'; tp=0; pushed=nil
    fault=''; delivered=0; lastDelivery=nil; interval=0; st={}; oldLamp=''
    refill()
    for _,n in ipairs{'FEED_part_ready','FEED_part_handle','R1_in_zone','R1_part_taken','OP_estop','OP_reset','OP_refill'} do set(n,0) end
end

function sysCall_actuation()
    local dt=sim.getSimulationTimeStep()
    for k,h in pairs(S) do st[k]=sim.checkProximitySensor(h,sim.handle_all)>0 end

    -- operator and robot handshake
    if sig'OP_refill'==1 then set('OP_refill',0); if push=='idle' then refill() else set('OP_refill',1) end end
    if sig'OP_estop'==1 and fault~='E-STOP' then fault='E-STOP' end
    if sig'LINE_stop'==1 and fault=='' then fault='LINE STOP' end
    if fault=='LINE STOP' and sig'LINE_stop'==0 then fault='' end
    if sig'OP_reset'==1 then if sig'OP_estop'==0 then fault=''; runTime=0 end end
    if sig'R1_part_taken'==1 then
        local h=sig'FEED_part_handle'
        for i,b in ipairs(line) do if b.h==h then table.remove(line,i) break end end
        set('R1_part_taken',0); set('FEED_part_handle',0)
        delivered=delivered+1
        local t=sim.getSimulationTime()
        if lastDelivery then interval=t-lastDelivery end
        lastDelivery=t
    end

    -- belt: stops when S1 sees a part, never moves while Robot 1 is in the zone
    local empty=#line==0 and #stack==0
    local run=fault=='' and not st.S1 and sig'R1_in_zone'==0 and not empty
    if run then v=math.min(BELT_V,v+BELT_A*dt) else v=math.max(0,v-BELT_A*dt) end
    runTime=run and runTime+dt or 0
    -- encoder check: a part beyond the pick position means S1 did not see it
    for _,b in ipairs(line) do if fault=='' and b.s>PICK_S+0.03 then fault='S1 FAILED: part passed' end end
    -- S3 sees blanks higher up but S2 sees none at the bottom: S2 failed or a blank is stuck
    s2Time=(push=='idle' and st.S3 and not st.S2) and (s2Time or 0)+dt or 0
    if fault=='' and s2Time>0.5 then fault='S2 FAILED or blank stuck' end
    if runTime>JAM_TIME then fault='JAM: no part at S1' end
    local ds=v*dt; travel=travel+ds
    for _,b in ipairs(line) do b.s=b.s+ds end

    -- pusher: frozen during a fault, continues after reset
    if fault=='' then
        if push=='idle' then
            if run and st.S2 and not st.S0 and travel-lastLaunch>=PITCH then
                push='extend'; tp=0; lastLaunch=travel; pushed={h=table.remove(stack,1),s=0}
            end
        else
            tp=tp+dt
            if push=='extend' then
                local x=STROKE*smooth(tp/T_EXT)
                sim.setObjectPosition(blade,{bladeHome[1]+x,bladeHome[2],bladeHome[3]})
                if pushed then
                    if pushed.s<x then pushed.s=x end
                    if pushed.s>0.111 then line[#line+1]=pushed; pushed=nil
                    else sim.setObjectPosition(pushed.h,{SPAWN_X+pushed.s,0,Z_PLATE}) end
                else
                    local b=line[#line]; if b and b.s<x then b.s=x end
                end
                if tp>=T_EXT then push='retract'; tp=0 end
            elseif push=='retract' then
                local x=STROKE*(1-smooth(tp/T_RET))
                sim.setObjectPosition(blade,{bladeHome[1]+x,bladeHome[2],bladeHome[3]})
                if tp>=T_RET then push='drop'; tp=0 end
            elseif push=='drop' then
                local u=smooth(tp/T_DROP)
                for i,h in ipairs(stack) do sim.setObjectPosition(h,{SPAWN_X,0,Z_PLATE+(i-u)*STACK}) end
                if tp>=T_DROP then push='idle' end
            end
        end
    end
    if ds>0 or push=='extend' then
        for _,b in ipairs(line) do sim.setObjectPosition(b.h,{SPAWN_X+b.s,0,Z_BELT}) end
    end
    if ds>0 then
        for i,h in ipairs(stripes) do sim.setObjectPosition(h,{-6.95+((i-1)*0.575+travel)%5.75,0,0.8505}) end
    end

    -- part ready: S1 made, belt at standstill, no fault
    local ready=st.S1 and v==0 and fault=='' and sig'R1_in_zone'==0 and #line>0
    if ready then
        table.sort(line,function(a,b) return a.s>b.s end)
        set('FEED_part_handle',line[1].h)
    end
    set('FEED_part_ready',ready and 1 or 0)

    -- status outputs
    lowTime=st.S3 and 0 or (lowTime or 0)+dt; low=lowTime>LOW_DELAY; starved=empty
    set('FEED_belt_run',v>0 and 1 or 0); set('FEED_low',low and 1 or 0)
    set('FEED_starved',starved and 1 or 0); set('FEED_fault',fault~='' and 1 or 0)
    set('FEED_magazine',#stack); set('FEED_delivered',delivered)
    local k=(fault~='' or starved) and 'r' or (low and 'ga' or 'g')
    if k~=oldLamp then lamp(k:find'g',k:find'a',k:find'r'); oldLamp=k end
    local b=st.S1 and 1 or 0
    if b~=oldBeam then sim.setShapeColor(beam,nil,sim.colorcomponent_ambient_diffuse,b==1 and {0.1,1,0.2} or {1,0.15,0.1}); oldBeam=b end
end

