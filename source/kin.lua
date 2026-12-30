-- ABB IRB 4600-40/2.55: closed-form inverse kinematics and trajectory generation
sim=require'sim'
K={a1=.175,h=.3975,l1=1.095,dx=1.270,dz=.175,wf=.135,ax=.063459,bottom=.098}
K.l2=math.sqrt(K.dx^2+K.dz^2); K.phi=math.atan(K.dz,K.dx)
LIM={{-180,180},{-90,150},{-180,75},{-400,400},{-125,120},{-400,400}}
rad,deg=math.rad,math.deg
function mul(a,b) return sim.multiplyMatrices(a,b) end
function inv(a) return sim.getMatrixInverse(a) end
function rotz(a) local c,s=math.cos(a),math.sin(a); return {c,-s,0,0, s,c,0,0, 0,0,1,0} end
function rotx(a) local c,s=math.cos(a),math.sin(a); return {1,0,0,0, 0,c,-s,0, 0,s,c,0} end
function trans(x,y,z) return {1,0,0,x, 0,1,0,y, 0,0,1,z} end
-- tool pointing down; gripper opens along the direction az (radial from the robot)
function down(x,y,z,az) local c,s=math.cos(az),math.sin(az); return {c,s,0,x, s,-c,0,y, 0,0,-1,z} end
function shift(m,x,y,z) local r={table.unpack(m)}; r[4]=r[4]+x; r[8]=r[8]+y; r[12]=r[12]+z; return r end
F0={0,0,1,0, 0,1,0,0, -1,0,0,0}      -- flange axes at zero position
function baseMatrix(c) return mul(trans(c[1],c[2],c[4]+K.bottom+.001),rotz(rad(c[3]))) end
-- m: TCP pose (world), tool: TCP relative to flange, seed: joints (rad)
function ik(r,m,tool,seed)
    local f=mul(mul(r.binv,m),inv(tool))
    local wx,wy,wz=f[4]-K.wf*f[3],f[8]-K.wf*f[7],f[12]-K.wf*f[11]
    local q1=math.atan(wy,wx); local x=math.sqrt(wx^2+wy^2)-K.a1; local h=wz-K.h
    local D=math.sqrt(x*x+h*h); local ca=(K.l1^2+D*D-K.l2^2)/(2*K.l1*D)
    if math.abs(ca)>1 then return nil,'out of reach' end
    local ua=math.atan(h,x)+math.acos(ca)
    local e=math.atan(h-K.l1*math.sin(ua),x-K.l1*math.cos(ua))
    local q2=math.pi/2-ua; local q3=K.phi-e-q2
    while q3>math.pi do q3=q3-2*math.pi end; while q3<-math.pi do q3=q3+2*math.pi end
    -- wrist: R = (Rz(q1) Ry(q2+q3))^T * f * F0^T
    local w=mul(f,inv(F0)); local c1,s1,c,s=math.cos(q1),math.sin(q1),math.cos(q2+q3),math.sin(q2+q3)
    local b={c1*c,-s1,c1*s,0, s1*c,c1,s1*s,0, -s,0,c,0}
    local R=mul(inv(b),{w[1],w[2],w[3],0,w[5],w[6],w[7],0,w[9],w[10],w[11],0})
    local best,bd
    for _,sg in ipairs{1,-1} do
        local q5=sg*math.acos(math.max(-1,math.min(1,R[1])))
        local q4=math.atan(R[5]*sg,-R[9]*sg); local q6=math.atan(R[2]*sg,R[3]*sg)
        local q={q1,q2,q3,q4,q5,q6}; local d,ok=0,true
        for i=1,6 do
            if i==1 or i==4 or i==6 then local b0,bq
                for k=-1,1 do local v=q[i]+k*2*math.pi
                    if deg(v)>=LIM[i][1]-1e-6 and deg(v)<=LIM[i][2]+1e-6 and (not bq or math.abs(v-seed[i])<b0) then b0=math.abs(v-seed[i]); bq=v end end
                if bq then q[i]=bq else ok=false end
            elseif deg(q[i])<LIM[i][1] or deg(q[i])>LIM[i][2] then ok=false end
            d=math.max(d,math.abs(q[i]-seed[i]))
        end
        if ok and (not bd or d<bd) then best,bd=q,d end
    end
    if not best then return nil,string.format('joint limit (%.0f %.0f %.0f)',deg(q1),deg(q2),deg(q3)) end
    return best
end
-- trapezoidal profile: returns total time and u(t) in 0..1
function trap(d,v,a)
    if d<1e-9 then return 0,function() return 1 end end
    local ta=v/a; if d<v*ta then ta=math.sqrt(d/a) end
    local vp=a*ta; local T=2*ta+math.max(0,(d-vp*ta)/vp)
    return T,function(t) if t>=T then return 1 elseif t<ta then return .5*a*t*t/d elseif t<T-ta then return (.5*a*ta*ta+vp*(t-ta))/d else return 1-.5*a*(T-t)^2/d end end
end
-- segs: {kind='J'|'L', m=TCP pose, tool=..., v=linear speed, z=zone radius}. Returns joint samples every dt
function plan(r,q0,m0,segs,dt)
    local all; local ends={}; local q,mp=q0,m0      -- ends: last sample of every segment
    local rest=0      -- samples of the previous segment still to play when this one starts (zone)
    for _,s in ipairs(segs) do
        local out={}; local chord=math.sqrt((s.m[4]-mp[4])^2+(s.m[8]-mp[8])^2+(s.m[12]-mp[12])^2)
        local uu={}
        if s.kind=='J' then
            local g,e=ik(r,s.m,s.tool,q); if not g then return nil,(s.name or '?')..': '..e end
            local T=0; for i=1,6 do T=math.max(T,(trap(math.abs(g[i]-q[i]),rad(CFG.vj[i]),rad(CFG.aj[i])))) end
            local n=math.max(1,math.ceil(T/dt)); local _,u=trap(1,1,4); T=n*dt
            -- one common profile for all joints (25% accel, 50% cruise, 25% decel), slowed until no joint exceeds its limits
            local k=0; for i=1,6 do local d=math.abs(g[i]-q[i]); k=math.max(k,d/rad(CFG.vj[i])*4/3,math.sqrt(d*16/3/rad(CFG.aj[i]))) end
            n=math.max(1,math.ceil(k/dt)); T=n*dt
            local function p(t) t=t/T; if t<.25 then return 8/3*t*t elseif t<.75 then return 1/6+4/3*(t-.25) else return 1-8/3*(1-t)^2 end end
            for j=1,n do local w=p(j*dt); uu[j]=w; local x={}; for i=1,6 do x[i]=q[i]+(g[i]-q[i])*w end; out[j]=x end
            out[n]=g; q=g
        else
            local f=1
            for try=1,3 do
                out={}; uu={}; local T,u=trap(chord,(s.v or CFG.vlin)/f,CFG.alin/f/f); local n=math.max(1,math.ceil(T/dt)); local last,worst=q,0
                for j=1,n do local w=j==n and 1 or u(j*dt); uu[j]=w
                    local m={table.unpack(s.m)}; for _,i in ipairs{4,8,12} do m[i]=mp[i]+(s.m[i]-mp[i])*w end
                    local g,e=ik(r,m,s.tool,last); if not g then return nil,(s.name or '?')..' (line): '..e end
                    for i=1,6 do worst=math.max(worst,math.abs(g[i]-last[i])/dt/rad(CFG.vj[i])) end
                    out[j]=g; last=g end
                if worst<=1.001 then break end; f=f*worst*1.02
                if worst>20 then return nil,(s.name or '?')..' (line): wrist flip' end
            end
            q=out[#out]
        end
        -- zone: begin this segment while the last 'rest' samples of the previous one still play
        if not all then all=out else
            local n=#all; local o=math.min(rest,#out//2); local q00=all[n]
            for j=1,#out do local t=n-o+j
                if t<=n then local x={}; for i=1,6 do x[i]=all[t][i]+out[j][i]-q00[i] end; all[t]=x else all[t]=out[j] end end
        end
        rest=0
        if s.z and s.z>0 then for j=#uu,1,-1 do if (1-uu[j])*chord<s.z then rest=#uu-j else break end end; rest=math.min(rest,#uu//2) end
        mp=s.m; ends[#ends+1]=#all
    end
    return all,q,mp,ends
end
