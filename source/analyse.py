# Evaluates the logs of the two one-hour runs and the test runs. Usage: analyse.py <log dir> <out dir>
import sys,csv,json,statistics as st
T,O=sys.argv[1:3]; W0,W1=300.0,3900.0
def ev(f): return [(float(p[0]),p[1],p[2],p[3] if len(p)>3 else '') for p in (l.rstrip('\n').split(',',3) for l in open(f)) if len(p)>2]
U=['R1','CNC1','CNC2','INSPECT','R2','R3','WELD','R4']
NAME=dict(R1='Station 2 Robot 1',CNC1='Station 2 CNC 1',CNC2='Station 2 CNC 2',INSPECT='Station 3 inspection',R2='Station 3 Robot 2',R3='Station 4 assembly (Robot 3)',WELD='Station 5 laser welding',R4='Station 6 palletizing (Robot 4)')
def run(v):
    e=ev(f'{T}/f_{v}.csv'); end=max(x[0] for x in e)
    if end<W1-.1: print(v,'only simulated to',end)
    w1=min(W1,end); q=[x for x in e if x[1] in('PASS','FAIL') and W0<x[0]<=w1]; t=[x[0] for x in q]; iv=[b-a for a,b in zip(t,t[1:])]
    stat={}
    for u in U:
        s=[x for x in e if x[1]=='STAT' and x[2]==u]; a=min(s,key=lambda x:abs(x[0]-W0)); b=min(s,key=lambda x:abs(x[0]-w1))
        A,B=[list(map(float,x[3].split(';'))) for x in(a,b)]; d=[y-x for x,y in zip(A,B)]; span=sum(d); stat[u]=dict(busy=d[0]/span*100,starved=d[1]/span*100,blocked=d[2]/span*100,time=d[0]/span*st.mean(iv))
    h=(w1-W0)/3600; ok=sum(x[1]=='PASS' for x in q)
    cnt=lambda k:sum(1 for x in e if x[1]==k)
    fin=[x[0] for x in e if x[1]=='PALLETIZED' and W0<x[0]<=w1]; off=[float(x[3]) for x in e if x[1]=='ASSEMBLED']; mon=any(x[1]=='MONITOR' for x in e)
    fd=[x[0] for x in e if x[1]=='PICK_RAW']
    print(f'{v}: {end/60:.1f} min, collision check on: {mon}, cover offset max {max(off):.3f} mm over {len(off)} parts')
    return dict(hend=end,fin=len(fin)/h,off=max(off),noff=len(off),interval=st.mean(iv),sd=st.pstdev(iv),mn=min(iv),mx=max(iv),n=len(q),ok=ok,oee=ok/len(q),rate=len(q)/h,ratecalc=3600/st.mean(iv),okrate=ok/h,stat=stat,coll=cnt('COLLISION'),err=cnt('ERROR'),curt=cnt('CURTAIN'),pallets=cnt('PALLET_OUT'),q={x[2]:x[1] for x in e if x[1] in('PASS','FAIL')},end=end)
def trace(f):
    e=ev(f); by={}
    for t,k,i,x in e:
        if k in('PICK_RAW','PASS','FAIL','SORT_GOOD','SORT_REJECT','ASSEMBLED','WELDED','PALLETIZED'): by.setdefault(i,[]).append(k)
    good=['PICK_RAW','PASS','SORT_GOOD','ASSEMBLED','WELDED','PALLETIZED']; bad=['PICK_RAW','FAIL','SORT_REJECT']; g=b=open_=wrong=0; ids=sorted(by,key=int)
    for i in ids:
        r=by[i]
        if r==good: g+=1
        elif r==bad: b+=1
        elif r==good[:len(r)] or r==bad[:len(r)]: open_+=1
        else: wrong+=1; print('WRONG',i,r)
    late=[i for i in ids if by[i] not in(good,bad)]; lost=[i for i in late if int(i)<int(ids[-1])-12]
    return dict(picked=len(ids),palletized=g,rejected=b,in_process=open_,wrong=wrong,lost=len(lost),gap=int(ids[-1])-len(ids),stops=sum(1 for x in e if x[1] in('ESTOP','CURTAIN')),resets=sum(1 for x in e if x[1]=='RESET'),coll=sum(1 for x in e if x[1]=='COLLISION'))
if __name__=='__main__':
    B,A=run('before'),run('after'); common=[i for i in B['q'] if i in A['q']]
    print('same parts judged the same in both runs:',all(A['q'][i]==B['q'][i] for i in common),len(common))
    rows=[('Average output interval (s)',B['interval'],A['interval']),('Interval spread, standard deviation (s)',B['sd'],A['sd']),('Parts inspected in the hour',B['n'],A['n']),('Parts accepted at inspection per hour',B['okrate'],A['okrate']),('Finished good parts on pallets per hour',B['fin'],A['fin']),('Share accepted (%)',B['oee']*100,A['oee']*100),('Full pallets in the run',B['pallets'],A['pallets']),('Simulated time with collision check (min)',B['hend']/60,A['hend']/60),('Collisions in that time',B['coll'],A['coll'])]
    for u in U: rows.append((f'{NAME[u]}: work time per inspected part (s)',B['stat'][u]['time'],A['stat'][u]['time'])); rows+= [(f'{NAME[u]}: {k} (%)',B['stat'][u][k],A['stat'][u][k]) for k in('busy','starved','blocked')]
    with open(f'{O}/before_after.csv','w',newline='') as f:
        w=csv.writer(f); w.writerow(['Measure','Before','After','Change (%)'])
        for n,b,a in rows: w.writerow([n,round(b,2),round(a,2),round((a-b)/b*100,1) if b else ''])
    print(open(f'{O}/before_after.csv').read()); print({k:{x:r[x] for x in('mn','mx','fin','off','noff','rate','ratecalc','err','curt','end')} for k,r in(('before',B),('after',A))})
    print('trace after',trace(f'{T}/f_after.csv')); print('trace before',trace(f'{T}/f_before.csv')); print('trace VAL-2',trace(f'{T}/v_val2.csv')); print(open(f'{T}/v_val2.txt').read())
