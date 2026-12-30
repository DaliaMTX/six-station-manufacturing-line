-- SHARED LAYOUT AND PARAMETERS (metres, seconds, degrees where noted)
-- DOUBLE_GRIPPER is set by the build: false = before, true = after the improvement
CFG={
  robots={ -- x,y of axis 1, yaw of the base (deg), pedestal height
    R1={0,0,45,.20}, R2={2.8,0,180,.20}, R3={1.3,4.4,45,.20}, R4={4.3,8.55,-45,.20} },
  conv={-1.35,0,.876}, vise={{0,1.35,.976},{0,-1.35,.976}}, insp={1.4,0,.906},
  good={2.8,1.30,.876}, goodPick={2.8,8.55,.876},
  -- station 4 assembly, station 5 laser welding: stop positions on the belts, belt joints, cover magazine
  asm={2.8,4.4,.876}, weld={2.8,6.2,.876}, mid={2.8,4.635,.876}, fin={2.8,6.435,.876}, cover={1.3,5.6,.905},
  coverH=.010, coverPitch=.0102, coverCap=20, clamp_t=.25, weldSide=1.2, weldDoor=.5, rej={2.8,-1.30,.876}, rejEnd=-3.05,
  pallet={5.85,8.55}, palletTop=.645, sheet={4.3,7.05,.752}, dock={{4.0,10.05},{4.6,10.05}}, dockZ=1.15,
  palletIn=4.7, palletOut=12.7, pitch=.065,
  slots={{-.15,-.25},{-.15,0},{-.15,.25},{.15,-.25},{.15,0},{.15,.25}}, layers=4,
  -- robot motion: programmed limits (ABB IRB 4600 maximum: 175/175/175/250/250/360 deg/s)
  vj={110,110,110,160,160,220}, aj={300,300,300,500,500,700}, vlin=.6, vslow=.25, alin=2.5,
  zone=.06, zoneBig=.25,
  cnc={7.0,6.0}, door=1.0, vise_t=.3, insp_t=3.0, grip_t=.35, open_t=.30, lock_t=.40,
  belt=.38, beltA=3.8, dropFree=.35, palletV=.5,
  nominal=50.00, tol=.05, defect=.10 }
