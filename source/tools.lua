-- TCP frames relative to the flange
TOOL={ single=trans(0,0,.18), A=mul(rotx(rad(45)),trans(0,0,.24)), B=mul(rotx(rad(-45)),trans(0,0,.24)),
       grip3=trans(0,0,.23), vac=trans(0,0,.20), none=trans(0,0,.03) }
function polar(c,radius,az,z) return down(c[1]+radius*math.cos(rad(az)),c[2]+radius*math.sin(rad(az)),z,rad(az)) end
