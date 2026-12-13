import json,os,sys
J=lambda f:json.load(open(f));p3=lambda P:[[round(v,4) for v in q[:3]] for q in P]
r=J('out_real_1.json');x=J('out_fixed_1.json');k=J('out_thick_1.json');h=J('hover.json')
fly=lambda o,n:dict(x=o['on']['x'][:n+1],fine=p3(o['on']['fine'][:n*10+1]),plans=[p3(a) for a in o['on']['plans'][:n+1]])
off=lambda o:dict(log=[p3(a[0]) for a in o['off']['log']],X=p3(o['off']['X']),fine=p3(o['off']['fine']))
D=dict(course=dict(start=[.35,.55,-.25],target=[.25,.05,-.25],wall=dict(y=.3,b=.04,thin=.0025,h=-.45)),
 thin=J('tree_thin.json'),exact=J('tree_exact.json'),
 tree=J('tree_thick.json'),thick=dict(**off(k),fly=fly(k,45)),
 real=dict(**off(r),fly=fly(r,45)),fixed=dict(**off(x),fly=fly(x,45)),
 hover=dict(off=h['off']['low'],on=h['on']['low'],d=h['on']['d'],learnt=h['learnt']['low'],ld=h['learnt']['d']))
s='// Generated: an ordinary wall, and the thin one of course 10, solved offline for index.html (12-state model, metres, z down).\nwindow.NMPC_STORY='+json.dumps(D,separators=(',',':'))+';\n'
open(os.path.join(sys.argv[1],'story-data.js'),'w').write(s)
print(len(s))
