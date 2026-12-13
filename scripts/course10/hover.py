"""Same controller, heavier drone (mass +10 %, so 1/1.1 of the thrust per unit command). Reports height error with and without the estimator."""
import c10; from c10 import *
SC2=dict(SC,ell=[],start=[.25,.05,-.25],target=[.25,.05,-.25]);c10.SC=SC2
KT0=5.184807619047619
def plant(x,u):
    import nlp;nlp.KT=KT0/1.1;y=np.array(step(ca.DM(x),ca.DM(u),.1)).ravel();nlp.KT=KT0;return y
def model(x,u):return x+.1*np.array(f(ca.DM(x),ca.DM(u))).ravel()
# cost weights use the start-to-target distance of course 10
import nlp;w0=nlp.weights;D0=np.linalg.norm(np.array(SC['target'])-SC['start']);c10.weights=lambda d,T,e:w0(D0,T,e)
c=SQP(SC2,10,iters=20);tg=full([SC2['target']])[0];out={}
for name,on in (('off',False),('on',True),('learnt',True)):
    x=tg.copy() if name!='learnt' else last.copy();X=np.tile(x,(11,1));U=np.full((10,4),UEQ);d=0.;z=[x[2]];ds=[0.];us=[UEQ];es=[0.];px=pu=None;plans=[]
    for i in range(80):
        if on and px is not None:
            pr=model(px,pu);pr[8]+=.1*d;e=x[8]-pr[8];d+=e;es.append(float(e))
        r=c.solve(x,np.tile(tg,(11,1)),X,U,d=d);u=np.clip(r['U'][0],0,1);px,pu=x,u;plans.append(r['X'][:,2].round(4).tolist());x=plant(x,u);z.append(x[2]);ds.append(d);us.append(float(u.mean()));X=np.r_[r['X'][1:],r['X'][-1:]];U=np.r_[r['U'][1:],r['U'][-1:]]
    last=x.copy() if name=='off' else last;es=es if on else [];z=np.array(z);print(name,'low by cm at 1,2,4,8 s',[round(100*(z[k]+.25),2) for k in (10,20,40,80)],'worst',round(100*(z.max()+.25),2),'d',round(d,3),'mean cmd',round(us[-1],3));out[name]=dict(low=(z+.25).round(5).tolist(),d=np.round(ds,4).tolist(),e=np.round(es,4).tolist(),u=np.round(us,4).tolist(),plans=plans)
json.dump(out,open('hover.json','w'))
