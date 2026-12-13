"""Course 10, with the settings of submission/FunctionTemplate.m (pred-core). SQP in place of fmincon."""
from nlp import *
import json,os,sys,time
B=float(os.environ.get('B','.0025')) # half the wall's thickness; .0025 is course 10, .04 the ordinary wall
SC=dict(start=[.35,.55,-.25],target=[.25,.05,-.25],box=[0,.6,0,.6,-.6,0],Tt=4.5,Te=1.5,eps=.02,ell=[(.3,.3,1.,B,-.45)])
TH=(.25,.5,.75)
class SQP:
    def __init__(s,sc,N,taus=TH,iters=80,boost=1.,dist=True,tr=None):
        s.sc,s.N,s.iters,s.tr=sc,N,iters,tr
        X=ca.SX.sym('X',12,N+1);U=ca.SX.sym('U',4,N);x0=ca.SX.sym('x0',12);R=ca.SX.sym('R',12,N+1);d=ca.SX.sym('d')
        Q,P,Ru=weights(np.linalg.norm(np.array(sc['target'])-sc['start']),sc['Tt'],sc['eps']);Q=Q.copy();Q[:3]*=boost
        J=0;g=[X[:,0]-x0];h=[]
        for k in range(N+1):
            J+=.5*ca.sum1((P if k==N else Q)*(X[:,k]-R[:,k])**2)
            if k<N:
                J+=.5*Ru*ca.sumsqr(U[:,k]-UEQ);nx=F(X[:,k],U[:,k]);nx[8]+=.1*d;nx[2]+=.005*d;g.append(X[:,k+1]-nx)
            if k:
                pts=[X[:3,k]]
            else:pts=[]
            if k<N:
                for t in taus:pts.append((2*t**3-3*t**2+1)*X[:3,k]+(t**3-2*t**2+t)*.1*X[6:9,k]+(3*t**2-2*t**3)*X[:3,k+1]+(t**3-t**2)*.1*X[6:9,k+1])
            for pt in pts:
                for c in sc['ell']:
                    q=1.001-((pt[0]-c[0])/c[2])**2-((pt[1]-c[1])/c[3])**2;sg=.5*(1+ca.tanh(1000*(pt[2]-(c[4]-.003))));h.append(q*sg-(1-sg))
        w=ca.veccat(X,U);p=ca.veccat(x0,R,d);g=ca.vertcat(*g);h=ca.vertcat(*h) if h else ca.SX(0,1)
        n=w.numel();m=h.numel();s.n,s.m,s.ng=n,m,g.numel();Hf=ca.DM(ca.evalf(ca.hessian(J,w)[0]))
        s.E=ca.Function('E',[w,p],[J,ca.gradient(J,w),g,h]);s.D=ca.Function('D',[w],[ca.jacobian(g,w),ca.jacobian(h,w)])
        s.H=ca.diagcat(Hf+1e-6*ca.DM.eye(n),1e-4*ca.DM.eye(m));Jg,Jh=s.D.sparsity_out(0),s.D.sparsity_out(1)
        s.A=lambda G,HH:ca.vertcat(ca.horzcat(G,ca.DM(s.ng,m)),ca.horzcat(HH,-ca.DM.eye(m)))
        As=ca.vertcat(ca.horzcat(Jg,ca.Sparsity(s.ng,m)),ca.horzcat(Jh,ca.Sparsity.diag(m)))
        s.Q=ca.conic('q','osqp',{'h':s.H.sparsity(),'a':As},{'print_time':0,'error_on_fail':False,'osqp':{'verbose':False,'eps_abs':1e-6,'eps_rel':1e-6,'max_iter':8000,'polish':True}})
        b=sc['box'];i=np.inf;e=.001
        s.lb=np.array(([b[0]+e,b[2]+e,b[4]+e]+[-i]*9)*(N+1)+[0]*4*N,float);s.ub=np.array(([b[1]-e,b[3]-e]+[i]*10)*(N+1)+[1]*4*N,float);s.lb[:12]=-i;s.ub[:12]=i
    def solve(s,x0,ref,X,U,d=0.,rho=2000.):
        w=np.r_[np.asarray(X).ravel(),np.asarray(U).ravel()].astype(float);p=np.r_[x0,np.asarray(ref).ravel(),d];N,n,m=s.N,s.n,s.m;log=[];status='max_iter';mu=2000.
        ev=lambda w:[np.array(a).ravel() for a in s.E(w,p)]
        mer=lambda e:e[0][0]+rho*np.maximum(e[3],0).sum()+mu*np.abs(e[2]).sum()
        e=ev(w);mx=lambda e:float(max(0,e[3].max())) if m else 0.
        for it in range(s.iters):
            log.append((w[:12*(N+1)].reshape(N+1,12)[:,:3].copy(),float(e[0][0]),mx(e)))
            G,Hh=s.D(w);lx=np.r_[s.lb-w,np.zeros(m)];ux=np.r_[s.ub-w,np.full(m,np.inf)]
            if s.tr:
                for k in range(1,N+1):
                    i=12*k;lx[i:i+3]=np.maximum(lx[i:i+3],-s.tr);ux[i:i+3]=np.minimum(ux[i:i+3],s.tr)
            r=s.Q(h=s.H,g=np.r_[e[1],np.full(m,rho)],a=s.A(G,Hh),lba=np.r_[-e[2],np.full(m,-np.inf)],uba=np.r_[-e[2],-e[3]],lbx=np.minimum(lx,ux),ubx=ux)
            z=np.array(r['x']).ravel();dw=z[:n]
            if not np.isfinite(dw).all():status='qp_fail';break
            pred=mer(e)-(e[0][0]+e[1]@dw+rho*np.maximum(z[n:],0).sum());a=1.
            while a>1e-5:
                en=ev(w+a*dw)
                if np.isfinite(mer(en)) and mer(en)<=mer(e)-1e-4*a*max(pred,0)+1e-9:break
                a/=2
            else:status='line_search';break
            w=w+a*dw;e=en
            if np.abs(a*dw[:12*(N+1)].reshape(-1,12)[:,:3]).max()<1e-6:status='stationary';break
        k=12*(N+1);v=mx(e);dy=float(np.abs(e[2]).max());return dict(X=w[:k].reshape(-1,12),U=w[k:].reshape(-1,4),J=float(e[0][0]),viol=v,dyn=dy,status=status,ok=v<1e-3 and dy<1e-3,it=len(log),log=log)
full=lambda P:np.c_[np.asarray(P),np.zeros((len(P),9))]
def guess(P,N):
    P=np.array(P);L=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))];q=np.linspace(0,L[-1],N+1);return full(np.c_[[np.interp(q,L,P[:,i]) for i in range(3)]].T),L[-1]
def horizon(L):return min(80,max(min(int(np.ceil(.8*SC['Tt']/.1)),max(10,int(np.ceil(1.5*L/.03)))),10))
def substeps(x,u,n=20,g=0.):
    o=[]
    for a in np.linspace(0,.1,n+1)[1:]:
        y=np.array(step(ca.DM(x),ca.DM(u),a)).ravel();o.append(y)
    return np.array(o)
def inwall(p):c=SC['ell'][0];return p[2]>c[4] and ((p[0]-c[0])/c[2])**2+((p[1]-c[1])/c[3])**2<1
def crossings(fine):return sum((a[1]-.3)*(b[1]-.3)<0 and min(a[2],b[2])>-.45 for a,b in zip(fine[:-1],fine[1:]))
def online(ref,X,U,T=81,ok_only=True,iters=40):
    c=SQP(SC,10,iters=iters);x=np.r_[SC['start'],np.zeros(9)];tr=[x];fine=[x];rec=[];X,U=X.copy(),U.copy();tg=full([SC['target']])[0]
    for i in range(T):
        R=np.array([ref[j] if j<len(ref) else tg for j in range(i,i+11)]) if ref is not None else np.tile(tg,(11,1))
        X[0]=x;r=c.solve(x,R,X,U);u=np.clip(r['U'][0],0,1) if r['ok'] else np.full(4,UEQ);rec.append(r);s=substeps(x,u);fine+=list(s);x=s[-1];tr.append(x)
        X=np.r_[r['X'][1:],r['X'][-1:]];U=np.r_[r['U'][1:],r['U'][-1:]]
    return np.array(tr),np.array(fine),rec
def refine(P,taus=TH,iters=150):
    G,L=guess(P,10);N=horizon(L);G,_=guess(P,N);c=SQP(SC,N,taus=taus,iters=iters,boost=1000.,tr=.05);x0=np.r_[SC['start'],np.zeros(9)]
    r=c.solve(x0,G,G,np.full((N,4),UEQ));f=[x0]
    for k in range(N):f+=list(substeps(r['X'][k],r['U'][k]))
    return N,G,r,np.array(f)
def pack(tr,fine,rec):return dict(x=tr[:,:6].round(4).tolist(),fine=fine[::2,:3].round(4).tolist(),plans=[r['X'][:,:3].round(4).tolist() for r in rec],viol=[round(r['viol'],4) for r in rec],ok=[bool(r['ok']) for r in rec])
if __name__=='__main__':
    job,seed=sys.argv[1],sys.argv[2];t=time.time()
    P=json.load(open('route_'+{'fixed':'exact','thick':'thick'}.get(job,'thin')+'.json'))[seed]
    if job=='direct':ref=None;X,_=guess([SC['start'],SC['target']],10);U=np.full((10,4),UEQ);off=None
    else:
        N,G,r,f=refine(P);off=dict(N=N,guess=G[:,:3].round(4).tolist(),X=r['X'][:,:3].round(4).tolist(),fine=f[::2,:3].round(4).tolist(),log=[[a[0].round(4).tolist(),a[1],a[2]] for a in r['log']],viol=r['viol'],status=r['status'])
        print(job,seed,'offline N',N,r['status'],'it',r['it'],'viol %.4f dyn %.1e'%(r['viol'],r['dyn']),'through-wall crossings',crossings(f),'min z %.3f'%r['X'][:,2].min(),'end',r['X'][-1,:3].round(3),'%.0fs'%(time.time()-t),flush=True)
        ref,X,U=r['X'],r['X'][:11],r['U'][:10]
    tr,fi,rec=online(ref,X,U);print(job,seed,'online crossings',crossings(fi),'in wall',sum(map(inwall,fi)),'failed solves',sum(not a['ok'] for a in rec),'end',tr[-1,:3].round(3),'min z %.3f'%tr[:,2].min(),'y@',tr[::5,1].round(3).tolist(),'%.0fs'%(time.time()-t),flush=True)
    json.dump(dict(off=off,on=pack(tr,fi,rec)),open(f'out_{job}_{seed}.json','w'))
