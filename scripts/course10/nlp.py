"""Real direct-transcription NMPC for the courses in sim_engine.js (CasADi)."""
import casadi as ca, numpy as np
G=9.81;KT=5.184807619047619;KP=247.1255962943901;KQ=200.933896052448;KR=6.659016492
CQR=-0.4856750729113056;CPR=0.5818105733017157;CPQ=-0.134;UEQ=G/(4*KT)
def f(x,u):
    ph,th,ps=x[3],x[4],x[5];p,q,r=x[9],x[10],x[11];T=ca.sum1(u)
    t=r*ca.cos(ph)+q*ca.sin(ph)
    return ca.vertcat(x[6],x[7],x[8],p+t*ca.tan(th),q*ca.cos(ph)-r*ca.sin(ph),t/ca.cos(th),
     -KT*T*(ca.sin(ph)*ca.sin(ps)+ca.cos(ph)*ca.cos(ps)*ca.sin(th)),
      KT*T*(ca.cos(ps)*ca.sin(ph)-ca.cos(ph)*ca.sin(ps)*ca.sin(th)),
     -KT*T*ca.cos(ph)*ca.cos(th)+G,
     KP*(u[0]-u[1]-u[2]+u[3])+CQR*q*r,KQ*(u[0]+u[1]-u[2]-u[3])+CPR*p*r,KR*(-u[0]+u[1]-u[2]+u[3])+CPQ*p*q)
def step(x,u,h,n=2):
    h=h/n
    for _ in range(n):
        a=f(x,u);b=f(x+h/2*a,u);c=f(x+h/2*b,u);d=f(x+h*c,u);x=x+h/6*(a+2*b+2*c+d)
    return x
xs,us=ca.SX.sym('x',12),ca.SX.sym('u',4)
F=ca.Function('F',[xs,us],[step(xs,us,0.1)])
ZIG=dict(start=[.05,.05,-.08],target=[.92,-.10,-.28],box=[0,1,-.15,.15,-.40,0],Tt=5.,eps=.025,
 ell=[(.20,.09,.065,.125),(.40,-.09,.065,.125),(.60,.09,.065,.125),(.80,-.09,.065,.135)])
def weights(d,Tt,eps):
    d=max(d,.1);p=1/(d/2)**2;v=1/max(2*d/max(Tt,.5),.1)**2
    a=1/(np.arccos(UEQ)/2)**2
    Q=np.r_[[p]*3,[.01*a]*3,[v]*3,[.25]*3];P=np.r_[[1/eps**2]*3,[a]*3,[v]*3,[.25]*3]
    return Q,P,1/min(UEQ,1-UEQ)**2
class NMPC:
    def __init__(s,sc,N,plugin='ipopt',margin=.001,iters=200):
        s.sc,s.N=sc,N
        X=ca.SX.sym('X',12,N+1);U=ca.SX.sym('U',4,N);x0=ca.SX.sym('x0',12);R=ca.SX.sym('R',3,N+1)
        tgt=np.array(sc['target']);Q,P,Ru=weights(np.linalg.norm(tgt-sc['start']),sc['Tt'],sc['eps'])
        J=0;g=[X[:,0]-x0];lo=[0]*12;hi=[0]*12
        for k in range(N+1):
            e=X[:,k]-ca.vertcat(R[:,k],ca.DM.zeros(9))
            J+=ca.sum1((P if k==N else Q)*e**2)
            if k<N:
                J+=Ru*ca.sumsqr(U[:,k]-UEQ);g.append(X[:,k+1]-F(X[:,k],U[:,k]));lo+=[0]*12;hi+=[0]*12
        s.ng=len(lo)
        for k in range(1,N+1):
            for pt in ([X[:,k]] if k==N else [X[:,k],(X[:,k]+X[:,k+1])/2]):
                for c in sc['ell']:
                    g.append(1+margin-((pt[0]-c[0])/c[2])**2-((pt[1]-c[1])/c[3])**2);lo+=[-np.inf];hi+=[0]
        s.lo,s.hi=lo,hi;b=sc['box'];inf=np.inf
        xl=[b[0],b[2],b[4],-.8,-.8,-.8]+[-inf]*6;xu=[b[1],b[3],b[5],.8,.8,.8]+[inf]*6
        s.lbx=xl*(N+1)+[0]*4*N;s.ubx=xu*(N+1)+[1]*4*N
        s.lbx[:12]=[-inf]*12;s.ubx[:12]=[inf]*12
        w=ca.veccat(X,U);nlp=dict(x=w,p=ca.veccat(x0,R),f=J,g=ca.vertcat(*g))
        s.log=[]
        class CB(ca.Callback):
            def __init__(c):
                ca.Callback.__init__(c);c.n=(w.numel(),1,nlp['g'].numel());c.construct('cb',{})
            def get_n_in(c):return ca.nlpsol_n_out()
            def get_n_out(c):return 1
            def get_name_in(c,i):return ca.nlpsol_out(i)
            def get_sparsity_in(c,i):
                n=ca.nlpsol_out(i);return ca.Sparsity.dense(*( (1,1) if n=='f' else (c.n[0],1) if n in('x','lam_x') else (c.n[2],1) if n in('g','lam_g') else (0,0)))
            def eval(c,a):
                s.log.append((np.array(a[0]).ravel()[:12*(N+1)].reshape(N+1,12)[:,:3].copy(),float(a[1])));return [0]
        s.cb=CB();o=dict(print_time=0,iteration_callback=s.cb)
        o.update({'ipopt.print_level':0,'ipopt.sb':'yes','ipopt.max_iter':iters})
        s.S=ca.nlpsol('S','ipopt',nlp,o)
        s.viol=ca.Function('v',[w,nlp['p']],[nlp['g'][s.ng:]])
    def solve(s,x0,ref,Xg,Ug):
        s.log.clear();p=np.r_[x0,np.asarray(ref).ravel()]
        r=s.S(x0=np.r_[np.asarray(Xg).ravel(),np.asarray(Ug).ravel()],p=p,lbx=s.lbx,ubx=s.ubx,lbg=s.lo,ubg=s.hi)
        w=np.array(r['x']).ravel();n=12*(s.N+1);st=s.S.stats()
        return dict(X=w[:n].reshape(-1,12),U=w[n:].reshape(-1,4),J=float(r['f']),ok=st['success'],status=st['return_status'],it=st['iter_count'],viol=float(np.max(s.viol(w,p))),log=list(s.log))
def straight(sc,N,x0=None):
    a=np.array(sc['start'] if x0 is None else x0[:3]);X=np.zeros((N+1,12));X[:,:3]=a+np.linspace(0,1,N+1)[:,None]*(np.array(sc['target'])-a);return X,np.full((N,4),UEQ)
def loop(sc,N=10,T=40,ref=None,**k):
    """Receding horizon; target held as reference unless a timed ref is given."""
    c=NMPC(sc,N,**k);x=np.r_[sc['start'],np.zeros(9)];X,U=straight(sc,N,x);tr=[x];rec=[]
    for i in range(T):
        R=np.tile(sc['target'],(N+1,1)) if ref is None else ref[np.minimum(np.arange(i,i+N+1),len(ref)-1)]
        r=c.solve(x,R,X,U);rec.append(r);x=np.array(F(x,np.clip(r['U'][0],0,1))).ravel();tr.append(x)
        X=np.r_[r['X'][1:],r['X'][-1:]];U=np.r_[r['U'][1:],r['U'][-1:]]
    return np.array(tr),rec
def inside(sc,p):return max(1-((p[0]-c[0])/c[2])**2-((p[1]-c[1])/c[3])**2 for c in sc['ell'])
