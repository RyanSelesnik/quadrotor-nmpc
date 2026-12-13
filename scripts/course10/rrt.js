// Literal port of rrtStar()/rrtSearch() in submission/FunctionTemplate.m, course 10.
const fs=require('fs');
function rng(s){return()=>{s|=0;s=s+0x6D2B79F5|0;let t=Math.imul(s^s>>>15,1|s);t=t+Math.imul(t^t>>>7,61|t)^t;return((t^t>>>14)>>>0)/4294967296}}
const C={start:[.35,.55,-.25],target:[.25,.05,-.25],box:[0,.6,0,.6,-.6],e:{xc:.3,yc:.3,a:1,b:+(process.env.B||.0025),h:-.45}};
const nrm=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]),lp=(a,b,t)=>a.map((v,i)=>v+t*(b[i]-v));
let exact=process.env.EXACT==='1',SP=+(process.env.SP||.01);
function free(p,q,m,zc){const b=C.box,e=C.e,out=(u)=>u[0]<b[0]+m||u[0]>b[1]-m||u[1]<b[2]+m||u[1]>b[3]-m;
 if(out(q)||q[2]<b[4]+m||q[2]>0)return false;
 const n=Math.max(2,Math.ceil(nrm(p,q)/SP));
 for(let i=0;i<=n;i++){const u=lp(p,q,i/n);if(out(u)||u[2]<b[4]+m)return false;
  if(u[2]>=e.h-zc&&((u[0]-e.xc)/e.a)**2+((u[1]-e.yc)/e.b)**2<1+m)return false}
 if(exact){// closed-form: portion of the segment inside the ellipse, then test its height
  const dx=(q[0]-p[0])/e.a,dy=(q[1]-p[1])/e.b,x=(p[0]-e.xc)/e.a,y=(p[1]-e.yc)/e.b,A=dx*dx+dy*dy,B=x*dx+y*dy,D=B*B-A*(x*x+y*y-1-m);
  if(D>0&&A>0){const s=Math.max(0,(-B-Math.sqrt(D))/A),t=Math.min(1,(-B+Math.sqrt(D))/A);if(s<t&&Math.max(lp(p,q,s)[2],lp(p,q,t)[2])>=e.h-zc)return false}}
 return true}
function search(R,N,m,zc){const nodes=[C.start],par=[-1],cost=[0];let gi=-1;const b=C.box,zl=b[4]+m,zh=C.e.h-zc;
 for(let it=0;it<N;it++){const r=R();let q;if(r<.1)q=C.target;else if(r<.35&&zh>zl)q=[b[0]+(b[1]-b[0])*R(),b[2]+(b[3]-b[2])*R(),zl+(zh-zl)*R()];else q=[b[0]+(b[1]-b[0])*R(),b[2]+(b[3]-b[2])*R(),b[4]+(0-b[4])*R()];
  let ni=0,nd=1e9;nodes.forEach((n,i)=>{const d=nrm(n,q);if(d<nd){nd=d;ni=i}});if(nd<1e-10)continue;
  const p=nodes[ni],w=nd>.05?lp(p,q,.05/nd):q;if(!free(p,w,m,zc))continue;
  const near=[];nodes.forEach((n,i)=>{if(nrm(n,w)<.2)near.push(i)});let bp=ni,bc=cost[ni]+nrm(w,p);
  for(const j of near){const c=cost[j]+nrm(w,nodes[j]);if(c<bc&&free(nodes[j],w,m,zc)){bp=j;bc=c}}
  nodes.push(w);par.push(bp);cost.push(bc);const k=nodes.length-1;
  for(const j of near){const c=bc+nrm(nodes[j],w);if(c<cost[j]&&free(w,nodes[j],m,zc)){par[j]=k;cost[j]=c}}
  const g=nrm(w,C.target);if(g<.03&&(gi<0||bc+g<cost[gi])){nodes.push(C.target);par.push(k);cost.push(bc+g);gi=nodes.length-1}}
 return{nodes,par,cost,gi}}
function run(seed,maxIter=10000){const R=rng(seed);let m=.005,zc=.009,s;// full-width wall: passage width 0, so margin clamps to 0.005
 for(let a=1;a<=3;a++){s=search(R,maxIter*a,m,zc);if(s.gi>=0)break}
 if(s.gi<0)return{found:false};let P=[],i=s.gi,g=0;while(i>=0&&g++<1e4){P.unshift(s.nodes[i]);i=s.par[i]}
 const raw=P.slice();i=0;while(i<P.length-2){if(free(P[i],P[i+2],m,zc))P.splice(i+1,1);else i++}
 const o=[P[0]];for(let k=1;k<P.length;k++){const d=nrm(P[k],P[k-1]),n=Math.ceil(d/.05);for(let j=1;j<=n;j++)o.push(lp(P[k-1],P[k],j/n))}
 // where does it cross the wall, and how high?
 let cz=null;for(let k=1;k<o.length;k++)if((o[k-1][1]-.3)*(o[k][1]-.3)<=0&&o[k-1][1]!==o[k][1]){const t=(o[k-1][1]-.3)/(o[k-1][1]-o[k][1]);cz=lp(o[k-1],o[k],t)}
 return{found:true,path:o,raw,len:s.cost[s.gi],cross:cz,n:s.nodes.length,tree:s}}
module.exports={run,C};
if(require.main===module){const K=+process.argv[2]||20,it=+process.argv[3]||10000;let th=0,fail=0,out=[];for(let s=1;s<=K;s++){const r=run(s,it);if(!r.found){fail++;continue}const t=r.cross[2]>-.45;th+=t;out.push([s,t?'THROUGH':'over',+r.cross[2].toFixed(3),+r.len.toFixed(3),r.n])}
 console.log(`exact=${exact} spacing=${SP} thickness=${2*C.e.b} through=${th}/${K} fail=${fail}`);console.log(out.slice(0,8).join(' | '))}
