const {run}=require('./rrt.js');const f=p=>p.map(v=>+v.toFixed(3));
for(const n of [700,900,1200,1600]){const r=run(1,n);if(!r.found)continue;const s=r.tree;
 // the one segment (before resampling) that crosses the wall, with the points the search tested on it
 const raw=r.raw;let seg=null;for(let i=1;i<raw.length;i++)if((raw[i-1][1]-.3)*(raw[i][1]-.3)<=0){const a=raw[i-1],b=raw[i],d=Math.hypot(...a.map((v,k)=>v-b[k])),m=Math.max(2,Math.ceil(d/.01));seg=Array.from({length:m+1},(_,j)=>a.map((v,k)=>+(v+(b[k]-v)*j/m).toFixed(4)))}
 console.log(JSON.stringify({n,nodes:s.nodes.map(f),parents:s.par,path:r.path.map(f),seg}));break}
