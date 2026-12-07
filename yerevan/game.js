/* Live junction simulation on the real lane geometry. Pure logic, no drawing: runs in the page and in node for tests.
   Cars follow each other (IDM car-following), stop at red, and are counted as they cross the stop line. */
var JXS=(function(){
var DT=0.25,LEN=4.6,YEL=3,ALLRED=2;
function rng(seed){var a=seed>>>0;return function(){a|=0;a=a+0x6D2B79F5|0;var t=Math.imul(a^a>>>15,1|a);t=t+Math.imul(t^t>>>7,61|t)^t;return((t^t>>>14)>>>0)/4294967296;};}
function adiff(a,b){return Math.abs((a-b+540)%360-180);}
function poly(flat){var p=[],c=[0];for(var i=0;i<flat.length;i+=2){p.push([flat[i],flat[i+1]]);if(i)c.push(c[c.length-1]+Math.hypot(flat[i]-flat[i-2],flat[i+1]-flat[i-1]));}return {p:p,c:c,L:c[c.length-1]};}
function along(P,d){var c=P.c,p=P.p,n=p.length;if(d<=0)return [p[0][0],p[0][1],Math.atan2(p[1][1]-p[0][1],p[1][0]-p[0][0])];
  for(var i=1;i<n;i++)if(d<=c[i]||i===n-1){var f=Math.min(1,(d-c[i-1])/Math.max(.01,c[i]-c[i-1]));return [p[i-1][0]+(p[i][0]-p[i-1][0])*f,p[i-1][1]+(p[i][1]-p[i-1][1])*f,Math.atan2(p[i][1]-p[i-1][1],p[i][0]-p[i-1][0])];}}
// the same point written into o (a reused [x,y,heading]) instead of a new array: for per-frame loops (less garbage on phones)
function alongT(P,d,o){var c=P.c,p=P.p,n=p.length,i,f;if(d<=0){o[0]=p[0][0];o[1]=p[0][1];o[2]=Math.atan2(p[1][1]-p[0][1],p[1][0]-p[0][0]);return o;}
  for(i=1;i<n;i++)if(d<=c[i]||i===n-1){f=Math.min(1,(d-c[i-1])/Math.max(.01,c[i]-c[i-1]));o[0]=p[i-1][0]+(p[i][0]-p[i-1][0])*f;o[1]=p[i-1][1]+(p[i][1]-p[i-1][1])*f;o[2]=Math.atan2(p[i][1]-p[i-1][1],p[i][0]-p[i-1][0]);return o;}return o;}
function bzAt(P0,P1,P2,t){var m=1-t;return [m*m*P0[0]+2*m*t*P1[0]+t*t*P2[0],m*m*P0[1]+2*m*t*P1[1]+t*t*P2[1]];}
// geometry: arms, real lanes, phases (opposite arms share a green)
function build(J){
  var inn=J.L.inn.map(function(l){var P=poly(l.p);P.a=l.a;P.to=l.to;return P;}),out=J.L.out.map(function(l){var P=poly(l.p);P.a=l.a;return P;});
  var arms=J.arms.map(function(a,i){var lanes=[];inn.forEach(function(l,k){if(l.a===i)lanes.push(k);});
    return {src:i,dir:a.dir,name:a.name,lanes:lanes,hasIn:lanes.length>0&&Math.max(J.flow.am.q[i],J.flow.pm.q[i])>=60,v0:Math.min(50,a.kmh||50)/3.6};});
  var used={},phases=[],n=arms.length;
  for(var i=0;i<n;i++){if(used[i]||!arms[i].hasIn)continue;var g=[i];used[i]=1;
    for(var j=i+1;j<n;j++){if(!used[j]&&arms[j].hasIn&&adiff(arms[i].dir,arms[j].dir)>140){g.push(j);used[j]=1;break;}}phases.push(g);}
  phases.forEach(function(g){g.label=g.map(function(k){return arms[k].name;}).filter(function(x,ix,arr){return arr.indexOf(x)===ix;}).join(' + ');});
  return {arms:arms,inn:inn,out:out,phases:phases,bz:{}};}
function curve(G,li,lo){var key=li+'_'+lo,b=G.bz[key];if(b)return b;var A=G.inn[li],B=G.out[lo],P0=A.p[A.p.length-1],P2=B.p[0],a=along(A,A.L),h=along(B,0),
    ua=[Math.cos(a[2]),Math.sin(a[2])],ub=[Math.cos(h[2]),Math.sin(h[2])],den=ua[0]*ub[1]-ua[1]*ub[0],P1,D=Math.hypot(P2[0]-P0[0],P2[1]-P0[1]);
  if(Math.abs(den)<.25)P1=[(P0[0]+P2[0])/2,(P0[1]+P2[1])/2];
  else{var t=((P2[0]-P0[0])*ub[1]-(P2[1]-P0[1])*ub[0])/den;t=Math.max(0,Math.min(D*1.2,t));P1=[P0[0]+ua[0]*t,P0[1]+ua[1]*t];}
  var L=0,pr=P0;for(var i=1;i<=8;i++){var q=bzAt(P0,P1,P2,i/8);L+=Math.hypot(q[0]-pr[0],q[1]-pr[1]);pr=q;}
  return G.bz[key]={P0:P0,P1:P1,P2:P2,L:Math.max(1,L)};}
// where a car is: [x,y,heading]
function place(G,c){
  if(!c.crossed)return along(G.inn[c.li],c.s);
  if(c.past<c.bz.L){var t=c.past/c.bz.L,a=bzAt(c.bz.P0,c.bz.P1,c.bz.P2,t),b=bzAt(c.bz.P0,c.bz.P1,c.bz.P2,Math.min(1,t+.06));return [a[0],a[1],Math.atan2(b[1]-a[1],b[0]-a[0])];}
  return along(G.out[c.lo],c.past-c.bz.L);}

function make(J,per,opt){opt=opt||{};var G=opt.G||build(J),F=opt.flow||J.flow[per],n=G.arms.length;
  var S={G:G,t:0,demand:opt.demand||1,smart:!!opt.smart,greens:(opt.greens||G.phases.map(function(){return 40;})).slice(),ph:0,stage:'g',st:0,out:[],
    nCross:0,sumDelay:0,maxQ:0,queue:0,recent:[],colors:opt.colors||6,_r:rng(opt.seed||11)};
  S.arms=G.arms.map(function(A,i){var tw=G.arms.map(function(B,j){return B.src===A.src?0:(F.turn[A.src][B.src]||0);}),ok=tw.map(function(w,j){return G.arms[i].lanes.some(function(li){return G.inn[li].to.some(function(x){return x[0]===j;});})?w:0;}),s=ok.reduce(function(x,y){return x+y;},0);
    if(s<=0){ok=G.arms.map(function(B,j){return G.arms[i].lanes.some(function(li){return G.inn[li].to.some(function(x){return x[0]===j;});})?1:0;});s=ok.reduce(function(x,y){return x+y;},0)||1;}
    return {q:A.hasIn?F.q[A.src]:0,turn:ok.map(function(x){return x/s;}),lanes:A.hasIn?A.lanes.map(function(li){return {li:li,cars:[],gone:null};}):[],backlog:[],sig:'r'};});
  setSig(S);return S;}
function setSig(S){var cur=S.G.phases[S.ph];S.arms.forEach(function(a,i){a.sig=cur.indexOf(i)>=0?(S.stage==='g'?'g':S.stage==='y'?'y':'r'):'r';});}
function demandNear(S,ph,dist){var g=S.G.phases[ph];for(var x=0;x<g.length;x++){var a=S.arms[g[x]];if(a.backlog.length)return true;for(var k=0;k<a.lanes.length;k++){var c=a.lanes[k].cars[0];if(c&&S.G.inn[a.lanes[k].li].L-c.s<dist)return true;}}return false;}
function control(S){S.st+=DT;var np=S.G.phases.length;
  if(S.stage==='g'){var end;
    if(S.smart){var others=false;for(var p=1;p<np;p++)if(demandNear(S,(S.ph+p)%np,90))others=true;
      end=others&&S.st>=7&&(!demandNear(S,S.ph,38)||S.st>=75);}
    else end=S.st>=S.greens[S.ph];
    if(end&&np>1){S.stage='y';S.st=0;}}
  else if(S.stage==='y'){if(S.st>=YEL){S.stage='ar';S.st=0;}}
  else if(S.st>=ALLRED){var nx=(S.ph+1)%np;
    if(S.smart){for(var k=0;k<np;k++){var c=(S.ph+1+k)%np;if(demandNear(S,c,90)){nx=c;break;}}}
    S.ph=nx;S.stage='g';S.st=0;}
  setSig(S);}
function idm(v,v0,gap,dv){var s0=2,T=1.35,a=1.9,b=2.4,ss=s0+Math.max(0,v*T+v*dv/(2*Math.sqrt(a*b))),r=gap<1e8?ss/Math.max(gap,.3):0;return Math.max(-7,a*(1-Math.pow(v/v0,4)-r*r));}
function step(S,rand){var G=S.G;rand=rand||S._r;control(S);S.t+=DT;var q=0;
  S.arms.forEach(function(a,i){var A=G.arms[i];if(!a.lanes.length)return;
    if(rand()<a.q*S.demand/3600*DT)a.backlog.push(S.t);
    var tries=0;while(a.backlog.length&&tries++<3){var r=rand(),to=0,acc=0;for(var j=0;j<a.turn.length;j++){acc+=a.turn[j];if(r<=acc){to=j;break;}}
      var best=null,bn=1e9,bl=-1;a.lanes.forEach(function(ln){var P=G.inn[ln.li],t2=null;for(var x=0;x<P.to.length;x++)if(P.to[x][0]===to){t2=P.to[x][1];break;}
        if(t2===null)return;var last=ln.cars[ln.cars.length-1];if(last&&last.s<LEN+3)return;if(ln.cars.length<bn){bn=ln.cars.length;best=ln;bl=t2;}});
      if(!best)break;var last=best.cars[best.cars.length-1];
      best.cars.push({arm:i,li:best.li,lo:bl,to:to,s:0,v:last?Math.min(A.v0,last.v+2):A.v0,t0:a.backlog.shift(),col:Math.floor(rand()*S.colors),crossed:false,past:0,bz:curve(G,best.li,bl)});}
    a.lanes.forEach(function(ln){var cars=ln.cars,g=ln.gone,SL=G.inn[ln.li].L;
      for(var x=0;x<cars.length;x++){var c=cars[x],gap=1e9,dv=0;
        if(x>0){gap=cars[x-1].s-c.s-LEN;dv=c.v-cars[x-1].v;}
        else{if(g&&g.past<LEN+14&&!g.done){gap=SL+g.past-c.s-LEN;dv=c.v-g.v;}
          var d=SL-c.s-.6,stop=a.sig==='r'||(a.sig==='y'&&c.v*c.v/(2*3.2)<d);
          if(stop&&d<gap){gap=Math.max(.05,d);dv=c.v;}}
        c.v=Math.max(0,c.v+idm(c.v,A.v0,gap,dv)*DT);c.s+=c.v*DT;if(c.v<1.5)q++;}
      while(cars.length&&cars[0].s>=SL){var c0=cars.shift();c0.crossed=true;c0.past=c0.s-SL;ln.gone=c0;S.out.push(c0);var dl=Math.max(0,S.t-c0.t0-SL/A.v0);S.nCross++;S.sumDelay+=dl;S.recent.push([S.t,dl]);}});
    q+=a.backlog.length;});
  for(var z=S.out.length-1;z>=0;z--){var c=S.out[z],v0=G.arms[c.to].v0;c.v=Math.min(v0,c.v+1.6*DT);c.past+=c.v*DT;if(c.past>c.bz.L+G.out[c.lo].L){c.done=true;S.out.splice(z,1);}}
  S.queue=q;if(q>S.maxQ)S.maxQ=q;while(S.recent.length&&S.recent[0][0]<S.t-180)S.recent.shift();}
function live(S){var n=S.recent.length,s=0;for(var i=0;i<n;i++)s+=S.recent[i][1];return {wait:n?s/n:0,queue:S.queue||0,perHour:Math.round(n*20)};}
// 15 simulated minutes after a 3-minute warm-up; cars still waiting at the end count with the delay they already have
function test(J,per,o){o=o||{};var S=make(J,per,{greens:o.greens,smart:o.smart,demand:o.demand,G:o.G,flow:o.flow}),r=rng(o.seed||2026),warm=180,dur=900;
  for(var i=0;i<warm/DT;i++)step(S,r);var n0=S.nCross,d0=S.sumDelay;S.maxQ=0;for(i=0;i<dur/DT;i++)step(S,r);
  var n=S.nCross-n0,d=S.sumDelay-d0;S.arms.forEach(function(a,ix){var v0=S.G.arms[ix].v0;a.lanes.forEach(function(ln){ln.cars.forEach(function(c){n++;d+=Math.max(0,S.t-c.t0-c.s/v0);});});a.backlog.forEach(function(t0){n++;d+=S.t-t0;});});
  return {wait:n?d/n:0,maxQ:S.maxQ,perHour:Math.round((S.nCross-n0)*3600/dur)};}
return {build:build,make:make,step:step,live:live,test:test,place:place,along:along,alongT:alongT,DT:DT,LEN:LEN};
})();
if(typeof module!=='undefined')module.exports=JXS;

;

(function(){
const D=JSON.parse(document.getElementById('data').textContent);Object.values(D.periods||{}).forEach(P=>P.scen.forEach(s=>{if(s.speeds===undefined){s.speeds=P.scen[0].speeds;s.flows=P.scen[0].flows;}}));
const NT=D.nt, B36='0123456789abcdefghijklmnopqrstuvwxyz', $=id=>document.getElementById(id);
const reduce=window.matchMedia('(prefers-reduced-motion: reduce)').matches;
let per='am', cur=0, t=5, playing=!reduce, compare=false, peek=false, sel=-1, is3d=true, touched=false, chapter='problem', labPick=-1, introP=reduce?1:0;
const P=()=>D.periods[per], S=i=>P().scen[i], base=()=>P().scen[0].stats, scn=()=>peek?0:cur;
const idx=id=>P().scen.findIndex(s=>s.id===id);
const hex=h=>[parseInt(h.slice(1,3),16),parseInt(h.slice(3,5),16),parseInt(h.slice(5,7),16)];
const TC=['#ff2e63','#ff7d3b','#ffc857','#bfe3a0','#59dccf'].map(hex), CC=[hex('#ff7d3b'),[86,74,92],hex('#59dccf')];
const digit=(sp,k,tt)=>{const c=sp.charCodeAt(k*NT+tt);return c===45?-1:c-48;};
const flowOf=(i,k)=>{const f=S(i).flows;return (B36.indexOf(f[k*2])*36+B36.indexOf(f[k*2+1]))*10;};
const cmpOn=()=>compare&&cur>0&&!peek;
function bucketOf(k){const v=digit(S(scn()).speeds,k,t);if(v<0)return -1;
  if(cmpOn()){const b=digit(S(0).speeds,k,t);if(b<0)return 2;const d=v-b;return d>=2?2:d<=-2?0:1;}
  return v>=8?4:v>=6?3:v>=4?2:v>=2?1:0;}
const colorOf=k=>{const b=bucketOf(k);if(b<0)return [0,0,0,0];return cmpOn()?CC[b]:TC[b];};

// geometry in metres, y up
let cx=0,cy=0,n=0;D.districts.forEach(d=>{if(d.name==='Nubarashen')return;cx+=d.c[0];cy+=-d.c[1];n++;});cx/=n;cy/=n;
const roads=D.roads.map((r,k)=>{const a=r[1],p=[];let L=0;for(let i=0;i<a.length;i+=2){p.push([a[i],-a[i+1]]);if(i)L+=Math.hypot(a[i]-a[i-2],a[i+1]-a[i-1]);}return {k,c:r[0],p,L};});
const byClass=[0,1,2,3].map(c=>roads.filter(r=>r.c===c));
const minor=D.minor.map(a=>{const p=[];for(let i=0;i<a.length;i+=2)p.push([a[i],-a[i+1]]);return p;});
const dists=D.districts.map(d=>{const p=[];for(let i=0;i<d.ring.length;i+=2)p.push([d.ring[i],-d.ring[i+1]]);return {name:d.name,p,c:[d.c[0],-d.c[1],60]};});
const kentron=dists.find(d=>d.name==='Kentron');
const WID=[26,20,15,10], SMALL=new Set(['Nork-Marash','Kanaker-Zeytun','Davtashen','Avan','Nubarashen','Arabkir']);
const walls=[];roads.forEach(r=>{if(r.c===3)return;const w=WID[r.c]*.9;for(let i=0;i+1<r.p.length;i++){const a=r.p[i],b=r.p[i+1],dx=b[0]-a[0],dy=b[1]-a[1],l=Math.hypot(dx,dy);if(l<8)continue;const nx=-dy/l*w/2,ny=dx/l*w/2;walls.push({k:r.k,poly:[[a[0]+nx,a[1]+ny],[b[0]+nx,b[1]+ny],[b[0]-nx,b[1]-ny],[a[0]-nx,a[1]-ny]]});}});
function wallH(k){if(introP<1)return 0;const v=digit(S(scn()).speeds,k,t);if(v<0||v>=6)return 0;return (6-v)/6*(120+Math.sqrt(flowOf(scn(),k))*14);}
// roads whose midpoint lies inside Kentron, for the centre-speed check
function inside(pt,poly){let c=false;for(let i=0,j=poly.length-1;i<poly.length;j=i++){const a=poly[i],b=poly[j];if((a[1]>pt[1])!==(b[1]>pt[1])&&pt[0]<(b[0]-a[0])*(pt[1]-a[1])/(b[1]-a[1])+a[0])c=!c;}return c;}
const kRoads=kentron?roads.filter(r=>inside(r.p[r.p.length>>1],kentron.p)).map(r=>r.k):[];
function centreSpeed(p){const s=D.periods[p].scen[0];let worst=99;for(let tt=0;tt<NT;tt++){let nu=0,de=0;for(const k of kRoads){const v=digit(s.speeds,k,tt);if(v<0)continue;const f=(B36.indexOf(s.flows[k*2])*36+B36.indexOf(s.flows[k*2+1]))*10;nu+=f;de+=f/Math.max(3,(v+.5)/10*D.ff[k]);}if(de&&nu/de<worst)worst=nu/de;}return Math.round(worst);}

const LOOP=24, VIS=55;
function buildTrips(){const out=[],i0=scn();for(const r of roads){if(r.c===3&&r.L<220)continue;const v=digit(S(i0).speeds,r.k,t);if(v<0)continue;const kmh=Math.max(4,(v+.5)/10*D.ff[r.k]);const sp=kmh/3.6*VIS;const dur=r.L/sp;
    const f=flowOf(i0,r.k);if(f<60)continue;const gap=Math.max(1.6,Math.min(12,2600/f*(r.c===3?2:1)));const ph=(r.k*0.6180339)%1*gap;
    for(let s=-dur+ph;s<LOOP;s+=gap){const ts=[];let d=0;for(let i=0;i<r.p.length;i++){if(i)d+=Math.hypot(r.p[i][0]-r.p[i-1][0],r.p[i][1]-r.p[i-1][1]);ts.push(s+d/sp);}out.push({p:r.p,ts,k:r.k});}}
  return out;}

const {Deck,OrbitView,PathLayer,SolidPolygonLayer,TripsLayer,TextLayer,COORDINATE_SYSTEM}=window.deck||{};
const SLAB=320, UP=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,SLAB,1], UP2=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,SLAB+3,1];
let deckgl=null, trips=[], tripKey='', dataKey=0, now=0;
const fitZoom=()=>{const el=$('deck');return Math.log2(Math.min(el.clientWidth,el.clientHeight*1.25)/13500);};
let view={target:[cx,cy,SLAB],rotationX:90,rotationOrbit:0,zoom:-7,minZoom:-7.4,maxZoom:3,minRotationX:8,maxRotationX:90};
function cityLayers(){const key=per+scn()+':'+t+':'+cmpOn()+':'+(introP>=1);if(key!==tripKey){tripKey=key;trips=introP>=1?buildTrips():[];dataKey++;}
  const on=cmpOn(), cart=COORDINATE_SYSTEM.CARTESIAN, tr={getFillColor:500,getElevation:800,getColor:500}, flat={depthTest:false};
  const L=[
    new SolidPolygonLayer({id:'slab',data:dists,getPolygon:d=>d.p,extruded:true,getElevation:SLAB,getFillColor:[226,210,170],coordinateSystem:cart,material:{ambient:.62,diffuse:.45,shininess:20,specularColor:[40,40,30]}}),
    new PathLayer({id:'distline',data:dists,getPath:d=>d.p.concat([d.p[0]]),getColor:[150,120,80,140],getWidth:18,widthMinPixels:.7,coordinateSystem:cart,modelMatrix:UP,parameters:flat}),
    new PathLayer({id:'minor',data:minor,getPath:d=>d,getColor:[108,116,130,introP>=1?235:0],getWidth:6,widthMinPixels:.4,coordinateSystem:cart,modelMatrix:UP,parameters:flat,updateTriggers:{getColor:introP>=1},transitions:{getColor:900}})];
  byClass.forEach((rs,c)=>L.push(new PathLayer({id:'roads'+c,data:rs,getPath:d=>d.p,getColor:d=>{const q=colorOf(d.k);return q.length===4?q:[q[0],q[1],q[2],240];},getWidth:WID[c],widthMinPixels:1,capRounded:true,jointRounded:true,pickable:true,coordinateSystem:cart,modelMatrix:UP,
    opacity:Math.max(0,Math.min(1,introP*4.4-c)),updateTriggers:{getColor:dataKey},transitions:{getColor:500},parameters:flat})));
  L.push(
    new SolidPolygonLayer({id:'walls',data:walls,getPolygon:d=>d.poly,extruded:true,visible:is3d&&!on,getElevation:d=>wallH(d.k),getFillColor:d=>{const q=colorOf(d.k);return [q[0],q[1],q[2],220];},coordinateSystem:cart,modelMatrix:UP2,
      updateTriggers:{getElevation:dataKey,getFillColor:dataKey},transitions:reduce?{}:tr,material:{ambient:.55,diffuse:.6,shininess:24,specularColor:[255,255,255]}}),
    new TripsLayer({id:'trips',data:trips,visible:!on&&!reduce,getPath:d=>d.p,getTimestamps:d=>d.ts,getColor:d=>{const q=colorOf(d.k);return [Math.min(255,q[0]+90),Math.min(255,q[1]+90),Math.min(255,q[2]+90)];},
      getWidth:9,widthMinPixels:1.6,fadeTrail:true,trailLength:1.1,currentTime:now,capRounded:true,jointRounded:true,coordinateSystem:cart,modelMatrix:UP,updateTriggers:{getColor:dataKey},parameters:{depthTest:false,blendFunc:[770,1]}}),
    new PathLayer({id:'sel',data:sel>=0?[roads[sel]]:[],getPath:d=>d.p,getColor:[255,255,255,255],getWidth:40,widthMinPixels:4,capRounded:true,coordinateSystem:cart,modelMatrix:UP,parameters:flat}),
    new TextLayer({id:'labels',data:introP>=1?dists.filter(d=>view.zoom>fitZoom()+.7||!SMALL.has(d.name)):[],getPosition:d=>d.c,getText:d=>d.name,getSize:11.5,getColor:[246,237,230,220],fontFamily:'Instrument Sans, system-ui, sans-serif',fontWeight:600,background:true,getBackgroundColor:[21,17,26,170],backgroundPadding:[5,2],coordinateSystem:cart,modelMatrix:UP,parameters:flat}));
  return L;}
function render(){if(deckgl)deckgl.setProps({layers:layers()});}
let cam=null;
function setView(v,ms){if(!deckgl)return;if(ms&&!reduce){cam={from:Object.assign({},view),to:v,t0:performance.now(),ms};return;}cam=null;view=Object.assign({},view,v);deckgl.setProps({viewState:Object.assign({},view)});}
function camStep(ts){if(!cam)return false;const u=Math.min(1,(ts-cam.t0)/cam.ms),e=u<.5?4*u*u*u:1-Math.pow(-2*u+2,3)/2;const nv={};
  for(const k in cam.to){const a=cam.from[k],b=cam.to[k];nv[k]=Array.isArray(b)?b.map((x,i)=>a[i]+(x-a[i])*e):a+(b-a)*e;}
  view=Object.assign({},view,nv);deckgl.setProps({viewState:Object.assign({},view)});if(u>=1)cam=null;return true;}
const fail=()=>{$('fallback').style.display='flex';$('boot').style.opacity=0;};
function start3d(){if(!Deck){fail();return;}
  try{deckgl=new Deck({parent:$('deck'),views:new OrbitView({orbitAxis:'Z',fovy:38}),viewState:view,controller:{touchRotate:true,dragMode:'pan',inertia:300},pickingRadius:14,
    onViewStateChange:({viewState,interactionState})=>{if(interactionState&&(interactionState.isDragging||interactionState.isZooming||interactionState.isRotating||interactionState.isPanning)){touched=true;cam=null;}if(cam)return;view=viewState;deckgl.setProps({viewState});},
    onClick:info=>{if(info&&info.layer&&info.layer.id==='pins'&&info.object){openJx(JX.indexOf(info.object));return;}if(mode==='jx')return;sel=(info&&info.layer&&info.layer.id.indexOf('roads')===0&&info.object)?info.object.k:-1;showTip();render();},
    getCursor:({isDragging})=>isDragging?'grabbing':'grab',layers:layers(),onError:fail});
    const z=fitZoom();
    if(reduce){setView(shot('problem'));$('boot').style.opacity=0;}else{setView({rotationX:90,rotationOrbit:24,zoom:z-1.1});setView(shot('problem'),3200);}
  }catch(e){fail();}}
// one camera position per chapter of the pitch
function shot(ch){const z=fitZoom(),c=[cx,cy,SLAB],kc=kentron?[kentron.c[0],kentron.c[1],SLAB]:c;
  return {problem:{target:c,rotationX:34,rotationOrbit:-24,zoom:z-.2},model:{target:c,rotationX:90,rotationOrbit:0,zoom:z-.05},lab:{target:c,rotationX:40,rotationOrbit:16,zoom:z+.05},
    find:{target:c,rotationX:30,rotationOrbit:38,zoom:z+.1},city:{target:kc,rotationX:44,rotationOrbit:-12,zoom:z+1.25},limits:{target:c,rotationX:58,rotationOrbit:-40,zoom:z-.35}}[ch];}

let last=0,acc=0,t0=0;
function frame0(ts){if(!t0)t0=ts;const dt=Math.min(80,ts-last||16);last=ts;
  if(introP<1){introP=Math.min(1,(ts-t0)/2600);if(introP>=1)$('boot').style.opacity=0;}
  if(playing&&introP>=1){acc+=dt;if(acc>1700){acc=0;setTime((t+1)%NT);}}
  if(deckgl&&!reduce){now=(now+dt/1000)%LOOP;
    if(!camStep(ts)&&!touched&&is3d&&introP>=1&&chapter!=='model'){view=Object.assign({},view,{rotationOrbit:view.rotationOrbit+dt*0.0016});deckgl.setProps({viewState:Object.assign({},view)});}
    render();}
  requestAnimationFrame(frame);}

function esc(s){return String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));}
const num=x=>x.toLocaleString('en-US'), r100=v=>num(Math.round(v/100)*100);
const kmhOf=(i,k)=>{const v=digit(S(i).speeds,k,t);return v<0?null:Math.max(3,Math.round(Math.min(1,(v+.5)/10)*D.ff[k]));};
function showTip(){const tip=$('tip');if(sel<0||digit(S(scn()).speeds,sel,t)<0){tip.style.display='none';return;}
  const k=sel,name=D.names[D.nameOf[k]]||'Unnamed road';
  let h='<b>'+esc(name)+'</b>'+P().times[t]+': about '+kmhOf(scn(),k)+' km/h (limit '+D.ff[k]+'). Busiest hour: about '+num(flowOf(scn(),k))+' cars.';
  if(scn()>0){const bv=kmhOf(0,k);h+=bv!==null?'<br>Today: about '+bv+' km/h, '+num(flowOf(0,k))+' cars.':'<br>This road does not exist today.';}
  $('tipBody').innerHTML=h;tip.style.display='block';}
$('tipX').onclick=()=>{sel=-1;showTip();render();};

const slider=$('time'),clock=$('clock'),playBtn=$('play');slider.max=NT-1;
function setTime(v){t=v;slider.value=v;clock.textContent=P().times[v];if(sel>=0)showTip();render();}
slider.addEventListener('input',()=>{playing=false;playBtn.textContent='▶';setTime(+slider.value);});
playBtn.onclick=()=>{playing=!playing;playBtn.textContent=playing?'❚❚':'▶';};
if(!playing)playBtn.textContent='▶';

const pct=(a,b)=>b?Math.round((a-b)/b*100):0;
const fmtPct=v=>(v>0?'+':v<0?'−':'')+Math.abs(v)+'%';
function delta(v,low){if(!v)return '<span class="delta flat">same as today</span>';const good=low?v<0:v>0;return '<span class="delta '+(good?'good':'bad')+'">'+fmtPct(v)+' vs today</span>';}
// numbers count up to their new value
const shown={};
function tween(el,key,to,fmt){if(!el)return;const from=(key in shown)?shown[key]:to;shown[key]=to;if(reduce||from===to){el.textContent=fmt(to);return;}const s0=performance.now(),dur=700;
  (function step(ts){const u=Math.min(1,(ts-s0)/dur),e=1-Math.pow(1-u,3);el.textContent=fmt(from+(to-from)*e);if(u<1&&shown[key]===to)requestAnimationFrame(step);})(s0);}

function renderScale(){const on=cmpOn(),g=on?'linear-gradient(90deg,#ff7d3b,#564a5c,#59dccf)':'linear-gradient(90deg,#ff2e63,#ff7d3b,#ffc857,#bfe3a0,#59dccf)';
  $('scale').innerHTML='<div class="bar" style="background:'+g+'"></div><div><span>'+(on?'Slower':'Standstill')+'</span><span>'+(on?'Faster':'Free')+'</span></div>';
  const c=$('cmp'),p=$('peek');c.disabled=p.disabled=cur===0;c.setAttribute('aria-pressed',compare&&cur>0);
  $('clockScen').textContent=peek?'Today':D.text[cur].short;}

function renderHero(){const b=base(),am=per==='am';$('hPer').textContent=am?'morning':'evening';$('hSpan').textContent=am?'07:00 and 10:00':'17:00 and 20:00';
  tween($('hHours'),'hh',b.peopleHours,r100);tween($('f1'),'f1',b.cars,r100);tween($('f2'),'f2',b.kmh,v=>v.toFixed(1)+' km/h');tween($('f3'),'f3',b.lostMin,v=>v.toFixed(1)+' min');
  $('tlabel').textContent=P().times[0]+'–'+P().times[NT-1];}

function detailHTML(){const tx=D.text[cur],st=S(cur).stats,b=base(),isBase=cur===0;
  const tiles=[['Driver: lost per trip',st.lostMin,v=>v.toFixed(1)+' min',pct(st.lostMin,b.lostMin),true],['Bus passenger: 5 km ride',st.busMin,v=>v.toFixed(1)+' min',pct(st.busMin,b.busMin),true],
    ['Average car speed',st.kmh,v=>v.toFixed(1)+' km/h',pct(st.kmh,b.kmh),false],['Car trips in the rush',st.cars,r100,pct(st.cars,b.cars),true]];
  let h='<div class="big" id="tvM"></div><div class="bigl">hours lost by everyone in one '+(per==='am'?'morning':'evening')+' rush</div>'+(isBase?'<span class="delta flat">This is the reference every fix is measured against.</span>':delta(pct(st.peopleHours,b.peopleHours),true))+'<div class="tiles">';
  tiles.forEach((x,i)=>{h+='<div class="tile"><b id="tv'+i+'"></b><span>'+x[0]+'</span>'+(isBase?'':delta(x[3],x[4]))+'</div>';});
  h+='</div><dl><div><dt>What the model changes</dt><dd>'+esc(tx.what)+'</dd></div>';
  if(tx.assume)h+='<div><dt>Assumption</dt><dd>'+esc(tx.assume)+'</dd></div>';
  if(tx.src&&tx.src.length)h+='<div><dt>Measured elsewhere</dt><dd>'+tx.src.map(x=>'<a href="'+esc(x.u)+'" target="_blank" rel="noopener">'+esc(x.t)+'</a>').join(', ')+'</dd></div>';
  if(st.unfinishedPct>3)h+='<div><dt>Note</dt><dd>'+st.unfinishedPct+'% of cars were still on the road when the run ended, so the real delay is higher than shown.</dd></div>';
  return {h:h+'</dl>',tiles,main:st.peopleHours};}

function renderRank(){const rank=$('rank');rank.innerHTML='';const b0=base();
  $('rankNote').textContent='Ranked by the change in hours lost by everyone in the '+(per==='am'?'morning':'evening')+' rush, against today. Left of the centre line means less time lost.';
  const rows=D.text.map((s,i)=>({i,s,st:S(i).stats})).filter(r=>r.i>0).map(r=>Object.assign(r,{v:pct(r.st.peopleHours,b0.peopleHours)})).sort((a,b)=>a.v-b.v);
  rows.unshift({i:0,s:D.text[0],st:b0,v:0});
  const mx=Math.max(10,...rows.map(r=>Math.abs(r.v)));const bars=[];let after=null;
  rows.forEach(r=>{const b=document.createElement('button');b.className='row';b.type='button';b.setAttribute('aria-pressed',r.i===cur);const good=r.v<0;
    b.innerHTML='<span class="nm">'+esc(r.s.name)+'<small>'+(r.i?esc(r.s.from)+'. Drivers '+fmtPct(pct(r.st.lostMin,b0.lostMin))+', bus ride '+fmtPct(pct(r.st.busMin,b0.busMin)):'The reference case')+'</small></span><span class="pc" style="color:var(--'+(r.v===0?'muted':good?'good':'bad')+')">'+(r.i?fmtPct(r.v):r100(b0.peopleHours)+' h')+'</span>'+(r.i?'<span class="bar"><i style="'+(good?'right:50%':'left:50%')+';background:var(--'+(good?'good':'bad')+')"></i></span>':'');
    b.onclick=()=>{labPick=r.i;select(r.i);};rank.appendChild(b);if(r.i)bars.push([b.querySelector('i'),Math.abs(r.v)/mx*50]);if(r.i===cur)after=b;});
  if(after){const d=document.createElement('div');d.id='detail';const x=detailHTML();d.innerHTML=x.h;after.after(d);
    tween($('tvM'),'tM',x.main,r100);x.tiles.forEach((y,i)=>tween($('tv'+i),'t'+i,y[1],y[2]));}
  requestAnimationFrame(()=>requestAnimationFrame(()=>bars.forEach(x=>x[0].style.width=x[1]+'%')));}

function renderFind(){const b0=base(),v=id=>pct(S(idx(id)).stats.peopleHours,b0.peopleHours),nm=id=>D.text[idx(id)].name;
  const singles=P().scen.map((s,i)=>({i,id:s.id,v:pct(s.stats.peopleHours,b0.peopleHours)})).filter(r=>r.i>0&&r.id!=='package'&&r.id!=='growth').sort((a,b)=>a.v-b.v);
  const best=singles[0],bl=v('buslane'),pk=v('package'),gr=v('growth'),nr=v('newroad');
  const items=[
    [best.id,'Fewer cars in the centre does the most.',esc(D.text[best.i].name)+' changes hours lost by '+fmtPct(best.v)+', the largest effect of any single fix. Signals, staggered hours and the new road each stay between '+fmtPct(Math.min(v('signals'),v('stagger'),nr))+' and '+fmtPct(Math.max(v('signals'),v('stagger'),nr))+'.'],
    ['buslane','Bus lanes alone make it '+(bl>0?'worse':'better')+'. With limits on cars they work.','Taking a lane from cars on the main corridors changes hours lost by '+fmtPct(bl)+' when nothing else changes. Together with a charge, paid parking and smart signals the result is '+fmtPct(pk)+', and the bus ride gets shorter.'],
    ['growth','Doing nothing is the most expensive option.','If car trips keep growing for five years with no action, hours lost change by '+fmtPct(gr)+'. '+(gr>50?'The same roads carry about a fifth more cars and stop coping.':'')]];
  $('find').innerHTML=items.map(x=>'<article><h3>'+x[1]+'</h3><p>'+x[2]+'</p><button type="button" class="show" data-id="'+x[0]+'">Show '+esc(D.text[idx(x[0])].short)+' on the model</button></article>').join('');
  $('find').querySelectorAll('.show').forEach(b=>b.onclick=()=>{labPick=idx(b.dataset.id);select(labPick);});}

const SRC={sp:'https://am.sputniknews.ru/20260629/chto-predlozhil-mer-erevana-dlya-razgruzki-dorozhnogo-trafika-v-tsentre-stolitsy-103964799.html',nt:'https://nt.am/en/news/364074/',ap1:'https://armenpress.am/en/article/1266951',ap2:'https://armenpress.am/en/article/1265861',ap3:'https://armenpress.am/en/article/1259927',ap4:'https://armenpress.am/en/article/1263778',ap5:'https://armenpress.am/en/article/1252836',rd:'https://radar.am/en/news/reportage-2788426354/'};
function renderCity(){const b0=base(),v=id=>fmtPct(pct(S(idx(id)).stats.peopleHours,b0.peopleHours)),am=centreSpeed('am'),pm=centreSpeed('pm');
  const grow=pct(S(idx('growth')).stats.cars,b0.cars);
  const rows=[
    ['Cars in the centre move at 10–20 km/h at peak hours.','Mayor Avinyan, from a city study, June 2026',SRC.sp,
      'The model gives about '+am+' km/h on Kentron main roads at the worst point of the morning and '+pm+' km/h in the evening. '+(am>20?'The morning is faster than the city\'s figure, so the model understates today\'s morning jams in the centre and needs more car demand there. ':'')+(pm<=20?'The evening sits inside the city\'s range.':'')],
    ['Bus lanes and limits on cars have to come together.','Mayor Avinyan, June 2026: buses cannot keep a timetable without restrictions on cars',SRC.ap5,
      'The model agrees. Bus lanes alone: '+v('buslane')+' hours lost. Bus lanes with a charge, paid parking and smart signals: '+v('package')+'.'],
    ['The Arshakunyats–Isakov road will help to some extent but will not solve congestion.','Mayor Avinyan, November 2026',SRC.ap2,
      'The model agrees: '+v('newroad')+' hours lost in the '+(per==='am'?'morning':'evening')+', inside its noise band.'],
    ['About 20,000 cars were registered in Yerevan in the first ten months of 2026, and another 30,000 are expected next year if nothing changes.','Mayor Avinyan, 30 November 2026',SRC.ap1,
      'The model\'s no-action case adds '+grow+'% more car trips over five years and gets '+v('growth')+' hours lost. The city\'s own growth figures are steeper than that assumption.'],
    ['600,000 paid rides are recorded on public transport every day.','Mayor Avinyan, 2026',SRC.ap3,
      'The model assumes 110,000 bus and trolleybus passengers in one three-hour rush, about 18% of that daily total.'],
    ['Of 100 junctions studied, 85% of jams start when a car enters on the last seconds of green and blocks the junction.','Mayor Avinyan, Traffic Management Center analysis, November 2026',SRC.rd,
      'Not in the model yet. Blocked junctions and crashes are the next behaviour to add; the smart-signals case ('+v('signals')+') only retimes lights.'],
    ['35% of car trips in the centre are only 2 km long. 20% of people in the neighbouring provinces come to Yerevan every working day.','Mayor Avinyan, June and November 2026',SRC.nt,
      'Both are numbers the model should be tuned to. Short centre trips are the ones a charge or paid parking removes first.']];
  $('city').innerHTML=rows.map(r=>'<div class="pair"><div class="c">'+r[0]+'</div><div class="w">'+r[1]+'. <a href="'+r[2]+'" target="_blank" rel="noopener">Source</a></div><div class="m">'+r[3]+'</div></div>').join('');}

function refresh(){renderHero();renderRank();renderFind();renderCity();renderScale();clock.textContent=P().times[t];if(sel>=0)showTip();render();}
function select(i){cur=i;if(i===0)compare=false;renderRank();renderScale();if(sel>=0)showTip();render();}
$('cmp').onclick=()=>{if(cur===0)return;compare=!compare;renderScale();render();};
// hold to flip the model back to today, release to return
const pk=$('peek');function setPeek(v){if(cur===0||peek===v)return;peek=v;pk.classList.toggle('down',v);renderScale();if(sel>=0)showTip();render();}
pk.addEventListener('pointerdown',e=>{e.preventDefault();setPeek(true);});['pointerup','pointerleave','pointercancel','blur'].forEach(ev=>pk.addEventListener(ev,()=>setPeek(false)));
pk.addEventListener('keydown',e=>{if(e.key===' '||e.key==='Enter'){e.preventDefault();setPeek(true);}});pk.addEventListener('keyup',()=>setPeek(false));pk.addEventListener('contextmenu',e=>e.preventDefault());
function setPer(p){per=p;$('pAm').setAttribute('aria-pressed',p==='am');$('pPm').setAttribute('aria-pressed',p==='pm');refresh();}
$('pAm').onclick=()=>setPer('am');$('pPm').onclick=()=>setPer('pm');
$('b3d').onclick=e=>{is3d=!is3d;e.currentTarget.textContent=is3d?'3D':'2D';e.currentTarget.setAttribute('aria-pressed',is3d);if(deckgl){touched=!is3d||touched;setView(is3d?{rotationX:38}:{rotationX:90,rotationOrbit:0},900);render();}};

// the pitch drives the model: each chapter sets what the model shows and where the camera sits
const chs=[].slice.call(document.querySelectorAll('.ch')), order=chs.map(c=>c.dataset.ch), wide=window.matchMedia('(min-width:900px),(orientation:landscape)');
function enter(ch){if(ch===chapter)return;chapter=ch;[].forEach.call($('rail').children,(el,i)=>el.classList.toggle('on',i<=order.indexOf(ch)));
  if(ch==='problem'||ch==='model'||ch==='city'||ch==='limits'){if(cur!==0)select(0);}
  else if(ch==='lab'){if(labPick<0){labPick=idx('charge');}if(cur!==labPick)select(labPick);}
  if(introP>=1&&deckgl){touched=false;setView(shot(ch),1500);}}
let tick=false;function onScroll(){if(tick)return;tick=true;requestAnimationFrame(()=>{tick=false;const vh=window.innerHeight,top=wide.matches?0:$('stage').getBoundingClientRect().bottom,line=top+(vh-top)*.45;let a=order[0];
  for(const c of chs){if(c.getBoundingClientRect().top<=line)a=c.dataset.ch;}enter(a);});}
window.addEventListener('scroll',onScroll,{passive:true});window.addEventListener('resize',onScroll);
$('rail').children[0].classList.add('on');

// ================= the game: real buildings, every signalised crossroad playable (main/jx_all.json when built), city rules =================
const JX=JSON.parse($('jx').textContent),BEN=JSON.parse($('jxb').textContent),BL=JSON.parse($('bld').textContent);
const {ScatterplotLayer}=window.deck||{};
let mode='city',jxI=-1,G=null,SIM=null,simSpeed=4,simPaused=false,simAcc=0,playMode='level',demand=1,smart=false,lastStat=0,viewMode='city',bldData=null,bldOn=false,jgeo=null;
const plans={};let store={};try{store=JSON.parse(localStorage.getItem('yt-lights')||'{}')||{};}catch(e){}
const save=()=>{try{localStorage.setItem('yt-lights',JSON.stringify(store));}catch(e){}};
const starsOf=(j,p)=>(store[j.id+p]||{}).s||0, starHTML=s=>'★'.repeat(s)+'<i>'+'★'.repeat(3-s)+'</i>';
const TUFF=[[226,145,122],[237,174,130],[207,116,89],[240,211,162],[178,136,122],[227,176,114]],CARC=[[246,237,230],[255,171,61],[89,220,207],[233,164,143],[150,140,160],[255,90,110]],SC={g:[70,230,140],y:[255,200,87],r:[255,60,90]};
const GN=JSON.parse($('gn').textContent);let gnData=null;
function green(){if(gnData)return gnData;const Q=a=>{const p=[];for(let i=0;i<a.length;i+=2)p.push([a[i],-a[i+1]]);return p;};gnData={g:GN.g.map(Q),w:GN.w.map(Q),r:GN.r.map(x=>({w:x[0],p:Q(x[1])})),t:Q(GN.t),b:Q(GN.b)};return gnData;}
function greenLayers(){if(introP<1)return [];const g=green(),cart=COORDINATE_SYSTEM.CARTESIAN,flat={depthTest:false};return [
  new SolidPolygonLayer({id:'gpark',data:g.g,getPolygon:d=>d,getFillColor:[116,207,77,255],coordinateSystem:cart,modelMatrix:UP,parameters:flat}),
  new SolidPolygonLayer({id:'gwater',data:g.w,getPolygon:d=>d,getFillColor:[61,184,245,255],coordinateSystem:cart,modelMatrix:UP,parameters:flat}),
  new PathLayer({id:'griver',data:g.r,getPath:d=>d.p,getColor:[61,184,245,255],getWidth:d=>d.w*1.8,widthMinPixels:1,capRounded:true,jointRounded:true,coordinateSystem:cart,modelMatrix:UP,parameters:flat}),
  new ScatterplotLayer({id:'gtree',data:g.t,getPosition:d=>d,getRadius:3.4,getFillColor:[52,150,60,255],visible:view.zoom>fitZoom()+1.1,coordinateSystem:cart,modelMatrix:UP,parameters:flat})];}
function cityStats(){const st=S(cur).stats,b=base(),el=$('cityStats');if(!el)return;$('csN').textContent=cur?D.text[cur].short+' is on':'No rule switched on';
  tween($('cs1'),'cs1',st.peopleHours,r100);tween($('cs2'),'cs2',st.kmh,v=>v.toFixed(1));tween($('cs3'),'cs3',st.cars,r100);$('cs1d').innerHTML=cur?delta(pct(st.peopleHours,b.peopleHours),true):'';}
const select0=select;select=function(i){select0(i);cityStats();};
let hr=8,dayRun=false;const PROF=[.08,.05,.04,.04,.05,.10,.28,.70,1,.88,.70,.66,.68,.70,.70,.74,.84,.96,1,.85,.62,.45,.30,.16];
const profAt=h=>{const a=Math.floor(h)%24,b=(a+1)%24,f=h-Math.floor(h);return PROF[a]*(1-f)+PROF[b]*f;},todOf=h=>h<6||h>=20.5?'night':h>=16.5?'dusk':'day',hh=h=>String(Math.floor(h)%24).padStart(2,'0')+':'+String(Math.round((h%1)*60)%60).padStart(2,'0');
const atPeak=()=>Math.abs(hr-(per==='am'?8:18))<.01;
function flowAt(j,h){const w=h<=11?0:h>=15?1:(h-11)/4,k=profAt(h),A=j.flow.am,B=j.flow.pm;return {q:A.q.map((x,i)=>(x*(1-w)+B.q[i]*w)*k),turn:w<.5?A.turn:B.turn};}
function applyHour(){if(!SIM)return;const f=flowAt(JX[jxI],hr);G.arms.forEach((A,i)=>{SIM.arms[i].q=A.hasIn?f.q[A.src]:0;});if(J3)J3.sun(hr);
  const a=$('hrv'),b=$('hrs');if(a){a.textContent=hh(hr)+' · '+Math.round(profAt(hr)*100)+'% of peak traffic';if(document.activeElement!==b)b.value=hr;}}
const setPer0=setPer;setPer=function(p){hr=p==='am'?8:18;dayRun=false;setPer0(p);};
function dayTest(){const j=JX[jxI],box=$('res');box.style.display='block';box.innerHTML='<h3>Running 24 hours…</h3>';
  setTimeout(()=>{const mine=[],st=[],vol=[];for(let h=0;h<24;h++){const f=flowAt(j,h+.5);vol.push(f.q.reduce((a,x)=>a+x,0));mine.push(JXS.test(j,per,{G,greens:plan(),smart,flow:f,seed:2026}).wait);st.push(JXS.test(j,per,{G,greens:G.phases.map(()=>40),flow:f,seed:2026}).wait);}
    const tv=vol.reduce((a,x)=>a+x,0),avg=a=>a.reduce((s,x,i)=>s+x*vol[i],0)/tv,mx=Math.max(10,...mine,...st),wi=mine.indexOf(Math.max(...mine));
    let h='<h3>A full day</h3><div style="display:flex;align-items:flex-end;gap:2px;height:110px;margin:10px 0 2px">';
    for(let i=0;i<24;i++)h+='<div style="flex:1;position:relative;height:100%"><div style="position:absolute;bottom:0;left:0;right:0;height:'+(mine[i]/mx*100).toFixed(1)+'%;background:var(--apricot)"></div><div style="position:absolute;left:0;right:0;bottom:'+(st[i]/mx*100).toFixed(1)+'%;height:2px;background:var(--paper)"></div></div>';
    h+='</div><div style="display:flex;justify-content:space-between;font-size:11px;color:var(--muted)"><span>00</span><span>06</span><span>12</span><span>18</span><span>24</span></div><p class="small" style="margin-top:6px">Bars: seconds lost per car with '+(smart?'the smart light':'your plan')+', hour by hour, up to '+mx.toFixed(0)+' s. White marks: the start plan.</p>';
    h+='<table><tr><td>'+(smart?'Smart light':'Your plan')+', whole day</td><td>'+avg(mine).toFixed(0)+' s per car</td></tr><tr><td>Start plan, whole day</td><td>'+avg(st).toFixed(0)+' s</td></tr><tr><td>Worst hour</td><td>'+hh(wi)+', '+mine[wi].toFixed(0)+' s</td></tr><tr><td>Cars in the day</td><td>'+r100(tv)+'</td></tr></table><p class="small" style="margin-top:8px">The hourly traffic shape is a typical weekday curve, not a Yerevan count. Only the two peak hours come from the city model.</p>';box.innerHTML=h;},30);}
function buildings(){if(bldData)return bldData;const o=[];for(let i=0;i<BL.length;){const h=BL[i++],n=BL[i++];let x=BL[i++],y=BL[i++];const p=[[x,-y]];for(let k=1;k<n;k++){x+=BL[i++];y+=BL[i++];p.push([x,-y]);}o.push({h,p,c:LMI[o.length]?[255,246,214]:TUFF[o.length%6]});}return bldData=o;}
const bldLayer=()=>new SolidPolygonLayer({id:'bld',data:buildings(),getPolygon:d=>d.p,extruded:true,getElevation:d=>d.h,getFillColor:d=>d.c,coordinateSystem:COORDINATE_SYSTEM.CARTESIAN,modelMatrix:UP,material:{ambient:.42,diffuse:.62,shininess:12,specularColor:[80,60,60]}});
function carPolys(){const o=[];const add=c=>{const q=JXS.place(G,c),cs=Math.cos(q[2]),sn=Math.sin(q[2]),hx=cs*2.2,hy=sn*2.2,wx=-sn*.95,wy=cs*.95;o.push({c:c.col,p:[[q[0]-hx-wx,q[1]-hy-wy],[q[0]+hx-wx,q[1]+hy-wy],[q[0]+hx+wx,q[1]+hy+wy],[q[0]-hx+wx,q[1]-hy+wy]]});};
  SIM.arms.forEach(a=>a.lanes.forEach(l=>l.cars.forEach(add)));SIM.out.forEach(add);return o;}
function geom(){const lanes=G.inn.concat(G.out).map(P=>({p:P.p}));
  const stops=G.inn.map(P=>{const e=JXS.along(P,P.L),nx=-Math.sin(e[2])*1.7,ny=Math.cos(e[2])*1.7;return {a:P.a,p:[[e[0]-nx,e[1]-ny],[e[0]+nx,e[1]+ny]]};});
  const posts=[],labels=[];G.arms.forEach((A,i)=>{if(!A.hasIn)return;let x=0,y=0,h=0;A.lanes.forEach(li=>{const e=JXS.along(G.inn[li],G.inn[li].L);x+=e[0];y+=e[1];h=e[2];});x/=A.lanes.length;y/=A.lanes.length;
    const r=A.lanes.length*1.75+2.6,px=x+Math.sin(h)*r,py=y-Math.cos(h)*r;posts.push({a:i,p:[[px-.8,py-.8],[px+.8,py-.8],[px+.8,py+.8],[px-.8,py+.8]]});
    const P=G.inn[A.lanes[0]],m=JXS.along(P,Math.max(0,P.L-85));labels.push({t:A.name,c:[m[0],m[1],16]});});
  const pts=G.inn.map(P=>P.p[P.p.length-1]).concat(G.out.map(P=>P.p[0])).slice().sort((u,v)=>u[0]-v[0]||u[1]-v[1]),cr=(o,a,b)=>(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0]),lo=[],up=[];
  pts.forEach(q=>{while(lo.length>1&&cr(lo[lo.length-2],lo[lo.length-1],q)<=0)lo.pop();lo.push(q);});pts.slice().reverse().forEach(q=>{while(up.length>1&&cr(up[up.length-2],up[up.length-1],q)<=0)up.pop();up.push(q);});
  return {lanes,stops,posts,labels,box:[{p:lo.slice(0,-1).concat(up.slice(0,-1))}]};}
function jxLayers(by){const j=JX[jxI],c=[j.c[0],-j.c[1]],M=[1,0,0,0,0,1,0,0,0,0,1,0,c[0],c[1],SLAB+.6,1],cart=COORDINATE_SYSTEM.CARTESIAN,flat={depthTest:false},sk=SIM.arms.map(a=>a.sig).join('');
  return [by.slab,by.distline,by.minor,
    new PathLayer({id:'jcity',data:roads,getPath:d=>d.p,getColor:[62,54,70],getWidth:d=>WID[d.c]*.8,capRounded:true,jointRounded:true,coordinateSystem:cart,modelMatrix:UP,parameters:flat}),
    new PathLayer({id:'jlanes',data:jgeo.lanes,getPath:d=>d.p,getColor:[88,80,98],getWidth:3.6,capRounded:true,jointRounded:true,coordinateSystem:cart,modelMatrix:M,parameters:flat}),
    new SolidPolygonLayer({id:'jbox',data:jgeo.box,getPolygon:d=>d.p,getFillColor:[88,80,98],coordinateSystem:cart,modelMatrix:M,parameters:flat}),
    new PathLayer({id:'jstops',data:jgeo.stops,getPath:d=>d.p,getColor:d=>SC[SIM.arms[d.a].sig],getWidth:1.4,widthMinPixels:2.5,coordinateSystem:cart,modelMatrix:M,parameters:flat,updateTriggers:{getColor:sk}}),
    bldLayer(),
    new SolidPolygonLayer({id:'jposts',data:jgeo.posts,getPolygon:d=>d.p,extruded:true,getElevation:8,getFillColor:d=>SC[SIM.arms[d.a].sig],coordinateSystem:cart,modelMatrix:M,updateTriggers:{getFillColor:sk},material:false}),
    new SolidPolygonLayer({id:'jcars',data:carPolys(),getPolygon:d=>d.p,extruded:true,getElevation:1.5,getFillColor:d=>CARC[d.c],coordinateSystem:cart,modelMatrix:M,material:{ambient:.7,diffuse:.5,shininess:30,specularColor:[255,255,255]}}),
    new TextLayer({id:'jlab',data:jgeo.labels,getPosition:d=>d.c,getText:d=>d.t,getSize:12,getColor:[246,237,230,235],fontFamily:'Instrument Sans, system-ui, sans-serif',fontWeight:600,background:true,getBackgroundColor:[21,17,26,190],backgroundPadding:[5,2],coordinateSystem:cart,modelMatrix:M,parameters:flat})];}
// the N crossroads that lose the most hours in the current rush (city model, junctions.json am_h / pm_h); worst first
const worstOf=n=>JX.map((j,i)=>i).sort((a,b)=>(+JX[b].lost[per]||0)-(+JX[a].lost[per]||0)||a-b).slice(0,n);
const pinCache={};function pinData(){if(pinCache[per])return pinCache[per];const list=worstOf(25).map(i=>JX[i]),mx=Math.max(1,...list.map(j=>+j.lost[per]||0));
  return pinCache[per]={list,f:j=>Math.max(0,Math.min(1,(+j.lost[per]||0)/mx))};}
const pinCol=f=>[255,Math.round(205-150*f),Math.round(87+5*f),240];   // amber (fewer hours lost) to red (most)
// "hours of jams removed": a game score from the crossroad simulation, not a city measurement. For every passed test (1+ star):
// (start-plan wait - your best wait, seconds per car) x cars through per hour of the start plan / 3600 = hours saved in that peak hour.
function jamHours(){let h=0;JX.forEach(j=>{['am','pm'].forEach(p=>{const r=store[j.id+p],b=BEN[j.id]&&BEN[j.id][p];if(!r||!(r.s>=1)||!b||!isFinite(r.w))return;h+=Math.max(0,b.start-r.w)*(b.perHour||0)/3600;});});return h;}
function layers(){const L=cityLayers(),by={};L.forEach(l=>{by[l.id]=l;});
  if(mode==='jx'&&SIM)return jxLayers(by);
  const cart=COORDINATE_SYSTEM.CARTESIAN,flat={depthTest:false},o=[by.slab,by.distline].concat(greenLayers(),[by.minor,by.roads0,by.roads1,by.roads2,by.roads3,by.trips,by.sel]);
  if(viewMode==='city'&&bldOn)o.push(bldLayer());
  if(viewMode==='jams')o.push(by.walls);
  if(introP>=1&&ScatterplotLayer){const pd=pinData();o.push(
    new ScatterplotLayer({id:'pins',data:pd.list,getPosition:j=>[j.c[0],-j.c[1],0],radiusUnits:'pixels',getRadius:j=>6+11*Math.sqrt(pd.f(j)),radiusScale:1+.12*Math.sin(performance.now()/420),getFillColor:j=>pinCol(pd.f(j)),stroked:true,getLineColor:[21,17,26,255],lineWidthUnits:'pixels',getLineWidth:2,pickable:true,coordinateSystem:cart,modelMatrix:UP,parameters:flat,updateTriggers:{getRadius:per,getFillColor:per}}));}
  if(view.zoom>fitZoom()+1.5)o.push(new TextLayer({id:'lm',data:(()=>{const sc=2**view.zoom,seen={},out=[];for(const d of LM.slice(0,60)){const cx=Math.floor(d.c[0]*sc/210),cy=Math.floor(d.c[1]*sc/60);let hit=false;for(let a=-1;a<=1&&!hit;a++)for(let b=-1;b<=1;b++)if(seen[(cx+a)+','+(cy+b)]){hit=true;break;}if(hit)continue;seen[cx+','+cy]=1;out.push({c:d.c,h:d.h,n:d.n.replace(/\s*\(.*?\)/g,'').split(' · ')[0]});}return out;})(),updateTriggers:{getText:view.zoom},getPosition:d=>[d.c[0],-d.c[1],d.h+25],getText:d=>d.n,getSize:11,getColor:[255,236,200,240],fontFamily:'Instrument Sans, system-ui, sans-serif',fontWeight:600,background:true,getBackgroundColor:[21,17,26,180],backgroundPadding:[4,2],characterSet:'auto',coordinateSystem:cart,modelMatrix:UP,parameters:flat}));
  o.push(by.labels);return o;}
function frame(ts){if(!t0)t0=ts;const dt=Math.min(80,ts-last||16);last=ts;
  if(introP<1){introP=Math.min(1,(ts-t0)/2600);if(introP>=1){$('boot').textContent='Raising 75,000 buildings…';setTimeout(()=>{bldOn=true;setTimeout(()=>{$('boot').style.opacity=0;},350);},60);}}
  if(introP>=1)tickDay(dt);
  if(mode==='city'&&playing&&introP>=1){acc+=dt;if(acc>1700){acc=0;setTime((t+1)%NT);}}
  if(mode==='jx'&&SIM){if(!simPaused){simAcc+=dt/1000*simSpeed;let n=0;while(simAcc>=JXS.DT&&n++<90){JXS.step(SIM);simAcc-=JXS.DT;}if(n>=90)simAcc=0;}if(dayRun&&!simPaused){hr=(hr+dt/1000*simSpeed/240)%24;}if(ts-lastStat>350){lastStat=ts;liveStats();if(dayRun)applyHour();}}
  if(deckgl){now=(now+dt/1000)%LOOP;
    if(!camStep(ts)&&!touched&&!reduce&&is3d&&introP>=1){view=Object.assign({},view,{rotationOrbit:view.rotationOrbit+dt*(mode==='jx'?0.003:0.0016)});deckgl.setProps({viewState:Object.assign({},view)});}
    if(!(mode==='jx'&&J3)&&(!reduce||mode==='jx'||introP<1.5))render();}
  if(mode==='jx'&&J3)J3.draw(dt);
  requestAnimationFrame(frame);}
function plan(){const k=JX[jxI].id+per;return plans[k]||(plans[k]=G.phases.map(()=>40));}
function resetSim(){const j=JX[jxI];G=JXS.build(j);jgeo=geom();SIM=JXS.make(j,per,{G,greens:plan(),smart,demand:playMode==='sand'?demand:1,flow:flowAt(j,hr),seed:(Date.now()%100000)+1});
  for(let i=0;i<240;i++)JXS.step(SIM);}
function openJx(i){if(i<0)return;mode='jx';jxI=i;sel=-1;showTip();resetSim();document.body.classList.add('jx');renderJx();touched=false;
  const j=JX[i],el=$('deck'),z=Math.log2(Math.min(el.clientWidth,el.clientHeight*1.3)/230);setView({target:[j.c[0],-j.c[1],SLAB],rotationX:52,rotationOrbit:view.rotationOrbit+30,zoom:z},1700);
  startJ3();try{window.scrollTo({top:0,behavior:reduce?'auto':'smooth'});}catch(e){window.scrollTo(0,0);}}
function closeJx(){stopJ3();mode='city';document.body.classList.remove('jx');SIM=null;touched=false;setView(shot('lab'),1500);renderPanel();render();}
function liveStats(){if(!SIM)return;const l=JXS.live(SIM),w=$('lvW');if(!w)return;w.textContent=l.wait.toFixed(0)+' s';$('lvQ').textContent=l.queue;$('lvP').textContent=num(l.perHour);
  const g=G.phases[SIM.ph],st=SIM.stage,dot=$('jxSig').firstElementChild;dot.style.background='rgb('+SC[st==='g'?'g':st==='y'?'y':'r'].join(',')+')';
  $('jxSigT').textContent=st==='g'?'Green: '+g.label+(SIM.smart?' · smart':' · '+Math.max(0,Math.ceil(SIM.greens[SIM.ph]-SIM.st))+' s'):st==='y'?'Yellow':'All red';}
function renderJx(){const j=JX[jxI],b=BEN[j.id][per],P=plan(),sand=playMode==='sand',am=per==='am',tot=G.arms.reduce((a,A)=>a+(A.hasIn?j.flow[per].q[A.src]:0),0);$('jxTitle').textContent=j.title;
  let h='<div class="score"><h1>'+esc(j.title)+'</h1><b>'+(sand?'Sandbox':starHTML(starsOf(j,per)))+'</b></div><p class="small">'+(j.where?esc(j.where)+'. ':'')+(am?'Morning':'Evening')+' peak hour: about '+r100(tot)+' cars an hour arrive here in the city model. Streets and buildings are the real ones from OpenStreetMap.'+(j.est?' Lane counts here are estimated from the street class.':'')+'</p>';
  h+='<div class="live"><div><b id="lvW">–</b><span>lost per car, last 3 minutes</span></div><div><b id="lvQ">–</b><span>cars queuing now</span></div><div><b id="lvP">–</b><span>cars through per hour</span></div></div>';
  G.phases.forEach((g,i)=>{h+='<div class="ph"'+(smart?' style="opacity:.45"':'')+'><label for="g'+i+'"><span>Green for '+esc(g.label)+'</span><b id="gv'+i+'">'+P[i]+' s</b></label><input type="range" id="g'+i+'" min="'+(sand?5:8)+'" max="'+(sand?120:90)+'" step="1" value="'+P[i]+'"'+(smart?' disabled':'')+'></div>';});
  h+='<div class="ph"><label for="hrs"><span>Time of day</span><b id="hrv" style="font-size:14px;color:var(--paper)"></b></label><input type="range" id="hrs" min="0" max="23.75" step="0.25" value="'+hr+'"></div>';
  h+='<div class="cyc" id="cyc"></div><div class="sand'+(sand?' on':'')+'"><label for="dm"><span>Traffic amount</span><b id="dmv">'+Math.round(demand*100)+'%</b></label><input type="range" id="dm" min="50" max="160" step="5" value="'+Math.round(demand*100)+'"></div>';
  h+='<div class="btns"><button type="button" class="btn main" id="tst">Test this plan</button><button type="button" class="btn" id="smt" aria-pressed="'+smart+'">'+(g.sm.indexOf(j.id)<0?'Install smart light · 100 coins':'Smart light '+(smart?'on':'off'))+'</button><button type="button" class="btn" id="dayt">Test over 24 hours</button><button type="button" class="btn" id="dayr" aria-pressed="'+dayRun+'">'+(dayRun?'Day is running':'Let the day run')+'</button><button type="button" class="btn" id="rst">Restart traffic</button></div><div id="res"></div>';
  h+='<div class="btns"><button type="button" class="btn" id="md">'+(sand?'Back to the level':'Open the sandbox')+'</button><button type="button" class="btn" id="bst">Show the best plan found</button></div>';
  h+='<p class="small">'+(sand?'Sandbox: any green from 5 to 120 seconds and 50–160% of the traffic. No stars here.':'Level: set the greens, then test. The test runs 15 simulated minutes three times and scores the average time lost per car. One star for a clear gain on the start plan of 40 seconds each, three for getting within a tenth of the best fixed plan found.')+'</p>';
  $('jxPanel').innerHTML=h;
  const cyc=()=>{$('cyc').textContent='Full cycle: '+(P.reduce((a,x)=>a+x,0)+G.phases.length*5)+' s, including '+G.phases.length*5+' s of yellow and all-red.';};cyc();
  G.phases.forEach((g,i)=>{$('g'+i).addEventListener('input',e=>{P[i]=+e.target.value;$('gv'+i).textContent=P[i]+' s';if(SIM)SIM.greens=P.slice();cyc();});});
  $('dm').addEventListener('input',e=>{demand=+e.target.value/100;$('dmv').textContent=e.target.value+'%';if(SIM)SIM.demand=demand;});
  $('hrs').addEventListener('input',e=>{hr=+e.target.value;dayRun=false;$('dayr').setAttribute('aria-pressed',false);$('dayr').textContent='Let the day run';applyHour();});$('dayt').onclick=dayTest;$('dayr').onclick=()=>{dayRun=!dayRun;renderJx();};applyHour();
  $('tst').onclick=runTest;$('smt').onclick=()=>{if(!smart&&!installSmart())return;smart=!smart;if(SIM)SIM.smart=smart;renderJx();};$('rst').onclick=()=>{resetSim();};
  $('md').onclick=()=>{playMode=sand?'level':'sand';if(playMode==='level')demand=1;resetSim();renderJx();};
  $('bst').onclick=()=>{const k=j.id+per;plans[k]=b.bestGreens.slice();smart=false;resetSim();renderJx();};liveStats();}
function runTest(){const j=JX[jxI],b=BEN[j.id][per],pk=atPeak(),sand=playMode==='sand'||!pk,dm=playMode==='sand'?demand:1,o={G,greens:plan(),smart,demand:dm,flow:pk?null:flowAt(j,hr)};let w=0,q=0;
  [2026,77,512].forEach(s=>{const r=JXS.test(j,per,Object.assign({seed:s},o));w+=r.wait/3;q+=r.maxQ/3;});
  let s=-1,head;if(!sand&&!smart){const f=(b.start-w)/Math.max(1,b.start-b.best);s=(f>=.9||w<=b.best*1.1)?3:f>=.6?2:f>=.25?1:0;const k=j.id+per,old=store[k]||{s:0};if(s>old.s||!old.w||w<old.w){const gain=s>old.s?40*(s-old.s):0;store.g.coins+=gain;store[k]={s:Math.max(s,old.s),w:Math.min(w,old.w||1e9)};save();hud(gain?'+'+gain+' coins for new stars.':'');}
    head=s===3?'Solved.':s===2?'Close.':s===1?'Better than the start.':'Not better yet.';}
  else head=smart?'Smart light result':pk?'Sandbox result':'Result at '+hh(hr);
  let h=(s>=0?'<div class="st">'+starHTML(s)+'</div>':'')+'<h3>'+head+'</h3><table><tr><td>'+(smart?'Smart light':'Your plan')+(dm!==1?' at '+Math.round(dm*100)+'% traffic':'')+'</td><td>'+w.toFixed(0)+' s per car</td></tr><tr><td>Longest queue</td><td>'+Math.round(q)+' cars</td></tr>';
  if(dm===1&&pk)h+='<tr><td>Start plan, 40 s each</td><td>'+b.start.toFixed(0)+' s</td></tr><tr><td>Smart light</td><td>'+b.smart.toFixed(0)+' s</td></tr><tr><td>Best fixed plan found</td><td>'+b.best.toFixed(0)+' s</td></tr>';
  h+='</table>'+(pk?'':'<p class="small" style="margin-top:8px">Stars are scored at the peak hour only (08:00 or 18:00).</p>')+(dm===1&&pk&&b.start-b.best<6?'<p class="small" style="margin-top:8px">Timing changes little at this crossroad at this hour. It needs fewer cars or more lanes, not a better light.</p>':'');
  const r=$('res');r.innerHTML=h;r.style.display='block';const sc=$('jxPanel').querySelector('.score b');if(sc&&!sand)sc.innerHTML=starHTML(starsOf(j,per));if(!sand&&!smart)renderPanel();}
function renderPanel(){let tot=0;JX.forEach(j=>{tot+=starsOf(j,'am')+starsOf(j,'pm');});$('scoreB').textContent='★ '+num(tot);const box=$('lvls');box.innerHTML='';
  let jh=$('jamH');if(!jh){const sc=document.querySelector('#cityPanel .score');if(sc){jh=document.createElement('p');jh.id='jamH';jh.className='small';jh.style.margin='-4px 0 10px';sc.insertAdjacentElement('afterend',jh);}}
  if(jh){const v=jamHours();jh.innerHTML='<b style="color:var(--apricot)">'+(v<10?v.toFixed(1):num(Math.round(v)))+'</b> hours of jams removed: a game score from the crossroad simulation (seconds saved per car in your passed tests × cars per hour).';}
  const hd=document.createElement('h3');hd.className='lvh';hd.textContent='Worst jams now';hd.style.margin='4px 0 0';box.appendChild(hd);
  const sub=document.createElement('p');sub.className='small';sub.textContent='The '+Math.min(12,JX.length)+' crossroads that lose the most hours in the '+(per==='am'?'morning':'evening')+' rush, of '+JX.length+' in the city model.';box.appendChild(sub);
  worstOf(12).forEach((i,r)=>{const j=JX[i],b=document.createElement('button');b.className='lvl';b.type='button';
    b.innerHTML='<span class="n">'+(r+1)+'</span><span class="t">'+esc(j.title)+'</span><span class="s">'+starHTML(starsOf(j,per))+'</span><span class="d">'+(j.where?esc(j.where)+'. ':'')+'About '+num(j.lost[per])+' hours lost here in one '+(per==='am'?'morning':'evening')+' rush in the city model.</span>';
    b.onclick=()=>openJx(i);box.appendChild(b);});}
function renderHero(){$('tlabel').textContent=P().times[0]+'–'+P().times[NT-1];$('rankNote').textContent='';}
function renderFind(){}function enter(){}function onScroll(){}
function refresh(){renderHero();renderRank();renderCity();renderScale();renderPanel();cityStats();clock.textContent=P().times[t];
  $('rankNote').textContent='Nine fixes borrowed from other cities, plus doing nothing. Each one was simulated on all of Yerevan. Tap one to switch it on across the map; the number is the change in hours lost by everyone in the '+(per==='am'?'morning':'evening')+' rush.';
  if(mode==='jx'){resetSim();renderJx();if(J3)startJ3();}if(sel>=0)showTip();render();}
document.querySelectorAll('.tabs button').forEach(b=>b.onclick=()=>{document.querySelectorAll('.tabs button').forEach(x=>x.setAttribute('aria-selected',x===b));document.querySelectorAll('.pane').forEach(p=>p.classList.toggle('on',p.id==='pane-'+b.dataset.tab));});
$('jxBack').onclick=closeJx;$('jxPause').onclick=e=>{simPaused=!simPaused;e.currentTarget.textContent=simPaused?'▶':'❚❚';};
document.querySelectorAll('#jxBar [data-sp]').forEach(b=>b.onclick=()=>{simSpeed=+b.dataset.sp;document.querySelectorAll('#jxBar [data-sp]').forEach(x=>x.setAttribute('aria-pressed',x===b));});
const VM=['city','jams','flat'],VL={city:'Buildings',jams:'Jam blocks',flat:'Flat'};$('b3d').textContent=VL.city;
$('b3d').onclick=e=>{viewMode=VM[(VM.indexOf(viewMode)+1)%3];is3d=viewMode!=='flat';e.currentTarget.textContent=VL[viewMode];if(deckgl){touched=!is3d;setView(is3d?{rotationX:40}:{rotationX:90,rotationOrbit:0},900);render();}};


// ================= landmarks3: code-built toy models of Yerevan's famous buildings (three.js r150 core only) =================
// Placed from main/lmk.json, main/landmarks.json and the real footprints (opt.buildings; a copy of the few footprints used is embedded as a fallback).
// Heights other than TV tower 311.7 m, Mother Armenia 29+22 m, Cascade 118 m rise and the cathedral's 54 m are estimates.
function landmarks3(T,LK,LM,opt){
  opt=opt||{};LK=LK||{};LM=LM||[];
  const eve=!!(opt.eve||opt.night),PI=Math.PI,group=new T.Group(),hide=[],labels=[],stats={tris:0,calls:0};
  const FP={1431:[[15414,-9474],[15468,-9523],[15474,-9517],[15484,-9526],[15495,-9513],[15499,-9517],[15520,-9494],[15523,-9496],[15535,-9483],[15465,-9417],[15454,-9429],[15507,-9479],[15481,-9507],[15429,-9458]],75234:[[15469,-9443],[15443,-9472],[15471,-9498],[15497,-9469]],75233:[[15429,-9458],[15420,-9468],[15410,-9458],[15424,-9443],[15421,-9440],[15438,-9420],[15442,-9424],[15455,-9409],[15465,-9417],[15454,-9429],[15458,-9433],[15433,-9462]],25152:[[15504,-9586],[15532,-9614],[15532,-9620],[15498,-9657],[15511,-9669],[15555,-9622],[15554,-9609],[15508,-9564],[15491,-9563],[15447,-9597],[15457,-9608],[15448,-9615],[15449,-9617],[15492,-9585]],33:[[15449,-9617],[15447,-9627],[15457,-9627],[15457,-9639],[15460,-9640],[15460,-9655],[15456,-9654],[15453,-9665],[15443,-9664],[15439,-9679],[15454,-9706],[15473,-9683],[15486,-9696],[15477,-9706],[15480,-9710],[15463,-9730],[15454,-9731],[15448,-9726],[15429,-9693],[15427,-9694],[15422,-9686],[15427,-9682],[15421,-9672],[15427,-9665],[15433,-9646],[15432,-9606],[15437,-9602]],1159:[[15489,-9698],[15473,-9683],[15497,-9656],[15513,-9670]],8:[[15250,-9484],[15240,-9496],[15258,-9512],[15268,-9503],[15284,-9497],[15302,-9495],[15324,-9499],[15330,-9493],[15314,-9480],[15305,-9479],[15306,-9475],[15281,-9476],[15264,-9484],[15266,-9488],[15259,-9492]],80:[[15219,-9537],[15186,-9507],[15197,-9495],[15240,-9535],[15237,-9551],[15238,-9568],[15242,-9578],[15256,-9599],[15240,-9608],[15221,-9578],[15219,-9577],[15217,-9570],[15219,-9567]],27635:[[15306,-9686],[15324,-9677],[15345,-9692],[15357,-9696],[15390,-9694],[15399,-9709],[15386,-9716],[15384,-9713],[15380,-9719],[15354,-9710],[15340,-9707],[15339,-9709],[15324,-9704],[15325,-9701],[15312,-9697]],74132:[[15504,-8668],[15509,-8674],[15508,-8689],[15520,-8690],[15522,-8701],[15535,-8716],[15553,-8721],[15569,-8716],[15578,-8707],[15584,-8695],[15597,-8696],[15599,-8681],[15604,-8677],[15605,-8667],[15599,-8661],[15600,-8647],[15589,-8646],[15586,-8634],[15578,-8623],[15572,-8618],[15558,-8615],[15547,-8616],[15536,-8623],[15528,-8631],[15525,-8640],[15512,-8639],[15511,-8654],[15504,-8659]],6529:[[16024,-7988],[16027,-7991],[16034,-7984],[16070,-8019],[16063,-8026],[16068,-8031],[16082,-8018],[16074,-8009],[16093,-7989],[16075,-7972],[16078,-7969],[16069,-7960],[16045,-7984],[16036,-7975]],6530:[[16085,-7976],[16107,-7998],[16137,-7998],[16136,-7986],[16108,-7987],[16102,-7980],[16150,-7979],[16158,-7985],[16166,-7983],[16171,-7978],[16169,-7972],[16217,-7941],[16218,-7943],[16222,-7941],[16219,-7936],[16224,-7933],[16217,-7923],[16221,-7920],[16215,-7911],[16205,-7917],[16204,-7915],[16155,-7946],[16151,-7941],[16140,-7947],[16133,-7954],[16136,-7957],[16130,-7969],[16093,-7969]],4:[[15659,-10209],[15659,-10189],[15681,-10190],[15681,-10203],[15689,-10203],[15686,-10194],[15693,-10187],[15704,-10193],[15704,-10188],[15720,-10188],[15720,-10193],[15732,-10186],[15741,-10195],[15741,-10211],[15747,-10211],[15747,-10229],[15741,-10228],[15741,-10243],[15734,-10250],[15722,-10245],[15722,-10250],[15705,-10250],[15705,-10245],[15694,-10250],[15686,-10243],[15686,-10235],[15681,-10235],[15681,-10247],[15659,-10246],[15659,-10230],[15648,-10229],[15649,-10209]],16905:[[16400,-7659],[16377,-7683],[16368,-7675],[16371,-7672],[16360,-7661],[16357,-7664],[16351,-7658],[16373,-7634],[16378,-7638],[16376,-7640],[16394,-7657],[16396,-7655]],67784:[[13451,-8687],[13455,-8696],[13462,-8700],[13470,-8701],[13479,-8696],[13483,-8689],[13483,-8682],[13479,-8673],[13471,-8669],[13464,-8669],[13455,-8673],[13452,-8679]],68872:[[13202,-8708],[13265,-8710],[13266,-8720],[13270,-8729],[13278,-8734],[13286,-8735],[13294,-8732],[13299,-8727],[13303,-8721],[13304,-8712],[13331,-8713],[13331,-8703],[13303,-8701],[13303,-8697],[13296,-8697],[13296,-8689],[13289,-8689],[13289,-8699],[13284,-8699],[13284,-8689],[13277,-8689],[13273,-8694],[13265,-8694],[13265,-8698],[13202,-8695]],8555:[[14771,-9562],[14705,-9561],[14705,-9575],[14771,-9576]],322:[[14771,-9562],[14773,-9480],[14723,-9479],[14714,-9488],[14762,-9489],[14761,-9561]],365:[[12832,-8358],[12862,-8356],[12874,-8359],[12889,-8373],[12898,-8391],[12904,-8395],[12962,-8383],[12964,-8404],[12953,-8406],[12966,-8411],[12964,-8432],[12959,-8448],[12940,-8482],[12926,-8496],[12919,-8495],[12925,-8502],[12907,-8514],[12878,-8470],[12872,-8466],[12866,-8466],[12842,-8475],[12820,-8474],[12805,-8457],[12789,-8424],[12782,-8420],[12740,-8426],[12738,-8406],[12759,-8405],[12772,-8400],[12787,-8387],[12792,-8375],[12794,-8354],[12793,-8344],[12779,-8321],[12795,-8312],[12813,-8348],[12824,-8357]]};
  const C=h=>{const c=new T.Color(h);return[c.r,c.g,c.b];};
  const TUFF=C('#e9a184'),TUFL=C('#f0c9a4'),TUFD=C('#cf8468'),BAS=C('#4a464e'),BASL=C('#6a6670'),CREAM=C('#f4ecda'),CREAMD=C('#dccfb4'),ROOFC=C('#b9694f'),SHADE=C('#4b3330'),WHITE=C('#f6f4ee'),RED=C('#e23c34'),GREYC=C('#8c9098'),WATER=C('#45b9ea'),FOAM=C('#e6f7ff'),COPPER=C('#b8754a'),TURQ=C('#2bb8b6'),GOLD=C('#f1c24b'),GREEN=C('#6fae54');
  // ---------- geometry ----------
  const cen=p=>{let x=0,y=0;p.forEach(q=>{x+=q[0];y+=q[1];});return[x/p.length,y/p.length];};
  const sarea=p=>{let a=0;for(let i=0;i<p.length;i++){const q=p[(i+1)%p.length];a+=p[i][0]*q[1]-q[0]*p[i][1];}return a/2;};
  const ccw=p=>sarea(p)<0?p.slice().reverse():p;
  const fp=i=>{const e=FP[i],b=opt.buildings&&opt.buildings[i]&&opt.buildings[i].p;if(b&&b.length>2){if(!e)return b;const a=cen(b),c=cen(e);if(Math.hypot(a[0]-c[0],a[1]-c[1])<40)return b;}return e||null;};
  const offp=(p,d)=>{const n=p.length,o=[];for(let i=0;i<n;i++){const a=p[(i+n-1)%n],b=p[i],c=p[(i+1)%n];let x1=b[0]-a[0],y1=b[1]-a[1],x2=c[0]-b[0],y2=c[1]-b[1];const l1=Math.hypot(x1,y1)||1,l2=Math.hypot(x2,y2)||1;const n1=[y1/l1,-x1/l1],n2=[y2/l2,-x2/l2],k=d/Math.max(.35,1+n1[0]*n2[0]+n1[1]*n2[1]);o.push([b[0]+(n1[0]+n2[0])*k,b[1]+(n1[1]+n2[1])*k]);}return o;};
  const obb=p=>{let best=null;const n=p.length;for(let i=0;i<n;i++){const a=p[i],b=p[(i+1)%n],l=Math.hypot(b[0]-a[0],b[1]-a[1]);if(l<3)continue;const ux=(b[0]-a[0])/l,uy=(b[1]-a[1])/l;let u0=1e9,u1=-1e9,v0=1e9,v1=-1e9;p.forEach(q=>{const u=q[0]*ux+q[1]*uy,v=-q[0]*uy+q[1]*ux;u0=Math.min(u0,u);u1=Math.max(u1,u);v0=Math.min(v0,v);v1=Math.max(v1,v);});const A=(u1-u0)*(v1-v0);if(!best||A<best.A){const cu=(u0+u1)/2,cv=(v0+v1)/2;let hu=(u1-u0)/2,hv=(v1-v0)/2,ang=Math.atan2(uy,ux);const c=[cu*ux-cv*uy,cu*uy+cv*ux];if(hv>hu){const t=hu;hu=hv;hv=t;ang+=PI/2;}best={A,c,ang,hl:hu,hw:hv};}}return best;};
  const loc=(p,o,a)=>{const c=Math.cos(-(a||0)),s=Math.sin(-(a||0));return p.map(q=>{const x=q[0]-o[0],y=q[1]-o[1];return[x*c-y*s,x*s+y*c];});};
  const rectP=(x,y,sx,sy,a)=>{const c=Math.cos(a||0),s=Math.sin(a||0);return[[-1,-1],[1,-1],[1,1],[-1,1]].map(k=>{const u=k[0]*sx/2,v=k[1]*sy/2;return[x+u*c-v*s,y+u*s+v*c];});};
  function Bld(){this.p=[];this.c=[];}
  Bld.prototype={
    tri(a,b,c,col){this.p.push(a[0],a[1],a[2],b[0],b[1],b[2],c[0],c[1],c[2]);for(let i=0;i<3;i++)this.c.push(col[0],col[1],col[2]);},
    quad(a,b,c,d,col){this.tri(a,b,c,col);this.tri(a,c,d,col);},
    prism(p,z0,z1,col,top){const n=p.length;for(let i=0;i<n;i++){const a=p[i],b=p[(i+1)%n];this.quad([a[0],a[1],z0],[b[0],b[1],z0],[b[0],b[1],z1],[a[0],a[1],z1],col);}if(top!==false){const t=top||col,f=T.ShapeUtils.triangulateShape(p.map(q=>new T.Vector2(q[0],q[1])),[]);f.forEach(k=>this.tri([p[k[0]][0],p[k[0]][1],z1],[p[k[1]][0],p[k[1]][1],z1],[p[k[2]][0],p[k[2]][1],z1],t));}},
    box(x,y,z0,sx,sy,h,col,a,top){this.prism(rectP(x,y,sx,sy,a),z0,z0+h,col,top);},
    cyl(x,y,z0,z1,r0,r1,n,col,o){o=o||{};const ey=o.ey||1,a0=o.a0||0,P=(r,k,z)=>{const a=a0+k/n*2*PI;return[x+Math.cos(a)*r,y+Math.sin(a)*r*ey,z];};for(let k=0;k<n;k++){if(r1>0)this.quad(P(r0,k,z0),P(r0,k+1,z0),P(r1,k+1,z1),P(r1,k,z1),col);else this.tri(P(r0,k,z0),P(r0,k+1,z0),[x,y,z1],col);if(r1>0&&o.cap!==false)this.tri([x,y,z1],P(r1,k,z1),P(r1,k+1,z1),o.top||col);}},
    lathe(x,y,prof,n,col,o){for(let i=0;i<prof.length-1;i++)this.cyl(x,y,prof[i][1],prof[i+1][1],prof[i][0],prof[i+1][0],n,col,Object.assign({cap:false},o||{}));},
    ball(x,y,z,r,col,n){const m=n||10,pr=[];for(let i=0;i<=6;i++){const a=-PI/2+PI*i/6;pr.push([Math.max(0,Math.cos(a)*r),z+Math.sin(a)*r]);}this.lathe(x,y,pr,m,col);},
    beam(a,b,t,col,t2){const d=[b[0]-a[0],b[1]-a[1],b[2]-a[2]],l=Math.hypot(d[0],d[1],d[2])||1;d[0]/=l;d[1]/=l;d[2]/=l;let u=Math.abs(d[2])>.9?[1,0,0]:[0,0,1];const v=[d[1]*u[2]-d[2]*u[1],d[2]*u[0]-d[0]*u[2],d[0]*u[1]-d[1]*u[0]],vl=Math.hypot(v[0],v[1],v[2]);v[0]/=vl;v[1]/=vl;v[2]/=vl;u=[v[1]*d[2]-v[2]*d[1],v[2]*d[0]-v[0]*d[2],v[0]*d[1]-v[1]*d[0]];const h=t/2,g=(t2==null?t:t2)/2,K=(p,s,e,w)=>[p[0]+u[0]*s*w+v[0]*e*w,p[1]+u[1]*s*w+v[1]*e*w,p[2]+u[2]*s*w+v[2]*e*w],S=[[-1,-1],[1,-1],[1,1],[-1,1]];for(let i=0;i<4;i++){const s=S[i],e=S[(i+1)%4];this.quad(K(a,s[0],s[1],h),K(a,e[0],e[1],h),K(b,e[0],e[1],g),K(b,s[0],s[1],g),col);}this.quad(K(b,-1,-1,g),K(b,1,-1,g),K(b,1,1,g),K(b,-1,1,g),col);},
    gable(x,y,sx,sy,z0,hr,col,alongX,wall){const X=sx/2,Y=sy/2,z1=z0+hr;if(alongX){this.quad([x-X,y-Y,z0],[x+X,y-Y,z0],[x+X,y,z1],[x-X,y,z1],col);this.quad([x+X,y+Y,z0],[x-X,y+Y,z0],[x-X,y,z1],[x+X,y,z1],col);this.tri([x-X,y-Y,z0],[x-X,y+Y,z0],[x-X,y,z1],wall||col);this.tri([x+X,y-Y,z0],[x+X,y+Y,z0],[x+X,y,z1],wall||col);}else{this.quad([x-X,y-Y,z0],[x-X,y+Y,z0],[x,y+Y,z1],[x,y-Y,z1],col);this.quad([x+X,y+Y,z0],[x+X,y-Y,z0],[x,y-Y,z1],[x,y+Y,z1],col);this.tri([x-X,y-Y,z0],[x+X,y-Y,z0],[x,y-Y,z1],wall||col);this.tri([x-X,y+Y,z0],[x+X,y+Y,z0],[x,y+Y,z1],wall||col);}}
  };
  // flat decals on a wall: (x,y) base centre, (ux,uy) unit along the wall, outward normal = (uy,-ux)
  const arch=(D,x,y,ux,uy,w,z0,h,col,pt,of)=>{const nx=uy,ny=-ux,o=of||.3,r=w/2,rz=r*(pt||1),zs=z0+Math.max(.2,h-rz),P=(s,z)=>[x+ux*s+nx*o,y+uy*s+ny*o,z];D.quad(P(-r,z0),P(r,z0),P(r,zs),P(-r,zs),col);for(let k=0;k<6;k++){const a=PI*k/6,b=PI*(k+1)/6;D.tri(P(0,zs),P(r*Math.cos(a),zs+rz*Math.sin(a)),P(r*Math.cos(b),zs+rz*Math.sin(b)),col);}};
  const rect=(D,x,y,ux,uy,w,z0,h,col,of)=>{const nx=uy,ny=-ux,o=of||.3,r=w/2,P=(s,z)=>[x+ux*s+nx*o,y+uy*s+ny*o,z];D.quad(P(-r,z0),P(r,z0),P(r,z0+h),P(-r,z0+h),col);};
  const disc=(D,x,y,ux,uy,z,r,col,of,n)=>{const nx=uy,ny=-ux,o=of||.3,m=n||14,P=a=>[x+ux*r*Math.cos(a)+nx*o,y+uy*r*Math.cos(a)+ny*o,z+r*Math.sin(a)];for(let k=0;k<m;k++)D.tri([x+nx*o,y+ny*o,z],P(2*PI*k/m),P(2*PI*(k+1)/m),col);};
  // a row of openings along every long edge of a counter-clockwise polygon
  const rows=(D,p,z0,h,bay,wf,col,o)=>{o=o||{};const n=p.length;for(let i=0;i<n;i++){const a=p[i],b=p[(i+1)%n],L=Math.hypot(b[0]-a[0],b[1]-a[1]);if(L<(o.minL||7))continue;const ux=(b[0]-a[0])/L,uy=(b[1]-a[1])/L,m=Math.max(1,Math.round((L-(o.pad||1.5))/bay)),s=(L-(o.pad||1.5))/m;for(let k=0;k<m;k++){const t=(o.pad||1.5)/2+(k+.5)*s,x=a[0]+ux*t,y=a[1]+uy*t;(o.sq?rect:arch)(D,x,y,ux,uy,Math.min(s*wf,o.maxW||99),z0,h,col,o.pt,o.of);}}};
  const ring=(D,x,y,r,ey,n,wf,z0,h,col,o)=>{o=o||{};for(let k=0;k<n;k++){const a=(o.a0||0)+(k+.5)/n*2*PI,tx=-Math.sin(a)*r,ty=Math.cos(a)*r*ey,tl=Math.hypot(tx,ty);(o.sq?rect:arch)(D,x+Math.cos(a)*r,y+Math.sin(a)*r*ey,tx/tl,ty/tl,tl*2*PI/n*wf,z0,h,col,o.pt,o.of);}};
  // ---------- materials (shared) ----------
  const mBody=new T.MeshStandardMaterial({vertexColors:true,roughness:.8,metalness:0,side:T.DoubleSide});
  const mDecal=new T.MeshStandardMaterial({vertexColors:true,roughness:.85,metalness:0,side:T.DoubleSide,polygonOffset:true,polygonOffsetFactor:-2,polygonOffsetUnits:-6});
  const mWin=new T.MeshStandardMaterial({color:eve?'#ffd9a0':'#3d4d63',roughness:eve?.8:.35,metalness:0,side:T.DoubleSide,polygonOffset:true,polygonOffsetFactor:-2,polygonOffsetUnits:-6});
  mWin.emissive=new T.Color('#ffb85a');mWin.emissiveIntensity=eve?.95:0;
  const mGlow=new T.MeshStandardMaterial({color:'#ffb347',emissive:new T.Color('#ff8a1e'),emissiveIntensity:eve?1.2:.6,roughness:.6,side:T.DoubleSide});
  const WC=[1,1,1];
  const mesh=(b,mat,shadow)=>{if(!b.p.length)return null;const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(b.p,3));if(mat.vertexColors)g.setAttribute('color',new T.Float32BufferAttribute(b.c,3));g.computeVertexNormals();g.computeBoundingSphere();const m=new T.Mesh(g,mat);m.castShadow=shadow!==false;m.receiveShadow=true;stats.tris+=b.p.length/9;stats.calls++;return m;};
  // one landmark = body + decal + window meshes in a local frame at (ox,oy) rotated by ang
  const place=(name,ox,oy,ang,zTop,fn)=>{const b=new Bld(),d=new Bld(),w=new Bld(),g=new Bld(),G=new T.Group();G.name=name;G.position.set(ox,oy,0);G.rotation.z=ang||0;const z=fn(b,d,w,g)||zTop;[[b,mBody,true],[d,mDecal,false],[w,mWin,false],[g,mGlow,false]].forEach(k=>{const m=mesh(k[0],k[1],k[2]);if(m)G.add(m);});group.add(G);labels.push({n:name,x:ox,y:oy,z:(z||zTop)+8});return G;};
  // ---------- tuff "palace" on a real footprint: arcade, window rows, cornice, roof ----------
  const palace=(b,d,w,poly,H,o)=>{poly=ccw(poly);const bay=o.bay||6.2,arc=o.arc||0,fl=o.fl||4.4;
    b.prism(poly,0,H,o.col,o.roof||ROOFC);b.prism(offp(poly,.5),0,1.1,o.base||o.trim,o.base||o.trim);b.prism(offp(poly,.8),H-1.5,H,o.trim,o.trim);
    try{const ins=offp(poly,-2.4);if(sarea(ins)>sarea(poly)*.3)b.prism(ins,H,H+1.5,o.roof||ROOFC);}catch(e){}
    if(arc){b.prism(offp(poly,.4),arc,arc+.8,o.trim,false);rows(d,poly,1.1,arc-1.6,bay,.64,o.arcCol||SHADE);}
    let z=arc?arc+1.9:2.2;const nf=Math.max(1,Math.floor((H-2.2-z)/fl+.35));for(let f=0;f<nf;f++){if(o.blind&&f>0)break;const top=f===nf-1;rows(w,poly,z,fl*.64,bay,o.wf||.36,WC,{sq:!(top||o.allArch),maxW:2.6});z+=fl;}};
  // =================== 1. REPUBLIC SQUARE ===================
  (function(){const g1=fp(1431),g2=fp(75234),g3=fp(75233),a1=fp(25152),a2=fp(33),a3=fp(1159),po=fp(8),ma=fp(80),mf=fp(27635);if(!g1||!a2)return;
    const O=[15342,-9597],fd=[.741,-.672],fn=[.672,.741];// oval centre (open space between the five buildings), gallery facade direction and its normal
    const L=p=>loc(p,O,0);
    place('Republic Square',O[0],O[1],0,6,(b,d,w)=>{
      // fountain basin in front of the Gallery
      const fc=[fn[0]*88,fn[1]*88],st=[];for(let k=0;k<=10;k++){const a=-PI/2+PI*k/10;st.push([24+Math.cos(a)*11,Math.sin(a)*11]);}for(let k=0;k<=10;k++){const a=PI/2+PI*k/10;st.push([-24+Math.cos(a)*11,Math.sin(a)*11]);}
      const ang=Math.atan2(fd[1],fd[0]),tr=p=>p.map(q=>[fc[0]+q[0]*Math.cos(ang)-q[1]*Math.sin(ang),fc[1]+q[0]*Math.sin(ang)+q[1]*Math.cos(ang)]),rim=tr(st);
      b.prism(offp(rim,1.3),0,1.1,CREAMD,CREAM);b.prism(rim,0,1.25,WATER,WATER);
      for(let k=-4;k<=4;k++){const p=tr([[k*5.6,0]])[0],h=5+4.5*Math.cos(k*.7);b.cyl(p[0],p[1],1.25,1.25+h,.75,.12,6,FOAM);[-6.5,6.5].forEach(v=>{const q=tr([[k*5.6+2.8,v]])[0];b.cyl(q[0],q[1],1.25,3.6+(k&1),.5,.1,5,FOAM);});}
      // lamp posts round the oval
      for(let k=0;k<16;k++){const a=k/16*2*PI,x=Math.cos(a)*49.5,y=Math.sin(a)*15.5,X=-7.8+x*.673+y*.74,Y=2.7+x*-.74+y*.673;b.cyl(X,Y,0,7,.28,.2,5,BAS);b.ball(X,Y,7.5,.8,eve?GOLD:WHITE,6);}
    });hide.push(1431,75234,75233,25152,33,1159);
    // carpet-patterned oval (canvas texture)
    (function(){const cv=document.createElement('canvas');cv.width=512;cv.height=384;const x=cv.getContext('2d');x.fillStyle='#b9b2aa';x.fillRect(0,0,512,384);
      const el=(rx,ry,c,lw)=>{x.beginPath();x.ellipse(256,192,rx,ry,0,0,7);if(lw){x.lineWidth=lw;x.strokeStyle=c;x.stroke();}else{x.fillStyle=c;x.fill();}};
      el(250,186,'#cfc7bc');el(250,186,'#6d5a52',6);el(226,166,'#e6d5c0');el(226,166,'#a8433a',5);
      for(let k=0;k<36;k++){const a=k/36*2*PI;x.save();x.translate(256+Math.cos(a)*238,192+Math.sin(a)*176);x.rotate(a);x.fillStyle=k&1?'#a8433a':'#3f3a40';x.fillRect(-5,-5,10,10);x.restore();}
      el(196,140,'#d9a184');el(196,140,'#3f3a40',4);
      for(let k=0;k<24;k++){const a=k/24*2*PI;x.save();x.translate(256+Math.cos(a)*166,192+Math.sin(a)*116);x.rotate(a+PI/4);x.fillStyle=k&1?'#f2e6d2':'#8b2f2a';x.fillRect(-11,-11,22,22);x.restore();}
      el(128,84,'#f2e6d2');el(128,84,'#8b2f2a',5);
      for(let k=0;k<12;k++){const a=k/12*2*PI;x.save();x.translate(256,192);x.rotate(a);x.fillStyle=k&1?'#c9853f':'#8b2f2a';x.beginPath();x.moveTo(0,0);x.lineTo(104,-14);x.lineTo(118,0);x.lineTo(104,14);x.closePath();x.fill();x.restore();}
      el(40,30,'#3f3a40');el(26,19,'#e9c46a');
      const tx=new T.CanvasTexture(cv);tx.anisotropy=4;const a=52,bb=17.5,N=48,pos=[],uv=[],O=[15334.2,-9594.3],fd=[.673,-.74],fn=[.74,.673];// oval island inside the ring of traffic: the ring's two long sides run 48 m apart in the street data, so the island is 104 m by 35 m, centred on the ring
      // the square slopes about 2 m end to end, so the oval is laid on the ground point by point (three rings of triangles) instead of flat
      const z0=HT(O[0],O[1]),V=q=>{const X=q[0]*a*fd[0]+q[1]*bb*fn[0],Y=q[0]*a*fd[1]+q[1]*bb*fn[1];pos.push(X,Y,LVZ(O[0]+X,O[1]+Y)-z0+.12);uv.push(.5+q[0]*.49,.5+q[1]*.49);},RG=[0,.4,.72,1];
      for(let k=0;k<N;k++){const a0=k/N*2*PI,a1=(k+1)/N*2*PI,c0=Math.cos(a0),s0=Math.sin(a0),c1=Math.cos(a1),s1=Math.sin(a1);for(let j=0;j<3;j++){const r0=RG[j],r1=RG[j+1];[[c0*r0,s0*r0],[c0*r1,s0*r1],[c1*r1,s1*r1],[c0*r0,s0*r0],[c1*r1,s1*r1],[c1*r0,s1*r0]].forEach(V);}}
      const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(pos,3));g.setAttribute('uv',new T.Float32BufferAttribute(uv,2));g.computeVertexNormals();
      const m=new T.Mesh(g,new T.MeshStandardMaterial({map:tx,roughness:.9,side:T.DoubleSide,polygonOffset:true,polygonOffsetFactor:-3,polygonOffsetUnits:-8}));m.receiveShadow=true;m.position.set(O[0],O[1],0);m.name='Republic Square carpet';group.add(m);stats.tris+=N;stats.calls++;})();
    // History Museum / National Gallery: white-cream stone, tall arcade, taller plain block behind
    place('History Museum · National Gallery',cen(g1)[0],cen(g1)[1],0,36,(b,d,w)=>{const o=cen(g1),K=p=>loc(p,o,0);
      palace(b,d,w,K(g1),21,{col:CREAM,trim:WHITE,base:CREAMD,roof:CREAMD,arc:13,arcCol:C('#5a5048'),bay:7.2,fl:5.5,wf:.3});
      if(g2){palace(b,d,w,offp(ccw(K(g2)),3),35,{col:CREAM,trim:WHITE,base:CREAMD,roof:CREAMD,bay:7,fl:7.5,wf:.22,blind:false});}
      if(g3)palace(b,d,w,K(g3),15,{col:CREAM,trim:WHITE,base:CREAMD,roof:CREAMD,bay:6,fl:4.5});return 36.5;});
    // Government House with the clock tower
    place('Government House',a2?cen(a2)[0]:O[0],a2?cen(a2)[1]:O[1],0,46,(b,d,w)=>{const o=cen(a2),K=p=>loc(p,o,0),st={col:TUFF,trim:TUFL,base:TUFD,roof:ROOFC,arc:8.5,bay:6,fl:4.3};
      palace(b,d,w,K(a2),23,st);if(a1)palace(b,d,w,K(a1),23,st);if(a3)palace(b,d,w,K(a3),20,Object.assign({},st,{arc:0}));
      // clock tower on the projecting middle of the square-facing front (bump in footprint 33)
      const t=K([[15429,-9677]])[0],x=t[0],y=t[1];b.box(x,y,0,13,13,23.5,TUFF);b.box(x,y,23.5,14.2,14.2,1.2,TUFL);b.box(x,y,24.7,10.5,10.5,14,TUFF);b.box(x,y,38.7,11.8,11.8,1.3,TUFL);b.box(x,y,40,8.4,8.4,4.6,TUFL);b.box(x,y,44.6,9.4,9.4,.9,TUFD);b.cyl(x,y,45.5,48,5.6,0,4,ROOFC,{a0:PI/4});
      const tp=rectP(x,y,13,13,0),t2=rectP(x,y,10.5,10.5,0),t3=rectP(x,y,8.4,8.4,0);rows(d,tp,1.1,12,13,.5,SHADE,{minL:5,pad:.1});rows(w,tp,15.5,5.5,4.2,.4,WC,{minL:5});rows(d,t2,26,5.2,10.5,.3,SHADE,{minL:5,pad:.1});rows(d,t3,40.6,3.4,2.7,.5,SHADE,{minL:5,pad:.4});
      for(let i=0;i<4;i++){const a=t2[i],c=t2[(i+1)%4],ux=(c[0]-a[0])/10.5,uy=(c[1]-a[1])/10.5,mx=(a[0]+c[0])/2,my=(a[1]+c[1])/2;disc(d,mx,my,ux,uy,35,2.9,BAS,.3);disc(d,mx,my,ux,uy,35,2.45,WHITE,.42);rect(d,mx,my,ux,uy,.35,35,1.9,BAS,.55);rect(d,mx+ux*.7,my+uy*.7,ux,uy,1.5,34.85,.3,BAS,.55);}
      return 48;});
    const side=(name,i,p,H)=>{if(!p)return;const o=cen(p);place(name,o[0],o[1],0,H,(b,d,w)=>{palace(b,d,w,loc(p,o,0),H,{col:TUFL,trim:CREAM,base:TUFF,roof:ROOFC,arc:8.5,bay:6,fl:4.3});return H+1.5;});hide.push(i);};
    side('Marriott Hotel (Hotel Armenia)',80,ma,23);side('Trade Unions and Communications building',8,po,23);side('Government Building 2 (former Foreign Ministry)',27635,mf,23);
  })();
  // =================== 2. OPERA ===================
  (function(){let p=fp(74132),c=LK.opera?[LK.opera[0],-LK.opera[1]]:null,hw=50,hh=53;if(p){let x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;p.forEach(q=>{x0=Math.min(x0,q[0]);x1=Math.max(x1,q[0]);y0=Math.min(y0,q[1]);y1=Math.max(y1,q[1]);});c=[(x0+x1)/2,(y0+y1)/2];hw=(x1-x0)/2;hh=(y1-y0)/2;hide.push(74132);}if(!c)return;
    place('Opera and Ballet Theatre',c[0],c[1],0,44,(b,d,w)=>{const R=hw*.9,ey=hh/R*.985,ST=C('#a79ca0'),STD=C('#857a82'),TR=C('#e4dbd0'),RF=C('#6f8590'),e={ey:ey};
      // stage block across the middle + side wings (east-west), halls north and south
      b.box(0,0,0,hw*2,hh*.74,19,ST,0,STD);b.box(0,0,0,hw*1.78,hh*1.04,22,ST,0,STD);b.box(0,0,19,hw*2+1,hh*.74+1,1,TR);
      [[hw*2,hh*.74,0,19],[hw*1.78,hh*1.04,0,22]].forEach(k=>{const q=rectP(0,0,k[0],k[1],0);rows(w,q,3,4,5.2,.4,WC,{sq:true,minL:12});rows(w,q,9.5,6.5,5.2,.4,WC,{minL:12});});
      b.cyl(0,0,0,12,R,R,48,ST,e);b.cyl(0,0,12,13.2,R+.9,R+.9,48,TR,e);b.cyl(0,0,13.2,24,R*.88,R*.88,48,ST,e);b.cyl(0,0,24,25.2,R*.88+.9,R*.88+.9,48,TR,e);b.cyl(0,0,25.2,30,R*.74,R*.74,48,STD,e);b.cyl(0,0,30,31,R*.74+.7,R*.74+.7,48,TR,e);
      b.lathe(0,0,[[R*.74,31],[R*.6,35],[R*.36,37.5],[0,38.5]],48,RF,e);
      b.box(0,0,0,hw*.62,hh*.44,41,ST,0,RF);b.box(0,0,41,hw*.62+1.4,hh*.44+1.4,1.2,TR,0,RF);rows(d,rectP(0,0,hw*.62,hh*.44,0),35.5,4,5,.42,STD,{minL:10});
      ring(d,0,0,R,ey,32,.6,1,9.2,C('#3f3840'));ring(w,0,0,R*.88,ey,32,.46,14.6,8,WC);ring(w,0,0,R*.74,ey,32,.34,26.2,2.6,WC,{sq:true});
      // entrance steps north and south
      [1,-1].forEach(s=>{b.box(0,s*(R*ey+3),0,34,7,1.2,TR);b.box(0,s*(R*ey+1.2),0,30,4,2.2,TR);});
      return 42.2;});
  })();
  // =================== 3. CASCADE ===================
  (function(){const q=LK.cascade;if(!q||!q.length)return;const W=p=>[p[0],-p[1]],n=q.length,m0=[(q[0][0][0]+q[0][1][0])/2,-(q[0][0][1]+q[0][1][1])/2],m1=[(q[n-1][2][0]+q[n-1][3][0])/2,-(q[n-1][2][1]+q[n-1][3][1])/2];
    const LEN=Math.hypot(m1[0]-m0[0],m1[1]-m0[1]),ang=Math.atan2(m1[1]-m0[1],m1[0]-m0[0])-PI/2,wd=Math.hypot(q[0][0][0]-q[0][1][0],q[0][0][1]-q[0][1][1]),S=LEN/n,TOT=opt.ht?Math.max(40,opt.ht(m1[0],m1[1])-opt.ht(m0[0],m0[1])):118,RISE=TOT/n,X=wd/2;
    const TRV=C('#f3ecdc'),TRD=C('#ddd2ba'),TRS=C('#cbbfa5');
    // npol: the Cascade's water has its own tint (a little greener than WATER): by this the night shader lights it steady cool white-blue instead of the singing fountains' changing colours (see lmBlocks). Game look.
    const CWAT=C('#42cdea');
    const CG=place('Cascade',m0[0],m0[1],ang,TOT,(b,d,w)=>{
      for(let k=0;k<n;k++){const y0=k*S,z0=k*RISE,z1=z0+RISE,sw=X*.36,cw=X-sw,run=S*.62,ns=10;
        // terrace mass (centre) with its front wall; side stair flights; outer parapets
        b.box(0,y0+S*.14+(S*.86)/2,0,cw*2,S*.86,z1,TRV,0,TRD);
        b.box(0,y0+run+(S-run)/2,0,X*2,S-run,z1,TRV,0,TRD);
        [-1,1].forEach(s=>{for(let i=0;i<ns;i++)b.box(s*(cw+sw/2),y0+(i+.5)*run/ns,0,sw,run/ns,z0+(i+1)*RISE/(ns+1),i&1?TRD:TRS);
          b.quad([s*X,y0,0],[s*X,y0+run,0],[s*X,y0+run,z1+2],[s*X,y0,z0+2],TRV);b.quad([s*(X+1.2),y0,0],[s*(X+1.2),y0+run,0],[s*(X+1.2),y0+run,z1+2],[s*(X+1.2),y0,z0+2],TRV);b.quad([s*X,y0,z0+2],[s*X,y0+run,z1+2],[s*(X+1.2),y0+run,z1+2],[s*(X+1.2),y0,z0+2],TRD);
          b.box(s*(X+.6),y0+run+(S-run)/2,0,1.2,S-run,z1+2,TRV);});
        // front wall: carved panel, fountain niches, water sheet
        const fy=y0+S*.14;rect(d,0,fy,1,0,cw*1.72,z0+1.6,RISE-3.6,TRD,.3);[-2,-1,1,2].forEach(i=>arch(d,i*cw*.34,fy,1,0,cw*.2,z0+3,RISE*.5,C('#6b6257'),1,.5));arch(d,0,fy,1,0,cw*.3,z0+3,RISE*.68,C('#6b6257'),1,.5);rect(d,0,fy,1,0,cw*.12,z0+3,RISE*.52,CWAT,.7);rect(d,0,fy,1,0,cw*1.72,z1-2.2,.7,TRS,.5);
        b.box(0,fy-3,z0,cw*.9,5,.9,TRD,0,CWAT);
        // terrace garden: pool and planters
        const py=y0+S*.62;b.box(0,py,z1,cw*.8,S*.3,.8,TRD,0,CWAT);[-1,1].forEach(s=>{b.box(s*cw*.72,py,z1,cw*.3,S*.3,.9,TRD,0,GREEN);b.ball(s*cw*.72,py,z1+2.2,1.9,GREEN,7);});
        b.box(0,y0+S-1,z1,X*2,1,1.6,TRV);}
      // sides and back wall close the mass
      return TOT+2;});
    // npol: night floodlights per terrace. lmz (the height the night shader fades the floodlight with, see lmBlocks in world3.js) is counted from the foot of each terrace instead of the foot of the whole stair,
    // so every terrace wall is lit from its own foot (before: only the lowest one). Terrace picked per triangle from its middle along the run; not clamped here (walls run from z = 0, the shader clamps per pixel). Game look.
    CG.children.forEach(m=>{const P=m.geometry.attributes.position,z=new Float32Array(P.count);for(let i=0;i<P.count;i+=3){const k=Math.max(0,Math.min(n-1,Math.floor((P.getY(i)+P.getY(i+1)+P.getY(i+2))/3/S+1e-4)));for(let j=i;j<i+3;j++)z[j]=P.getZ(j)-k*RISE;}m.geometry.setAttribute('lmz',new T.BufferAttribute(z,1));});
    // ---- above the Cascade: the unfinished upper section, then the Monument Terrace with the obelisk ----
    // Real: obelisk to 50 years of Soviet Armenia, 1967, 65 m in all, topped by three pointed arches; a terrace edged by 15 columns; the 2008 memorial to victims of repression beside it.
    // Estimated: exact position (set on the Cascade's axis beside the mapped memorial footprint), all other sizes, colours, and the look of the unfinished part.
    const ux=(m1[0]-m0[0])/LEN,uy=(m1[1]-m0[1])/LEN,GAP=205,hz=(x,y)=>opt.ht?opt.ht(x,y):0,zc=hz(m1[0],m1[1]),CON=C('#b9b5ae'),COND=C('#99958e'),EARTH=C('#c9ab7d');
    place('',m1[0],m1[1],ang,10,(b,d)=>{const ns=6,L=GAP/ns;for(let k=0;k<ns;k++){const y=(k+.5)*L,zt=hz(m1[0]+ux*(y+L/2),m1[1]+uy*(y+L/2))-zc;
        b.box(0,y,-12,wd*.92,L,zt+12-1.5,EARTH,0,EARTH);b.box(0,y+L*.3,-12,wd*.62,L*.4,zt+12+1.2,CON,0,COND);
        [-1,1].forEach(s=>{b.box(s*wd*.4,y,-12,3,L,zt+12+.6,COND);for(let i=0;i<3;i++)b.box(s*wd*.22,y-L*.3+i*L*.3,zt-1,.8,.8,4.5+((k+i)%3),CON);});}
      return 10;});labels.pop();
    const tx=m1[0]+ux*(GAP+38),ty=m1[1]+uy*(GAP+38);
    place('50 Years Monument',tx,ty,ang,65,(b,d)=>{const PL=C('#e4dccb'),PLD=C('#cfc5b0'),ST=C('#8f8a86'),STD=C('#6f6a68'),GLD=C('#e9c25a');
      b.box(0,0,-14,wd*1.3,76,14.6,PL,0,PLD);b.box(0,-38,-14,wd*1.3,1.2,15.8,PL);           // the bare terrace and its front parapet
      for(let i=0;i<15;i++)b.box((i-7)*wd*1.22/14,-33,.6,1.1,1.1,5.2,PL,0,PLD);               // 15 columns along the edge
      b.box(0,6,.6,13,13,2.4,PLD,0,PL);b.box(0,6,3,8,8,1.6,STD);                               // plinth
      b.cyl(0,6,4.6,56,2.5,1.7,4,ST,{a0:PI/4,cap:false});                                       // tapering square shaft
      for(let k=0;k<3;k++){const a=k/3*2*PI+PI/2,cx=Math.cos(a)*1.5,cy=6+Math.sin(a)*1.5;       // crown: three pointed arches
        b.cyl(cx,cy,56,62,1.25,1.05,4,GLD,{a0:a,cap:false});b.cyl(cx,cy,62,65,1.05,0,4,GLD,{a0:a});}
      return 67;});
  })();
  // =================== 4. MATENADARAN ===================
  (function(){const p=fp(6529),lm=LM.find(l=>l.i===6529);if(!p&&!lm)return;let o=p?obb(p):{c:[lm.c[0],-lm.c[1]],ang:-PI/4,hl:25,hw:19},ang=o.ang;
    // the front looks away from the newer wing behind (footprint 6530); default south-west
    const q=fp(6530),bk=q?cen(q):[o.c[0]+70,o.c[1]+70],f=[Math.sin(ang),-Math.cos(ang)];if(f[0]*(bk[0]-o.c[0])+f[1]*(bk[1]-o.c[1])>0)ang+=PI;
    if(p)hide.push(6529);
    place('Matenadaran',o.c[0],o.c[1],ang,34,(b,d,w)=>{const hl=Math.max(22,o.hl*.92),hw=Math.max(14,o.hw*.8),BS=C('#7c7a84'),BSD=C('#5f5d67'),BSL=C('#9e9ca4'),Z=7,H=24;
      // stepped terrace towards the avenue (front = -y)
      b.box(0,-6,0,hl*2+16,hw*2+34,2.4,BSL,0,C('#bcb9bd'));b.box(0,-3,2.4,hl*2+9,hw*2+22,2.3,BSL,0,C('#bcb9bd'));b.box(0,0,4.7,hl*2+4,hw*2+10,2.3,BSL,0,C('#bcb9bd'));
      for(let i=0;i<7;i++)b.box(0,-hw-6-22+i*2.4-1,0,18,2.6,(i+1)*1,C('#bcb9bd'));
      // main block: central part taller, flat cornices
      b.box(0,0,Z,hl*2,hw*2,H-3,BS,0,BSD);b.box(0,0,Z+H-3,hl*2+1.2,hw*2+1.2,1.2,BSL,0,BSD);b.box(0,0,Z,hl*.9,hw*2+2.4,H,BS,0,BSD);b.box(0,0,Z+H,hl*.9+1.4,hw*2+3.6,1.4,BSL,0,BSD);
      const fy=-hw-1.2;arch(d,0,fy,1,0,hl*.36,Z,H-4.5,C('#2e2c33'),1.15,.35);arch(w,0,fy,1,0,hl*.2,Z,H-9,WC,1.15,.6);
      [-1,1].forEach(s=>{[.56,.82].forEach(t=>{arch(d,s*hl*t,-hw,1,0,hl*.17,Z+2.5,H-9.5,BSD,1.15,.35);arch(d,s*hl*t,-hw,1,0,hl*.1,Z+3.5,H-12.5,C('#4b4952'),1.15,.5);});});
      rows(w,rectP(0,0,hl*2,hw*2,0).slice(1).concat([[-hl,-hw]]),Z+4,H-12,6.5,.22,WC,{minL:8,pt:1.15});
      // six scholars along the front, Mashtots and his pupil on the lower terrace
      for(let i=0;i<6;i++){const x=(i<3?-1:1)*hl*(.33+.2*(i%3)),y=-hw-3.6;b.box(x,y,Z,2,2,1.6,BSL);b.cyl(x,y,Z+1.6,Z+5.6,.9,.6,6,BSD);b.ball(x,y,Z+6.1,.65,BSD,6);}
      const my=-hw-15;b.box(0,my,4.7,9,5,2.2,BSL);b.box(-.6,my+1.6,6.9,2.6,.9,7.5,BS);b.cyl(-.6,my-.4,6.9,10.6,1.6,1.1,7,BSD);b.ball(-.6,my-.4,11.3,.95,BSD,6);b.cyl(2.6,my-.6,6.9,8.9,1.2,.8,6,BSD);b.ball(2.6,my-.6,9.5,.75,BSD,6);
      return Z+H+1.4;});
  })();
  // =================== 5a. SAINT GREGORY THE ILLUMINATOR CATHEDRAL (54 m) ===================
  (function(){const p=fp(4),lm=LM.find(l=>l.i===4);let c=LK.cath?[LK.cath[0],-LK.cath[1]]:lm?[lm.c[0],-lm.c[1]]:null,ang=0,hl=49.5;if(p){const o=obb(p),a=cen(p);c=o.c;ang=o.ang;hl=o.hl;
      // the wide main church is the east part: point +x at the heavier end (vertex centroid is biased to the detailed west end, so use the area test on halves)
      const l=loc(p,c,ang);let wE=0,wW=0;l.forEach(q=>{if(q[0]>0)wE=Math.max(wE,Math.abs(q[1]));});const hx=l.filter(q=>q[0]<-hl*.8).reduce((m,q)=>Math.max(m,Math.abs(q[1])),0),hx2=l.filter(q=>q[0]>hl*.8).reduce((m,q)=>Math.max(m,Math.abs(q[1])),0);if(hx>hx2)ang+=PI;hide.push(4);}if(!c)return;
    place('Saint Gregory the Illuminator Cathedral',c[0],c[1],ang,54,(b,d,w)=>{const s=hl/49.5,ST=C('#ecb88c'),STD=C('#d99a6c'),RF=C('#c97f55'),TR=C('#f6d9b6'),G=new Bld(),cx=19;
      const B=(x,y,z,sx,sy,h,col,top)=>b.box(x*s,y*s,z,sx*s,sy*s,h,col,0,top);
      B(0,0,0,101,66,1.6,TR,C('#e7cfae'));// platform
      B(cx,0,1.6,46,46,15,ST,RF);B(cx,0,1.6,60,25,22,ST);B(cx,0,1.6,25,62,22,ST);b.gable(cx*s,0,60*s,25*s,23.6,6.5,RF,true,ST);b.gable(cx*s,0,25*s,62*s,23.6,6.5,RF,false,ST);
      b.cyl(cx*s,0,23.6,29.5,13.2*s,13.2*s,12,ST);b.cyl(cx*s,0,29.5,41,11.4*s,11.4*s,12,ST);b.cyl(cx*s,0,41,42,12.3*s,12.3*s,12,TR);b.cyl(cx*s,0,42,52.4,12.3*s,0,12,RF);b.box(cx*s,0,52.2,.5,.5,1.8,GOLD);b.box(cx*s,0,53,.5,1.5,.4,GOLD);
      ring(w,cx*s,0,11.4*s,1,12,.34,31,8.6,WC);
      // gable fronts: portal and tall window on each of the four arms
      [[cx+30,0,0,1],[cx-30,0,0,-1],[cx,31,-1,0],[cx,-31,1,0]].forEach(k=>{arch(d,k[0]*s,k[1]*s,k[2],k[3],5.5,1.6,7.5,SHADE,1,.35);arch(w,k[0]*s,k[1]*s,k[2],k[3],2.6,11.5,9.5,WC,1,.35);[-7.5,7.5].forEach(t=>arch(w,(k[0]+k[2]*t)*s,(k[1]+k[3]*t)*s,k[2],k[3],1.8,7,9,WC,1,.35));});
      rows(w,rectP(cx*s,0,46*s,46*s,0),5,7,7.5,.26,WC,{minL:8});
      // narthex link, two chapels and the belfry at the west end
      B(-18,0,1.6,26,18,10,ST,RF);[-1,1].forEach(t=>{B(-27,t*20,1.6,22,17,10.5,ST);b.gable(-27*s,t*20*s,22*s,17*s,12.1,4,RF,true,ST);b.cyl(-27*s,t*20*s,13.5,19,4.6*s,4.6*s,8,ST);b.cyl(-27*s,t*20*s,19,26,5.2*s,0,8,RF);ring(w,-27*s,t*20*s,4.6*s,1,8,.3,14.5,3.6,WC);arch(d,-38*s,t*20*s,0,-1,3.6,1.6,5.5,SHADE,1,.35);});
      B(-43.5,0,1.6,11,11,9,ST);[[-1,-1],[1,-1],[1,1],[-1,1]].forEach(k=>B(-43.5+k[0]*4.2,k[1]*4.2,10.6,2.2,2.2,8,ST));B(-43.5,0,18.6,11.6,11.6,1,TR);b.cyl(-43.5*s,0,19.6,29,7.4*s,0,4,RF,{a0:PI/4});arch(d,-49*s,0,0,-1,4.5,1.6,6.5,SHADE,1,.35);b.ball(-43.5*s,0,14.5,1.5,GOLD,6);
      return 54;});
  })();
  // =================== 5b. MOTHER ARMENIA (29 m pedestal + 22 m statue) ===================
  (function(){if(!LK.mother)return;const c=[LK.mother[0],-LK.mother[1]],p=fp(16905);let ang=-PI*.6,half=17;if(p){const o=obb(p);half=(o.hl+o.hw)/2;const t=LK.opera?[LK.opera[0]-c[0],-LK.opera[1]-c[1]]:[-1,-1];let best=-1e9;for(let k=0;k<4;k++){const a=o.ang+k*PI/2,dd=Math.cos(a)*t[0]+Math.sin(a)*t[1];if(dd>best){best=dd;ang=a;}}hide.push(16905);}
    place('Mother Armenia',c[0],c[1],ang,51,(b,d,w)=>{const BN=C('#5c5761'),K=COPPER,KD=C('#96583a');
      b.box(0,0,0,half*2,half*2,5,BAS,0,BASL);b.box(0,0,5,half*1.5,half*1.5,5,BAS,0,BASL);b.box(half*.9,0,0,half*.5,10,2.5,BASL);
      b.cyl(0,0,10,27,half*.74,half*.52,4,BAS,{a0:PI/4});b.cyl(0,0,27,29,half*.6,half*.6,4,BN,{a0:PI/4});
      [13,17,21].forEach(z=>b.cyl(0,0,z,z+.8,half*(.74-.22*(z-10)/17)+.25,half*(.74-.22*(z-9.2)/17)+.25,4,BN,{a0:PI/4,cap:false}));
      const pp=rectP(0,0,half*1.5,half*1.5,0);rows(d,pp,1,6,half*1.5,.22,C('#2a272d'),{minL:5,pad:.1});rows(w,rectP(0,0,half*2,half*2,0),1.4,2.4,5,.4,WC,{sq:true,minL:5});
      // statue: robe, torso, head, arms, the sword held level across the body, shield at the feet
      b.lathe(0,0,[[3.5,29],[3,33],[2.5,38],[2.1,41.5],[2.5,44],[2.7,45.8],[1.2,46.6],[.9,47.6]],12,K);b.ball(0,0,49.2,1.75,K,10);b.cyl(-.3,0,49.6,51,1.5,.9,8,KD);
      b.box(0,0,45,2.6,6.4,1.6,K);[-1,1].forEach(s=>{b.beam([0,s*3,45.6],[2.2,s*3.4,42.6],1.3,K);b.beam([2.2,s*3.4,42.6],[3.4,s*2.6,41.6],1.1,K);});
      b.beam([3.5,-8.5,41.5],[3.5,8.5,41.5],.9,C('#d6a06e'),.5);b.box(3.5,-6.2,40.5,.7,.7,2,KD);b.beam([3.5,-8.5,41.5],[3.5,-6.2,41.5],1.1,KD);
      disc(b,3.1,0,0,1,31.6,2.5,KD,.6,12);
      return 51;});
  })();
  // =================== 5c. TV TOWER (311.7 m) ===================
  (function(){if(!LK.tv)return;const c=[LK.tv[0],-LK.tv[1]];
    place('TV tower',c[0],c[1],0,311.7,(b,d,w)=>{const pr=[[0,44],[20,30],[45,19.5],[71,13],[100,10],[137,7.6],[165,5.4],[190,3.6]],R=z=>{for(let i=0;i<pr.length-1;i++)if(z<=pr[i+1][0]){const t=(z-pr[i][0])/(pr[i+1][0]-pr[i][0]);return pr[i][1]+(pr[i+1][1]-pr[i][1])*t;}return 3.6;},
        zs=[0,12,24,36,48,60,71,86,100,112,125,137,151,165,178,190],P=(k,z)=>{const a=PI/2+k*2*PI/3,r=R(z);return[Math.cos(a)*r,Math.sin(a)*r,z];};
      for(let i=0;i<zs.length-1;i++){const z0=zs[i],z1=zs[i+1],col=i&1?WHITE:RED,t=2.6-1.7*z0/190;for(let k=0;k<3;k++){b.beam(P(k,z0),P(k,z1),t,col,t*.94);b.beam(P(k,z1),P(k+1,z1),t*.55,col);b.beam(P(k,z0),P(k+1,z1),t*.45,col);b.beam(P(k+1,z0),P(k,z1),t*.45,col);}}
      b.cyl(0,0,0,7,15,13,12,GREYC,{top:C('#70747c')});b.cyl(0,0,7,137,2.6,2.2,8,GREYC);
      b.cyl(0,0,71,73,11,15,16,WHITE,{cap:false});b.cyl(0,0,73,78,15,15,16,GREYC);b.cyl(0,0,78,80,15,10,16,WHITE);ring(w,0,0,15,1,16,.8,74,3,WC,{sq:true});
      b.cyl(0,0,137,138.5,7,10,12,WHITE,{cap:false});b.cyl(0,0,138.5,142,10,10,12,GREYC);b.cyl(0,0,142,143.5,10,6,12,WHITE);ring(w,0,0,10,1,12,.8,139,2.4,WC,{sq:true});
      const az=[190,212,234,256,276,294,311.7];for(let i=0;i<6;i++)b.cyl(0,0,az[i],az[i+1],2.6-i*.36,2.6-(i+1)*.36,6,i&1?RED:WHITE);b.ball(0,0,311.7,.9,RED,6);
      return 311.7;});
  })();
  // =================== 6a. GENOCIDE MEMORIAL, TSITSERNAKABERD ===================
  (function(){const p=fp(67784),m=fp(68872);if(!p)return;const c=cen(p),R=p.reduce((s,q)=>s+Math.hypot(q[0]-c[0],q[1]-c[1]),0)/p.length,mc=m?cen(m):[c[0]-180,c[1]-20],ang=Math.atan2(mc[1]-c[1],mc[0]-c[0]);hide.push(67784);
    place('Genocide Memorial (Tsitsernakaberd)',c[0],c[1],ang,44,(b,d,w,g)=>{const SL=C('#8d8b90'),SLD=C('#6b6970'),PV=C('#a9a7a8');
      b.cyl(0,0,0,.5,R+7,R+7,24,PV);b.cyl(0,0,.5,.7,R-5.5,R-5.5,24,SLD);
      for(let k=0;k<12;k++){const a=(k+.5)/12*2*PI,ca=Math.cos(a),sa=Math.sin(a),wb=R*.44,wt=R*.33,V=(r,s,z)=>[ca*r-sa*s,sa*r+ca*s,z],ro=R+1.5,ri=R-.8,to=R-3.6,ti=R-5.4,H=10.5;
        const q=[V(ro,-wb/2,.5),V(ro,wb/2,.5),V(ri,wb/2,.5),V(ri,-wb/2,.5),V(to,-wt/2,H),V(to,wt/2,H),V(ti,wt/2,H),V(ti,-wt/2,H)];
        b.quad(q[0],q[1],q[5],q[4],SL);b.quad(q[2],q[3],q[7],q[6],SLD);b.quad(q[1],q[2],q[6],q[5],SL);b.quad(q[3],q[0],q[4],q[7],SL);b.quad(q[4],q[5],q[6],q[7],SLD);}
      b.cyl(0,0,.7,1.1,2.2,1.8,10,SLD);g.cyl(0,0,1.1,3.6,1,0,7,WC);g.ball(0,0,1.5,.9,WC,7);
      // split spire, 44 m, set beside the ring on the museum side (side is a guess)
      const sx=R+22,sy=14,GR=C('#b9b7b6'),GRD=C('#96949a');
      [[[-3.6,.5],[3.6,.5],[0,5],[0,.7,44]],[[-2.6,-.5],[2.6,-.5],[0,-3.4],[0,-.6,35]]].forEach(t=>{const A=[sx+t[0][0],sy+t[0][1],.5],Bq=[sx+t[1][0],sy+t[1][1],.5],Cq=[sx+t[2][0],sy+t[2][1],.5],Tp=[sx+t[3][0],sy+t[3][1],t[3][2]];b.tri(A,Bq,Tp,GRD);b.tri(Bq,Cq,Tp,GR);b.tri(Cq,A,Tp,GR);});
      b.cyl(sx,sy,0,.5,7,7,12,PV);
      return 44;});
  })();
  // =================== 6b. BLUE MOSQUE ===================
  (function(){const p=fp(8555);if(!p)return;const o=obb(p),q=fp(322);let ang=o.ang;const ct=q?cen(q):[o.c[0],o.c[1]+40],f=[-Math.sin(ang),Math.cos(ang)];if(f[0]*(ct[0]-o.c[0])+f[1]*(ct[1]-o.c[1])<0)ang+=PI;hide.push(8555);
    place('Blue Mosque',o.c[0],o.c[1],ang,24,(b,d,w)=>{const BR=C('#dcb98e'),BRD=C('#c49a6c'),TL=C('#2f7fc4'),hl=o.hl,hw=o.hw;
      b.box(0,0,0,hl*2,hw*2,6.5,BR,0,BRD);b.box(0,0,0,20,hw*2+3,10.5,BR,0,BRD);b.box(0,hw+1.2,0,12,2.6,13.5,BR,0,TURQ);
      arch(d,0,hw+2.5,-1,0,8,.4,11.5,TL,1.25,.3);arch(d,0,hw+2.5,-1,0,5.2,.4,9,C('#2a2630'),1.25,.5);rect(d,0,hw+2.5,-1,0,11,12.2,.9,GOLD,.3);
      rows(d,[[-hl,hw],[-10,hw]].concat([[-10,hw+.01],[-hl,hw+.01]]),.6,4.4,5.2,.6,C('#3a2c2a'),{minL:8,pt:1.25});rows(d,[[10,hw],[hl,hw],[hl,hw+.01],[10,hw+.01]].reverse(),.6,4.4,5.2,.6,C('#3a2c2a'),{minL:8,pt:1.25});
      b.cyl(0,0,10.5,12.5,7.2,7.2,16,BR);ring(d,0,0,7.2,1,16,.5,10.8,1.4,TL,{sq:true});b.lathe(0,0,[[7.2,12.5],[7.6,14],[7.1,16],[5.6,17.8],[3.4,19.2],[1.2,19.9],[0,20.2]],16,TURQ);b.cyl(0,0,20,21.5,.25,.1,5,GOLD);
      // minaret (24 m) at the end of the hall wing (which end is a guess)
      const mx=hl-3;b.cyl(mx,0,0,7,2.4,2.4,8,BR);b.cyl(mx,0,7,19,1.7,1.5,10,TURQ);[9.5,13,16.5].forEach(z=>b.cyl(mx,0,z,z+.9,1.75,1.75,10,GOLD,{cap:false}));b.cyl(mx,0,19,19.8,1.6,2.6,10,BR,{cap:false});b.cyl(mx,0,19.8,20.6,2.6,2.6,10,BRD);b.cyl(mx,0,20.6,22.6,1.2,1.2,8,TL);b.lathe(mx,0,[[1.35,22.6],[1.2,23.3],[.5,23.8],[0,24]],8,TURQ);
      return 24;});
  })();
  // =================== 6c. SPORTS AND CONCERT COMPLEX ===================
  (function(){const p=fp(365);if(!p)return;const c=cen(p);hide.push(365);
    place('Sports and Concert Complex',c[0],c[1],0,40,(b,d,w)=>{const l=ccw(loc(p,c,0)),CO=C('#e2ded5'),COD=C('#c2bdb2'),GL=C('#55687a'),sc=k=>l.map(q=>[q[0]*k,q[1]*k]);
      b.prism(l,0,7,CO,COD);rows(w,l,2,3.4,7,.7,WC,{sq:true,minL:14});
      const K=.8;b.cyl(0,0,7,14,62*K,58*K,36,CO,{top:COD});ring(w,0,0,60*K,1,36,.7,8.6,3.6,WC,{sq:true});
      b.cyl(0,0,14,27,50*K,54*K,36,COD,{top:CO});b.cyl(0,0,27,31,54*K,36*K,36,CO);b.cyl(0,0,31,36,30*K,26*K,24,COD,{top:CO});
      for(let k=0;k<36;k++){const a=k/36*2*PI,ca=Math.cos(a)*K,sa=Math.sin(a)*K;b.beam([ca*49,sa*49,14],[ca*56.5,sa*56.5,28.5],1.9,CO);b.beam([ca*56,sa*56,28.5],[ca*31,sa*31,33.5],1.4,WHITE);}
      return 37;});
  })();
  group.userData={stats:stats};
  return{group:group,hide:hide,labels:labels,stats:stats,mats:{win:mWin,glow:mGlow}};
}


// made by scripts/assets_tex.py from the Poly Haven CC0 files (see main/handoff.md)
const TEXM={"sandstone_blocks_04":{"m":2.4,"avg":[0.5311,0.4193,0.2287],"rough":0.879},"concrete_slab_wall_02":{"m":3.0,"avg":[0.2183,0.2004,0.1646],"rough":0.862},"painted_plaster_wall":{"m":2.5,"avg":[0.4562,0.4166,0.3941],"rough":0.919},"asphalt_01":{"m":3.0,"avg":[0.11,0.0847,0.0635],"rough":0.77},"concrete_pavement_02":{"m":2.5,"avg":[0.2489,0.2106,0.1672],"rough":0.784},"corrugated_iron":{"m":2.0,"avg":[0.4325,0.4786,0.4588],"rough":0.702},"bitumen":{"m":3.0,"avg":[0.0459,0.0381,0.0334],"rough":0.938},"dirt_aerial_03":{"m":9.0,"avg":[0.2178,0.1278,0.0771],"rough":0.804}},SKYM={"kloofendal_43d_clear_puresky":{"az":3.7705,"el":0.7517,"med":0.255,"hz":[0.34,0.449,0.621]},"rosendal_park_sunset_puresky":{"az":3.746,"el":0.0153,"med":0.711,"hz":[1.094,1.125,1.625]}};

// generated by scripts/assets_bcars.py (Blender, by script): Yerevan street car set, generic shapes, no brands


// street furniture kit, made by scripts/assets_props.py in Blender 5.3.0 (own shapes; AO baked per vertex)


// ===== world3_props.js — Yerevan street furniture (track bprops): lamps, benches, bins, bus shelters, pulpulak fountains, kiosks, bollards, name posts, tree guards, café terraces =====
// Shapes: props_k.js (PKIT), modelled in Blender by scripts/assets_props.py (own shapes, no downloads, no real names or logos).
// Positions: street lamps keep the generated positions of the far lamps, bus stops and trees are mapped, cafés and metro stations are the life game's places;
// everything else is generated by the hash rules below (game rules, not mapped data). Placed once per visit (prpPlace), drawn by prpInit.
// Drawing: all props near the camera are merged into one mesh (one draw call, colour per vertex), plus one mesh each for lamp glass, shelter glass and the
// light pools of the path lamps — 4 draw calls (+1 in the shadow pass) instead of one per prop type. The mesh is rebuilt when the camera centre moves 20 m.
// Small props show within 150 m of the camera centre, shelters and kiosks within 320 m; street lamps within 150 m swap to the detailed model (the simple far lamp is hidden there).
let PRPK=null,PRPL=null,PRPG=null;
function prpKit(){if(PRPK)return PRPK;if(typeof PKIT==='undefined')return null;const b=s=>{const a=atob(s),u=new Uint8Array(a.length);for(let i=0;i<a.length;i++)u[i]=a.charCodeAt(i);return u;},K={list:[],ix:{}};
  PKIT.forEach((k,n)=>{const q=new Int16Array(b(k.p).buffer),P=new Float32Array(k.v*3),c=b(k.c),a=b(k.a),C=new Uint16Array(k.v*3);for(let i=0;i<k.v*3;i++)P[i]=q[i]/1000;
    // colour: sRGB byte to linear, darkened by the baked ambient occlusion (same as kitMesh in life_rooms.js)
    for(let i=0;i<k.v;i++){const ao=Math.pow(a[i]/255,1.5);for(let j=0;j<3;j++)C[i*3+j]=Math.round(Math.pow(c[i*3+j]/255,2.2)*ao*65535);}
    const o={n:k.n,v:k.v,t:k.t,P,N:new Int8Array(b(k.nm).buffer),C,I:new Uint16Array(b(k.i).buffer),l:-1,g:-1};K.list.push(o);K.ix[k.n]=n;});
  K.list.forEach(o=>{if(K.ix[o.n+'_l']!==undefined)o.l=K.ix[o.n+'_l'];if(K.ix[o.n+'_g']!==undefined)o.g=K.ix[o.n+'_g'];});return PRPK=K;}

// placement, run in slices of a few ms per frame (a generator) so the start is not held up: entries in 64 m cells, stride 7 = kit, x, y, z, heading, size class (0 small, 1 large, 2 path lamp with its own light pool), far-lamp ref (block*65536+index or -1)
function* prpPlace(lampBlocks){const K=prpKit();let t0=performance.now(),tw=t0;const cells=new Map(),occ=new Map(),bnc=[],cnt={};
  // walk a list, giving the frame back every 256 items
  const each=function*(A,fn){for(let i=0;i<A.length;i++){fn(A[i],i);if((i&15)===15&&performance.now()-tw>5){yield;tw=performance.now();}}};
  const h32=(a,b,c)=>{let h=(a*374761393+b*668265263+c*2246822519)>>>0;h=Math.imul(h^(h>>>13),1274126177)>>>0;return ((h^(h>>>16))>>>0)/4294967296;};
  const add=(nm,x,y,z,h,cls,lr)=>{const k=K.ix[nm];if(k===undefined)return;const key=Math.floor(x/64)*100003+Math.floor(y/64);let a=cells.get(key);if(!a)cells.set(key,a=[]);a.push(k,x,y,z,h,cls,lr===undefined?-1:lr);cnt[nm]=(cnt[nm]||0)+1;};
  // occupancy: a prop keeps a circle of the pavement free for itself (4 m cells)
  const free=(x,y,r)=>{const i0=Math.floor((x-r-3)/4),i1=Math.floor((x+r+3)/4),j0=Math.floor((y-r-3)/4),j1=Math.floor((y+r+3)/4);for(let i=i0;i<=i1;i++)for(let j=j0;j<=j1;j++){const a=occ.get(i*100003+j);if(a)for(let q=0;q<a.length;q+=3){const dx=a[q]-x,dy=a[q+1]-y,rr=a[q+2]+r;if(dx*dx+dy*dy<rr*rr)return false;}}return true;},
    take=(x,y,r)=>{const k=Math.floor(x/4)*100003+Math.floor(y/4);let a=occ.get(k);if(!a)occ.set(k,a=[]);a.push(x,y,Math.min(r,3));},
    put=(nm,x,y,z,h,r,cls,lr)=>{if(!free(x,y,r))return false;take(x,y,r);add(nm,x,y,z,h,cls,lr);return true;};
  // street segments (the 12 m height samples the asphalt uses) in 40 m cells, for snapping things to the nearest pavement
  const SH=new Map(),zAt=(s,d)=>{const f=Math.max(0,Math.min(s.n-1e-6,d/s.l*s.n)),k=Math.floor(f);return s.z[k]+(s.z[k+1]-s.z[k])*(f-k);};
  const SM=new Map();yield* each(roads,(r,ri)=>{if(!r.sg)return;r.sg.forEach(s=>{for(let d=0;d<=s.l+20;d+=20){const dd=Math.min(d,s.l),key=Math.floor((s.x+s.ux*dd)/40)*100003+Math.floor((s.y+s.uy*dd)/40);for(const H of r.c<3?[SH,SM]:[SH]){let a=H.get(key);if(!a)H.set(key,a=[]);if(a[a.length-3]!==s)a.push(s,r,ri);}}});});
  const near=(x,y,md,cmax)=>{let best=null;const H=cmax<3?SM:SH,ci=Math.floor(x/40),cj=Math.floor(y/40);for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++){const L=H.get((ci+a)*100003+cj+c);if(!L)continue;for(let q=0;q<L.length;q+=3){const s=L[q],r=L[q+1];if(r.c>cmax)continue;const ex=x-s.x,ey=y-s.y;if(ex>s.l+md+30||ex<-s.l-md-30||ey>s.l+md+30||ey<-s.l-md-30)continue;const t=Math.max(0,Math.min(s.l,(x-s.x)*s.ux+(y-s.y)*s.uy)),px=x-s.x-s.ux*t,py=y-s.y-s.uy*t,d=Math.hypot(px,py)-r.w/2;if(d<md){md=d;best={s,r,ri:L[q+2],t,sd:(-px*s.uy+py*s.ux)>=0?1:-1,d};}}}return best;};
  const both=r=>!(r.tw>=0)&&!r.pr,HD=s=>Math.atan2(s.uy,s.ux);
  // a point on a pavement: side sd (-1 = the lamp side), off = metres out from the carriageway edge; z = pavement level as the street lamps use
  const pav=(r,s,d,sd,off)=>{const o=sd*(r.w/2+off);return [s.x+s.ux*d-s.uy*o,s.y+s.uy*d+s.ux*o,zAt(s,d)+LZ-.2];};
  const segAt=(S,D)=>{for(const s of S)if(D<s.d0+s.l)return s;return S[S.length-1];};
  // 1 bus stops (mapped): the shelter model (frame as the old box shelter, so people still sit at y = -0.45) or the sign on its own
  (roadStatics.bst||[]).forEach((b,bi)=>{const n=near(b[0],b[1],8,9),z=n?zAt(n.s,n.t)+LZ-.2:HT(b[0],b[1])+LZ,c=Math.cos(b[2]),sn=Math.sin(b[2]),L=(lx,ly)=>[b[0]+lx*c-ly*sn,b[1]+lx*sn+ly*c];
    if(b[3]){take(b[0],b[1],2.6);add('shelter',b[0],b[1],z,b[2],1);const p=L(-2.4,-.3);if(h32(bi,7,1)<.7)put('bin',p[0],p[1],z,b[2],.3,0);}else{const p=L(0,.3);take(p[0],p[1],.6);add('stop_sign',p[0],p[1],z,b[2],1);}});
  // 2 street lamps: the detailed model at the far lamps' own positions
  (lampBlocks||[]).forEach((a,bi)=>{for(let i=0;i<a.length/4;i++){take(a[i*4],a[i*4+1],.7);add('lamp_av',a[i*4],a[i*4+1],a[i*4+2],a[i*4+3],0,bi*65536+i);}});
  // 3 driveways: where a back street or yard lane meets a main street, its crossing of the pavement stays clear
  yield* each(minor,p=>{if(p.length<2)return;[p[0],p[p.length-1]].forEach(e=>{const n=near(e[0],e[1],6,2);if(!n)return;const w=(p.w||5.5)/2+.8;for(const off of [.6,1.8,3])take(...pav(n.r,n.s,n.t,n.sd,off).slice(0,2),w);});});
  // 4 street trees on a pavement get a tuff tree guard (trees are mapped)
  yield* each(green().t,q=>{const n=near(q[0],q[1],3.6,2);if(!n||n.d<.5)return;take(q[0],q[1],.9);add('tree_guard',q[0],q[1],zAt(n.s,n.t)+LZ-.2,HD(n.s),0);});
  // 5 cafés (life-game places of kind Eat, about 45 % of them, game rule): two or three tables with chairs on the pavement in front, door kept clear
  let POI=[];try{POI=JSON.parse(document.getElementById('poi').textContent);}catch(e){}
  if(typeof LXD!=='undefined'&&LXD.doors)LXD.doors.forEach(d=>{const p=POI[d[0]];if(p){p.dx=d[1];p.dy=d[2];}});
  const W7=new Map();yield* each(FPATH,(p,pi)=>{if(p.w<6)return;for(let i=0;i+1<p.length;i++){const A=p[i],B=p[i+1],l=Math.hypot(B[0]-A[0],B[1]-A[1]);for(let d=0;d<=l+20;d+=20){const f=Math.min(1,d/(l||1)),key=Math.floor((A[0]+(B[0]-A[0])*f)/40)*100003+Math.floor((A[1]+(B[1]-A[1])*f)/40);let a=W7.get(key);if(!a)W7.set(key,a=[]);if(a[a.length-1]!==i||a[a.length-2]!==pi)a.push(pi,i);}}});
  const nearW=(x,y,md)=>{let best=null;const ci=Math.floor(x/40),cj=Math.floor(y/40);for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++){const L=W7.get((ci+a)*100003+cj+c);if(!L)continue;for(let q=0;q<L.length;q+=2){const p=FPATH[L[q]],A=p[L[q+1]],B=p[L[q+1]+1],l=Math.hypot(B[0]-A[0],B[1]-A[1])||1,ux=(B[0]-A[0])/l,uy=(B[1]-A[1])/l,t=Math.max(0,Math.min(l,(x-A[0])*ux+(y-A[1])*uy)),px=x-A[0]-ux*t,py=y-A[1]-uy*t,d=Math.hypot(px,py);if(d<md){md=d;best={A,ux,uy,t,sd:(-px*uy+py*ux)>=0?1:-1,d};}}}return best;};
  yield* each(POI,(o,oi)=>{if(o[0]!==0||h32(oi,3,5)>=.45)return;const x=o.dx!==undefined?o.dx:o[1],y=o.dy!==undefined?o.dy:-o[2],nm=h32(oi,4,5)<.5?'cafe_u':'cafe',ns=h32(oi,5,5)<.4?3:2;
    const w=nearW(x,y,12);if(w){const hh=Math.atan2(w.uy,w.ux);[-2.6,2.6,-5.2].slice(0,ns).forEach(dd=>{const t=w.t+dd,o2=w.sd*2.2,px=w.A[0]+w.ux*t-w.uy*o2,py=w.A[1]+w.uy*t+w.ux*o2;put(nm,px,py,HT(px,py)+LZ-.04,hh,1.1,0);});return;}
    const n=near(x,y,16,2);if(!n||n.d<2)return;[-2.7,2.7,-5.4].slice(0,ns).forEach(dd=>{const d=n.t+dd;if(d<1||d>n.s.l-1)return;const p=pav(n.r,n.s,d,n.sd,2.75);put(nm,p[0],p[1],p[2],HD(n.s),1.1,0);});});
  // 6 metro stations (life-game places of kind Metro): a newspaper kiosk and, at about half of them, a plain kiosk on the pavement nearby (game rule)
  POI.forEach((o,oi)=>{if(o[0]!==5)return;const n=near(o[1],-o[2],30,2);if(!n)return;[[6,'kiosk_news'],[-6,'kiosk']].forEach((q,qi)=>{if(qi&&h32(oi,6,1)<.5)return;const d=n.t+q[0];if(d<1||d>n.s.l-1)return;const p=pav(n.r,n.s,d,n.sd,2.6);put(q[1],p[0],p[1],p[2],HD(n.s)+(n.sd<0?0:Math.PI),1.3,1);});});
  // 7 along the main streets (game rules): 6 m slots, nothing within 10 m of a street end (crossings), a bench about every 85 m on avenues (150 m on streets) with a bin
  //   beside it, a bin by some lamps; street-name posts 9.6 m from about half the street ends; three bollards by every zebra crossing of the avenues
  yield* each(roads,(r,ri)=>{if(r.c>2||!r.sg||!r.sg.length)return;const S=r.sg,L=S.L,sides=both(r)?[-1,1]:[-1],ph=h32(ri,1,1)*6;let si=0;const at=D=>{while(si<S.length-1&&D>=S[si].d0+S[si].l)si++;return S[si];};
    for(const sd of sides){si=0;for(let j=r.c<2?5:9;;j+=r.c<2?14:25){const D=10+ph+j*6;if(D>L-10)break;if(h32(ri,j,sd+5)>=(r.c<2?.75:.5))continue;const s=at(D),d=D-s.d0,hA=HD(s)+(sd<0?Math.PI:0),p=pav(r,s,d,sd,1.0);
        if(put('bench',p[0],p[1],p[2],hA,1.1,0)){bnc.push([p[0]-Math.sin(hA)*.45,p[1]+Math.cos(hA)*.45,hA,1]);if(D+1.5<L-10){const q=pav(r,s,Math.min(s.l,d+1.5),sd,.8);put('bin',q[0],q[1],q[2],hA,.3,0);}}}
      si=0;for(let D=10+ph+h32(ri,sd,3)*40;D<L-10;D+=(r.c<2?28:60)+h32(ri,Math.floor(D),sd)*(r.c<2?40:90)){const s=at(D),p=pav(r,s,D-s.d0,sd,.75);put('bin',p[0],p[1],p[2],HD(s)+(sd<0?Math.PI:0),.4,0);}}
    for(const e of [0,1]){const u=h32(ri,e,9);if(L>50&&u<.55){const D=e?L-9.6:9.6,s=segAt(S,D),p=pav(r,s,D-s.d0,-1,.45);put('signpost',p[0],p[1],p[2],HD(s)+(e?Math.PI:0),.5,0);}
      if(((r.zb||0)&(1<<e))&&(r.c<2||u<.5))for(const sd of sides)for(const k of [6.2,7.4,8.6]){const D=e?L-k:k,s=segAt(S,D),p=pav(r,s,D-s.d0,sd,.3);put('bollard',p[0],p[1],p[2],0,.2,0);}}});
  // 8 pedestrian streets (Northern Avenue and the like, 7 m paths): ornamental double lamps every 26 m on alternate sides, benches between them facing the middle
  //   (a bin beside most), a planter every 52 m, one pulpulak on longer stretches (game rules)
  yield* each(FPATH,(p,pi)=>{if(p.w<6)return;let acc=0,j=0,pul=0;const L=p.reduce((a,q,i)=>i?a+Math.hypot(q[0]-p[i-1][0],q[1]-p[i-1][1]):0,0);
    for(let i=0;i+1<p.length;i++){const A=p[i],B=p[i+1],l=Math.hypot(B[0]-A[0],B[1]-A[1]);if(l<.5)continue;const ux=(B[0]-A[0])/l,uy=(B[1]-A[1])/l,hh=Math.atan2(uy,ux);
      for(let t=((13-acc)%13+13)%13;t<l;t+=13,j++){const D=acc+t;if(D<4||D>L-4)continue;const sd=j%2?1:-1,P=(o,dt)=>{const tt=t+(dt||0);return [A[0]+ux*tt-uy*o,A[1]+uy*tt+ux*o];},Z=q=>HT(q[0],q[1])+LZ-.04,u=h32(pi,j,2);
        if(j%2===0){const q=P(sd*3.0);put('lamp_orn',q[0],q[1],Z(q),hh,.5,2);}
        else{const q=P(sd*2.5),hb=hh+(sd>0?Math.PI:0);if(put('bench',q[0],q[1],Z(q),hb,1,0)&&u<.7){const b=P(sd*2.6,1.5);put('bin',b[0],b[1],Z(b),hb,.3,0);}if(j%4===1){const q2=P(-sd*2.7);put('planter',q2[0],q2[1],Z(q2),hh,.8,0);}}
        if(!pul&&L>60&&D>L/2&&u<.8){const q=P(-sd*2.6,6);if(put(h32(pi,1,3)<.5?'pulpulak':'pulpulak_t',q[0],q[1],Z(q),hh+(sd>0?0:Math.PI),.6,0))pul=1;}}
      acc+=l;}});
  // 9 parks: footpaths inside mapped green areas get benches every 27 m or so (alternate sides, facing the path, green or brown), concrete urns, one-lantern
  //   lamps every 36 m; at about one park entrance in four a pulpulak, and at some a flower or newspaper kiosk (game rules)
  const G=green().g,GB=new Map();yield* each(G,(P,gi)=>{let x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;for(const q of P){if(q[0]<x0)x0=q[0];if(q[0]>x1)x1=q[0];if(q[1]<y0)y0=q[1];if(q[1]>y1)y1=q[1];}
    if((x1-x0)*(y1-y0)<900)return;for(let i=Math.floor(x0/128);i<=Math.floor(x1/128);i++)for(let j=Math.floor(y0/128);j<=Math.floor(y1/128);j++){const k=i*100003+j;let a=GB.get(k);if(!a)GB.set(k,a=[]);a.push(gi);}});
  const inG=(x,y)=>{const a=GB.get(Math.floor(x/128)*100003+Math.floor(y/128));if(!a)return -1;for(const gi of a){const P=G[gi];let ins=false;for(let i=0,j=P.length-1;i<P.length;j=i++){const A=P[i],B=P[j];if((A[1]>y)!==(B[1]>y)&&x<(B[0]-A[0])*(y-A[1])/(B[1]-A[1])+A[0])ins=!ins;}if(ins)return gi;}return -1;};
  const gEnt={};yield* each(FPATH,(p,pi)=>{if(p.w>=6||p.length<2)return;const m=p[p.length>>1],e0=p[0],e1=p[p.length-1];if(!GB.has(Math.floor(m[0]/128)*100003+Math.floor(m[1]/128))||(inG(m[0],m[1])<0&&inG(e0[0],e0[1])<0&&inG(e1[0],e1[1])<0))return;let acc=0,j=0;
    for(let i=0;i+1<p.length;i++){const A=p[i],B=p[i+1],l=Math.hypot(B[0]-A[0],B[1]-A[1]);if(l<.5)continue;const ux=(B[0]-A[0])/l,uy=(B[1]-A[1])/l,hh=Math.atan2(uy,ux);
      for(let t=((9-acc)%9+9)%9;t<l;t+=9,j++){if(t<3&&i===0)continue;const u=h32(pi,j,4),sd=j%2?1:-1,P=(o,dt)=>{const tt=t+(dt||0);return [A[0]+ux*tt-uy*o,A[1]+uy*tt+ux*o];},Z=q=>HT(q[0],q[1])+LZ-.04;
        if(j%3===1&&u<.62){const q=P(sd*1.45);if(inG(q[0],q[1])<0)continue;const hb=hh+(sd>0?Math.PI:0);if(put(u<.4?'bench_p':'bench',q[0],q[1],Z(q),hb,.9,0)&&h32(pi,j,6)<.45){const b=P(sd*1.4,1.5);put('urn',b[0],b[1],Z(b),hb,.3,0);}}
        else if(j%4===0&&u<.85){const q=P(-sd*1.2);if(inG(q[0],q[1])>=0)put('lamp_park',q[0],q[1],Z(q),hh,.4,2);}}
      acc+=l;}
    // park entrances: a path end within 6 m of a street pavement, with the next point inside a park
    [[0,1],[p.length-1,p.length-2]].forEach((e,ei)=>{const E=p[e[0]],F=p[e[1]],n=near(E[0],E[1],6,3);if(!n)return;const l=Math.hypot(F[0]-E[0],F[1]-E[1])||1,ux=(F[0]-E[0])/l,uy=(F[1]-E[1])/l;
      const q=[E[0]+ux*4,E[1]+uy*4],gi=inG(q[0],q[1]);if(gi<0)return;const u=h32(pi,ei,8),sd=u<.5?1:-1,hh=Math.atan2(uy,ux);
      if(u<.25&&!gEnt[gi]){const f=[q[0]-uy*sd*1.5,q[1]+ux*sd*1.5];if(put(h32(gi,2,2)<.6?'pulpulak':'pulpulak_t',f[0],f[1],HT(f[0],f[1])+LZ-.04,hh+(sd>0?-Math.PI/2:Math.PI/2),.6,0))gEnt[gi]=1;}
      else if(u>.9){const f=[E[0]+ux*5-uy*sd*3,E[1]+uy*5+ux*sd*3];put(h32(pi,ei,9)<.6?'kiosk_flower':'kiosk_news',f[0],f[1],HT(f[0],f[1])+LZ-.04,hh+(sd>0?-Math.PI/2:Math.PI/2),1.3,1);}});});
  // 10 Republic Square: two pulpulaks and benches facing the oval (positions chosen by eye on the paved oval, generated)
  [[15342,-9597]].forEach(c=>{for(let k=0;k<8;k++){const a=k/8*6.2832+.2,ex=Math.cos(a)*125*.741*.78+Math.sin(a)*84*.672*.78,ey=-Math.cos(a)*125*.672*.78+Math.sin(a)*84*.741*.78,x=c[0]+ex,y=c[1]+ey,hh=Math.atan2(-ey,-ex)-Math.PI/2,z=HT(x,y)+LZ+.02;
    if(k===1||k===5)put('pulpulak',x,y,z,hh+Math.PI,.6,0);else if(k%2===0){put('bench',x,y,z,hh,1,0);}else put('lamp_orn',x,y,z,hh,.5,2);}});for(const [k,a] of cells)cells.set(k,new Float32Array(a));roadStatics.bnc=bnc;PRPL={cells,cnt,ms:Math.round(performance.now()-t0)};}

// per scene build: the merged meshes and their refresh; lampC = the far lamp sets (pole, head, light pool per 900 m block), hm/cm their lamp-light and pool materials
function prpInit(sc,M,lampC,lampBlocks,QL){const K=prpKit();if(!K)return null;if(!PRPL&&!PRPG)PRPG=prpPlace(lampBlocks);let PL=PRPL;
  const mat=nearFade(new T.MeshStandardMaterial({vertexColors:true,roughness:.72,metalness:.08})),mk=(m,sh)=>{const g=new T.BufferGeometry(),o=new T.Mesh(g,m);o.frustumCulled=false;o.castShadow=!!sh;o.receiveShadow=!!sh;o.visible=false;sc.add(o);return o;};
  const main=mk(mat,QL>=1),lens=mk(lampC.hm||M.sign),glass=mk(M.gls),pool=mk(lampC.cm||M.sign);main.matrixAutoUpdate=lens.matrixAutoUpdate=glass.matrixAutoUpdate=pool.matrixAutoUpdate=false;
  // the light pool of a path lamp: 12-sided disc with the far lamps' radial picture, 6 m across, on the ground
  const PG=(()=>{const g=new T.CircleGeometry(6,12).translate(0,0,.35),P=g.attributes.position.array,U=g.attributes.uv.array,I=g.index.array;return {P,U,I,v:P.length/3};})();
  const cap={m:0,l:0,g:0,p:0},A={},grow=(k,v,t)=>{if(cap[k]>=v&&A[k+'i']&&A[k+'i'].length>=t*3)return;const vv=Math.ceil(v*1.4)+64,tt=Math.ceil(t*1.4)+64;cap[k]=vv;A[k+'p']=new Float32Array(vv*3);A[k+'i']=new Uint32Array(tt*3);
    if(k==='m'){A.mn=new Int8Array(vv*3);A.mc=new Uint16Array(vv*3);}if(k==='g')A.gn=new Int8Array(vv*3);if(k==='p')A.pu=new Float32Array(vv*2);A[k+'new']=1;};
  const hidden=new Set(),zero=new T.Matrix4().makeScale(0,0,0),dm=new T.Object3D();let cx=1e9,cy=1e9,on=false;
  const far=(ref,hide)=>{const b=ref>>16,i=ref&65535,c=lampC[b];if(!c)return;if(hide){c.m[0].setMatrixAt(i,zero);c.m[1].setMatrixAt(i,zero);}else{const a=lampBlocks[b];dm.position.set(a[i*4],a[i*4+1],a[i*4+2]);dm.rotation.set(0,0,a[i*4+3]);dm.updateMatrix();c.m[0].setMatrixAt(i,dm.matrix);c.m[1].setMatrixAt(i,dm.matrix);}c.m[0].instanceMatrix.needsUpdate=c.m[1].instanceMatrix.needsUpdate=true;};
  const setG=(o,k,parts)=>{const g=o.geometry;if(A[k+'new']||!g.attributes.position){A[k+'new']=0;g.setAttribute('position',new T.BufferAttribute(A[k+'p'],3));if(k==='m'){g.setAttribute('normal',new T.BufferAttribute(A.mn,3,true));g.setAttribute('color',new T.BufferAttribute(A.mc,3,true));}
      if(k==='g')g.setAttribute('normal',new T.BufferAttribute(A.gn,3,true));if(k==='p')g.setAttribute('uv',new T.BufferAttribute(A.pu,2));g.setIndex(new T.BufferAttribute(A[k+'i'],1));}
    for(const nm in g.attributes){const at=g.attributes[nm];at.needsUpdate=true;at.updateRange.offset=0;at.updateRange.count=parts.v*at.itemSize;}g.index.needsUpdate=true;g.index.updateRange.offset=0;g.index.updateRange.count=parts.t*3;g.setDrawRange(0,parts.t*3);o.visible=parts.t>0;};
  const build=()=>{const tb=performance.now(),R1=150,R2=320,sel=[],nh=new Set();let n={m:[0,0],l:[0,0],g:[0,0],p:[0,0]};
    for(let i=Math.floor((cx-R2)/64);i<=Math.floor((cx+R2)/64);i++)for(let j=Math.floor((cy-R2)/64);j<=Math.floor((cy+R2)/64);j++){const a=PL.cells.get(i*100003+j);if(!a)continue;
      for(let q=0;q<a.length;q+=7){const dx=a[q+1]-cx,dy=a[q+2]-cy,d2=dx*dx+dy*dy,R=a[q+5]===1?R2:R1;if(d2>R*R)continue;const o=K.list[a[q]];sel.push(q,a);n.m[0]+=o.v;n.m[1]+=o.t;
        if(o.l>=0){const l=K.list[o.l];n.l[0]+=l.v;n.l[1]+=l.t;}if(o.g>=0){const l=K.list[o.g];n.g[0]+=l.v;n.g[1]+=l.t;}if(a[q+5]===2){n.p[0]+=PG.v;n.p[1]+=PG.I.length/3;}if(a[q+6]>=0)nh.add(a[q+6]);}}
    grow('m',n.m[0],n.m[1]);grow('l',n.l[0],n.l[1]);grow('g',n.g[0],n.g[1]);grow('p',n.p[0],n.p[1]);const c={m:[0,0],l:[0,0],g:[0,0],p:[0,0]};
    // copy one kit into a buffer set, turned by h and moved to x,y,z
    const put=(k,o,x,y,z,h)=>{const ch=Math.cos(h),sh=Math.sin(h),P=A[k+'p'],I=A[k+'i'],v0=c[k][0],P0=o.P;for(let i=0;i<o.v;i++){const px=P0[i*3],py=P0[i*3+1],j=(v0+i)*3;P[j]=x+px*ch-py*sh;P[j+1]=y+px*sh+py*ch;P[j+2]=z+P0[i*3+2];}
      if(k==='m'||k==='g'){const N=k==='m'?A.mn:A.gn,N0=o.N;for(let i=0;i<o.v;i++){const nx=N0[i*3],ny=N0[i*3+1],j=(v0+i)*3;N[j]=Math.round(nx*ch-ny*sh);N[j+1]=Math.round(nx*sh+ny*ch);N[j+2]=N0[i*3+2];}}
      if(k==='m')A.mc.set(o.C,v0*3);const t0=c[k][1]*3,I0=o.I;for(let i=0;i<I0.length;i++)I[t0+i]=I0[i]+v0;c[k][0]+=o.v;c[k][1]+=o.t;};
    for(let s=0;s<sel.length;s+=2){const a=sel[s+1],q=sel[s],o=K.list[a[q]],x=a[q+1],y=a[q+2],z=a[q+3],h=a[q+4];put('m',o,x,y,z,h);if(o.l>=0)put('l',K.list[o.l],x,y,z,h);if(o.g>=0)put('g',K.list[o.g],x,y,z,h);
      if(a[q+5]===2){const v0=c.p[0],P=A.pp,U=A.pu,I=A.pi;for(let i=0;i<PG.v;i++){P[(v0+i)*3]=x+PG.P[i*3];P[(v0+i)*3+1]=y+PG.P[i*3+1];P[(v0+i)*3+2]=z+PG.P[i*3+2];U[(v0+i)*2]=PG.U[i*2];U[(v0+i)*2+1]=PG.U[i*2+1];}const t0=c.p[1]*3;for(let i=0;i<PG.I.length;i++)I[t0+i]=PG.I[i]+v0;c.p[0]+=PG.v;c.p[1]+=PG.I.length/3;}}
    setG(main,'m',{v:c.m[0],t:c.m[1]});setG(lens,'l',{v:c.l[0],t:c.l[1]});setG(glass,'g',{v:c.g[0],t:c.g[1]});setG(pool,'p',{v:c.p[0],t:c.p[1]});
    // the simple far lamp is hidden where the detailed one stands
    for(const r of hidden)if(!nh.has(r))far(r,false);for(const r of nh)if(!hidden.has(r))far(r,true);hidden.clear();nh.forEach(r=>hidden.add(r));PL.last={v:c.m[0],t:c.m[1]+c.l[1]+c.g[1]+c.p[1],n:sel.length/2,ms:Math.round(performance.now()-tb)};};
  const off=()=>{for(const r of hidden)far(r,false);hidden.clear();[main,lens,glass,pool].forEach(o=>{o.visible=false;});on=false;cx=cy=1e9;};
  // done(): finish the placement now (tests and benchmarks)
  return {done(){while(PRPG&&!PRPG.next().done);PRPG=null;return !!PRPL;},
    // a failure here switches the props off for this build instead of stopping the frame loop
    tick(WC){if(this.bad)return;try{this.tick0(WC);}catch(e){this.bad=1;console.warn('street props stopped',e);try{off();}catch(x){}}},tick0(WC){if(!PL){if(PRPG&&!PRPL){/* (fastload) 80 ms a frame instead of 7 while the title waits for the city (J3.burst) */const t=performance.now(),bu=typeof J3!=='undefined'&&J3&&J3.burst?80:7;while(performance.now()-t<bu)if(PRPG.next().done){PRPG=null;break;}}if(!PRPL)return;PL=PRPL;this.stat=PL;}const v=WC.dist<500;if(!v){if(on)off();return;}on=true;if(Math.abs(WC.x-cx)>20||Math.abs(WC.y-cy)>20){cx=WC.x;cy=WC.y;build();}pool.visible=pool.geometry.drawRange.count>0&&!!lampC.cm&&lampC.cm.opacity>.01;},stat:null,
    dispose(){[main,lens,glass,pool].forEach(o=>{o.geometry.dispose();});mat.dispose();}};}

// ================= one continuous 3D city (three.js). The whole of Yerevan is drawn by the game engine and streamed in tiles around a SimCity-style camera.
// Zooming in on the map enters it; coming near one of the six crossroads starts its live simulation; zooming far out returns to the map. =================
const T=window.THREE,LM=JSON.parse($('lm').textContent),LMI={};LM.forEach(l=>{LMI[l.i]=1;});
// three.js version bridge (works on r150 and r160): r152+ turned colour management on by default, but every colour here was tuned with it off, so keep it off;
// r151 renamed the map uv varying (vUv -> vMapUv); SRGB(t) marks a colour texture as sRGB (r152+ .colorSpace, older .encoding)
if(T.ColorManagement)T.ColorManagement.enabled=false;const UVM=parseInt(T.REVISION)>=151?'vMapUv':'vUv';function SRGB(t){if('colorSpace' in t)t.colorSpace='srgb';else t.encoding=T.sRGBEncoding;return t;}
// The street data holds every direction of travel as its own line, drawn 4.5 m to the right of the street's centre. Left as they are, a two-way street shows as two separate roads with a strip between.
// Here each pair of opposite lines (same ends, reversed) is pulled together into one carriageway split down the middle, and one-way streets are moved back onto their real centre line.
{const W0=[10.5,9.5,7.5,6.5],LN=[3,3,2,1],sh=(p,o)=>p.map((q,i)=>{const a=p[Math.max(0,i-1)],b=p[Math.min(p.length-1,i+1)],dx=b[0]-a[0],dy=b[1]-a[1],l=Math.hypot(dx,dy)||1;return [q[0]-dy/l*o,q[1]+dx/l*o];}),C=roads.map(r=>sh(r.p,4.5));
  // a line is one direction of a two-way street when another line's centre runs the opposite way within 5 m of it along most of its length
  const HS=new Map(),hk=(x,y)=>Math.floor(x/30)*100003+Math.floor(y/30);C.forEach((q,k)=>{for(let i=0;i+1<q.length;i++){const A=q[i],B=q[i+1],l=Math.hypot(B[0]-A[0],B[1]-A[1]);if(l<.5)continue;const s=[A[0],A[1],(B[0]-A[0])/l,(B[1]-A[1])/l,l,k];for(let d=0;d<=l;d+=15){const kk=hk(A[0]+s[2]*d,A[1]+s[3]*d);let a=HS.get(kk);if(!a)HS.set(kk,a=[]);if(a[a.length-1]!==s)a.push(s);}}});
  roads.forEach((r,k)=>{const q=C[k],cnt={};let tot=0,hit=0,sum=0;for(let i=0;i+1<q.length;i++){const A=q[i],B=q[i+1],l=Math.hypot(B[0]-A[0],B[1]-A[1]);if(l<.5)continue;const ux=(B[0]-A[0])/l,uy=(B[1]-A[1])/l,n=Math.max(1,Math.round(l/15));for(let j=0;j<n;j++){const x=A[0]+ux*l*(j+.5)/n,y=A[1]+uy*l*(j+.5)/n;tot++;let bj=-1,bd=14;const cx=Math.floor(x/30),cy=Math.floor(y/30);
        for(let a=-1;a<=1;a++)for(let b=-1;b<=1;b++){const L2=HS.get((cx+a)*100003+cy+b);if(!L2)continue;for(const s of L2){if(s[5]===k||ux*s[2]+uy*s[3]>-.8)continue;const tt=Math.max(0,Math.min(s[4],(x-s[0])*s[2]+(y-s[1])*s[3])),d=Math.hypot(x-s[0]-s[2]*tt,y-s[1]-s[3]*tt);if(d<bd){bd=d;bj=s[5];}}}
        if(bj>=0){hit++;sum+=bd;cnt[bj]=(cnt[bj]||0)+1;}}}
    r.tw=-1;r.pr=0;if(tot&&hit>=.5*tot){if(sum/hit<7.5){let m=0;for(const j in cnt)if(cnt[j]>m){m=cnt[j];r.tw=+j;}}else r.pr=sum/hit;}});
  roads.forEach((r,k)=>{if(r.tw>=0){r.w=LN[r.c]*3.1+.6;r.p=sh(r.p,4.5-r.w/2+.15);}else{r.w=W0[r.c];r.p=C[k];}});}
// Every small street, track and footpath OpenStreetMap has inside the city (extract of 4 Dec 2026) replaces the shorter list that came with the traffic model. Widths are by street type (5.5 m streets, 3.6 m service lanes and yards, 3 m tracks, 2 m footpaths) — not measured.
const OSMX=$('osm')?JSON.parse($('osm').textContent):null,FPATH=[];
if(OSMX){const dec=a=>{const q=[];let x=0,y=0;for(let i=0;i<a.length;i+=2){x+=a[i];y+=a[i+1];q.push([x/10,-y/10]);}return q;};minor.length=0;OSMX.m.forEach(o=>{const q=dec(o[1]);q.t=o[0];q.w=[5.5,3.6,3,7][o[0]];minor.push(q);});OSMX.f.forEach(o=>{const q=dec(o[1]);q.w=o[0]===4?7:2;FPATH.push(q);});}
// mapped public transport: how many bus and trolleybus routes OpenStreetMap has on each street (its route list is incomplete), and the metro stations
const BUSX=$('busr')?JSON.parse($('busr').textContent):null,BUSR={};if(BUSX)BUSX.rb.forEach(q=>{BUSR[q[0]]=[q[1],q[2]];});
const AOX={};
let J3=null,R3=null,W=null;const TS=400,WC={x:0,y:0,az:.6,el:.8,dist:900,elUser:false};
function ctex(w,h,draw){const c=document.createElement('canvas');c.width=w;c.height=h;draw(c.getContext('2d'),w,h);const t=new T.CanvasTexture(c);t.wrapS=t.wrapT=T.RepeatWrapping;t.anisotropy=4;return SRGB(t);}
// terrain: real ground heights (SRTM, 100 m grid, metres above the lowest part of the city). HT matches the ground mesh triangle for triangle.
const CONS=$('cons')?JSON.parse($('cons').textContent):null;
const DEM=$('dem')?JSON.parse($('dem').textContent):null,LZ=DEM?.3:0;let TOX=0,TOY=0;
function HT(x,y){if(!DEM)return 0;const n=DEM.nx,fx=Math.max(0,Math.min(n-1.001,(x-DEM.x0)/DEM.s)),fy=Math.max(0,Math.min(DEM.ny-1.001,(-y-DEM.y0)/DEM.s)),c=Math.floor(fx),r=Math.floor(fy),u=fx-c,v=fy-r,h=DEM.h,i=r*n+c,a=h[i],b=h[i+1],d=h[i+n],e=h[i+n+1];return u>=v?a+(b-a)*u+(e-b)*v:a+(e-d)*u+(d-a)*v;}
const hz=(x,y)=>HT(x+TOX,y+TOY)+LZ;
// bridges: where a street crosses a river between steep banks, the deck runs straight from rim to rim instead of dipping to the water. BRH maps 8 m cells to deck height.
let BRH=null,BRG=null;
// drawing quality: 2 = desktop, 1 = phone, 0 = weak device. Starts from the kind of device and steps down by itself if frames stay slow.
let QLV=Math.min(screen.width,screen.height)<600?0:matchMedia('(pointer:coarse)').matches?1:3,QLOCK=false;try{const s=localStorage.getItem('yvGfx');if(s!==null&&+s>=0&&+s<=3){QLV=+s;QLOCK=true;}}catch(e){}
// crash guard: a phone browser that runs out of memory reloads the page. Start is marked in the browser; if the mark is still there on the
// next load (no clean 40 s run), the game starts one graphics level lower, and on the lowest level draws a smaller area.
// phones never start above High; a saved choice is kept but drops by itself if the frame rate stays under ~15
const PHONE=matchMedia('(pointer:coarse)').matches&&Math.min(screen.width,screen.height)<600;if(PHONE&&QLV>2)QLV=2;
let BOOTC=0;try{const bt=JSON.parse(localStorage.getItem('yvBoot')||'null');if(bt&&Date.now()-bt.t<300000){BOOTC=(bt.c||0)+1;QLV=Math.max(0,Math.min(QLV,bt.q)-1);QLOCK=true;localStorage.setItem('yvGfx',String(QLV));}}catch(e){}
// ?q=0..3 in the address sets the graphics level for this visit and saves it (used for benchmarks)
try{const u=new URLSearchParams(location.search).get('q');if(u!==null&&/^[0-3]$/.test(u)){QLV=Math.min(+u,PHONE?2:3);QLOCK=true;BOOTC=0;localStorage.setItem('yvGfx',String(QLV));localStorage.removeItem('yvBoot');}}catch(e){}
let bootMk=false;const bootMark=()=>{if(bootMk)return;bootMk=true;try{localStorage.setItem('yvBoot',JSON.stringify({t:Date.now(),q:QLV,c:BOOTC}));}catch(e){}setTimeout(()=>{try{localStorage.removeItem('yvBoot');}catch(e){}},40000);};
const QP=()=>[{pr:1,sh:0,R:BOOTC>=2?600:900},{pr:1.5,sh:1024,R:1150},{pr:2,sh:2048,R:1500},{pr:2,sh:2048,R:1500,ao:1}][QLV];
// Photo textures and skies (Poly Haven, CC0) load in the background from tex/. Until a set has arrived the generated look is used; when it arrives the scene is rebuilt once.
const TEX={},SKY={};setTimeout(()=>{try{if(QLV>=1)texSet();}catch(e){}},60);
function texSet(){const q=QLV>=2?'1k':'512';if(typeof TEXM==='undefined'||QLV<1)return null;if(TEX[q])return TEX[q].ok?TEX[q]:null;const S=TEX[q]={ok:false,n:0},L=new T.TextureLoader(),names=Object.keys(TEXM);let left=names.length*2;
  names.forEach(nm=>{['c','n'].forEach(k=>{L.load('tex/'+nm+'_'+k+'_'+q+'.jpg',x=>{x.wrapS=x.wrapT=T.RepeatWrapping;x.anisotropy=4;if(k==='c')SRGB(x);S[nm+'_'+k]=x;if(--left===0){S.ok=true;if(J3){if(window.LIFEON&&QLV<=1)window.NEEDRB=1;else startJ3();}}},undefined,()=>{left=-1;});});});return null;}
// the hour that sets the light: the life game's clock when it runs, otherwise the traffic model's hour
function lightHr(){/* city view: the Time button's hour, if one is chosen (see city_view.js) */if(window.CITYON&&window.CITYHR!=null)return window.CITYHR;try{if(window.LIFEON&&typeof LIFE!=='undefined'&&LIFE.me)return LIFE.me.min/60;}catch(e){}return hr;}
// how far an hour is into dusk (e), night (n) and lamp time (L), each 0..1 (game rule: dusk 17:45-19:30, lamps 18:30-19:30, night 20:15-21:30; morning back 05:30-07:30)
function litK(h){h=((h%24)+24)%24;const s=(a,b)=>{const t=Math.max(0,Math.min(1,(h-a)/(b-a)));return t*t*(3-2*t);};return h>=12?{e:s(17.75,19.5),n:s(20.25,21.5),L:s(18.5,19.5)}:{e:1-s(6,7.5),n:1-s(5.5,6.75),L:1-s(6,7)};}
let ENVX=null;
function skyTex(nm){if(typeof SKYM==='undefined'||!SKYM[nm]||QLV<1)return null;if(SKY[nm]!==undefined)return SKY[nm];SKY[nm]=null;
  const im=new Image();im.onload=()=>{try{const cv=document.createElement('canvas');cv.width=512;cv.height=512;const g=cv.getContext('2d',{willReadFrequently:true});g.drawImage(im,0,0);const u=g.getImageData(0,0,512,512).data,f=new Uint16Array(512*256*4),H=T.DataUtils.toHalfFloat;
      for(let y=0;y<256;y++)for(let x=0;x<512;x++){const i=(y*512+x)*4,o=((255-y)*512+x)*4,s=Math.pow(2,u[i+512*256*4]-128)/255.999;f[o]=H(Math.min(60000,u[i]*s));f[o+1]=H(Math.min(60000,u[i+1]*s));f[o+2]=H(Math.min(60000,u[i+2]*s));f[o+3]=H(1);}
      const x=new T.DataTexture(f,512,256,T.RGBAFormat,T.HalfFloatType);x.magFilter=x.minFilter=T.LinearFilter;x.wrapS=T.RepeatWrapping;x.needsUpdate=true;SKY[nm]=x;if(J3){if(J3.skyIn)J3.skyIn();else startJ3();}}catch(e){}};im.src='tex/'+nm+'.png';return null;}
// surface grain: breaks up flat colour with two scales of noise taken from the world position, so no texture coordinates are needed
function GRN(m,s1,a1,s2,a2,a3,det){const S=det?texSet():null,D=S&&TEXM[det.nm]&&S[det.nm+'_c']?det:null,M2=D?TEXM[D.nm]:null;m.onBeforeCompile=sh=>{sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vWp;').replace('#include <begin_vertex>','#include <begin_vertex>\nvWp=(modelMatrix*vec4(transformed,1.)).xyz;');
    let f=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vWp;uniform sampler2D dC;uniform sampler2D dN;float h21(vec2 p){p=fract(p*vec2(.1031,.1030));p+=dot(p,p.yx+33.33);return fract((p.x+p.y)*p.x);}float vn(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(h21(i),h21(i+vec2(1,0)),f.x),mix(h21(i+vec2(0,1)),h21(i+vec2(1,1)),f.x),f.y);}');
    if(s1)f=f.replace('#include <color_fragment>','#include <color_fragment>\n{vec2 q=vWp.xy+vWp.z*.37;float n=(vn(q*'+s1.toFixed(4)+')-.5)*'+a1.toFixed(3)+'+(vn(q*'+s2.toFixed(4)+')-.5)*'+a2.toFixed(3)+'+(h21(floor(q*6.))-.5)*'+(a3||0).toFixed(3)+';diffuseColor.rgb*=1.+n;}');
    if(D){sh.uniforms.dC={value:S[D.nm+'_c']};sh.uniforms.dN={value:S[D.nm+'_n']};const k=(D.k||M2.m).toFixed(3),st=(D.s===undefined?.9:D.s).toFixed(2),av='vec3('+M2.avg.map(v=>Math.max(.02,v).toFixed(4)).join(',')+')',rr=M2.rough.toFixed(3);
      // mode w: laid flat on the ground or a roof; v: on a vertical face; uv: on a building wall, kept off the glass
      // (speed) the photo detail fades out between 100 and 150 m from the camera and is not sampled beyond (far away it averages to plain colour anyway)
      const uv=D.mode==='uv'?UVM+'*vec2('+(14/(D.k||M2.m)).toFixed(3)+','+(12.8/(D.k||M2.m)).toFixed(3)+')':D.mode==='v'?'vec2(vWp.x+vWp.y,vWp.z)/'+k:'vWp.xy/'+k;
      f=f.replace('#include <normal_fragment_maps>','#include <normal_fragment_maps>\n{float fdD=1.-smoothstep(100.,150.,length(vViewPosition));if(fdD>0.){vec2 du='+uv+';vec3 dc=texture2D(dC,du).rgb;vec4 dn=texture2D(dN,du);float gm='+(D.mode==='uv'?'smoothstep(.35,.7,roughnessFactor)*clamp((diffuseColor.a-.99608)*255.,0.,1.)':'1.')+'*'+st+'*fdD;diffuseColor.rgb*=mix(vec3(1.),dc/'+av+',gm);roughnessFactor=clamp(roughnessFactor*mix(1.,dn.b/'+rr+',gm),.04,1.);vec2 xy=(dn.rg*2.-1.)*gm*'+(D.ns===undefined?1:D.ns).toFixed(2)+';'
        +(D.mode==='uv'?'\n#if defined(USE_NORMALMAP) && !defined(USE_TANGENT)\n{vec3 q0=dFdx(-vViewPosition),q1=dFdy(-vViewPosition);vec2 s0=dFdx('+UVM+'),s1=dFdy('+UVM+');vec3 qp1=cross(q1,normal),qp0=cross(normal,q0),tT=qp1*s0.x+qp0*s1.x,tB=qp1*s0.y+qp0*s1.y;float dt=max(dot(tT,tT),dot(tB,tB)),sc=dt==0.?0.:faceDirection*inversesqrt(dt);vec3 mN=normalize(vec3(xy,1.));normal=normalize(tT*(mN.x*sc)+tB*(mN.y*sc)+normal*mN.z);}\n#endif\n':'normal=normalize(normal+(viewMatrix*vec4(xy,0.,0.)).xyz*.9);')+'}}');}
    sh.fragmentShader=f;};m.customProgramCacheKey=()=>'grn'+[s1,a1,s2,a2,a3,D?D.nm+D.mode+(D.k||'')+(QLV>=2?'k':'s'):''].join('_');return m;}
// near fade (street view): trees, lamp posts and bus shelters dissolve in a fine dither within ~3 m of the camera and in a 2 m tube from the camera to the player, so they never cut through the view. All on the GPU, no extra draw calls.
// NF.value = player position in camera space (xyz), w=1 while the street camera is on (set each frame in J3.draw). Distances are ours (tuned by eye).
const NF={value:new T.Vector4(0,0,0,0)},NFv=new T.Vector3();
function nearFade(m){if(!m||m.userData.nf)return m;m.userData.nf=1;const pb=m.onBeforeCompile,pk=m.customProgramCacheKey;m.onBeforeCompile=(sh,r)=>{if(pb&&pb!==T.Material.prototype.onBeforeCompile)pb(sh,r);sh.uniforms.nfP=NF;sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vNf;').replace('#include <project_vertex>','#include <project_vertex>\nvNf=mvPosition.xyz;');
  sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vNf;uniform vec4 nfP;').replace('#include <clipping_planes_fragment>','#include <clipping_planes_fragment>\nif(nfP.w>.5){vec3 p=nfP.xyz;float a=smoothstep(1.6,3.2,length(vNf)),t=clamp(dot(vNf,p)/max(dot(p,p),.01),0.,1.),r=length(vNf-p*t);a=min(a,max(smoothstep(1.2,2.3,r),smoothstep(.82,.97,t)));if(a<fract(52.9829189*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715)))))discard;}');};m.customProgramCacheKey=()=>(pk?pk.call(m):'')+'nf';return m;}
// streets at eye level (generated, no textures, so it works on Low too): asphalt with wheel tracks along the lanes, repair patches, cracks, oil near street ends, grates and manholes, dusty edges and water in low spots when wet;
// pavements as laid tiles in the street's own frame, kerbstones with a joint every metre, worn paint on markings. Works on the street frame attribute rq (see ribbon) where a layer has it, otherwise in world position.
// Wetness is read from the material's roughness (life_w.js lowers it in rain), so the weather hooks on J3.M stay as they are. Fine detail fades out by pixel size, so the map view stays calm.
function STR(m,kind){if(!m||m.userData.st)return m;m.userData.st=1;const pb=m.onBeforeCompile,pk=m.customProgramCacheKey,hi=QLV>=1,fr=kind==='a'||kind==='p'||kind==='k';
  const C='varying vec4 vRq;varying vec3 vSp;float sH(vec2 p){vec3 q=fract(vec3(p.xyx)*.1031);q+=dot(q,q.yzx+33.33);return fract((q.x+q.y)*q.z);}float sN(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(sH(i),sH(i+vec2(1,0)),f.x),mix(sH(i+vec2(0,1)),sH(i+vec2(1,1)),f.x),f.y);}'
    +'float sJ(vec2 t,vec2 sz,float sh,out vec2 id){vec2 g=t/sz;g.x+=mod(floor(g.y),2.)*sh;id=floor(g);vec2 f=fract(g),e=min(f,1.-f)*sz;return min(e.x,e.y);}',
    // fv: 0 near the camera, 1 from about 260 m away (map view): there the streets get map tones (darker asphalt, warmer tuff-coloured pavements) so road, pavement, park and buildings separate from above
    B='vec2 w=vSp.xy;float px=length(fwidth(w)),fine=1.-smoothstep(.03,.16,px),mid=1.-smoothstep(.12,.9,px),fv=smoothstep(45.,260.,length(vSp-cameraPosition));',
    UP='normal=normalize(mix(normal,normalize((viewMatrix*vec4(0.,0.,1.,0.)).xyz),pud));';
  let F='';
  if(kind==='a'||kind==='a2')F='{'+B+'float wet=1.-smoothstep(.45,.85,roughness),cd=vRq.z,lat=vRq.x,al=vRq.y,dk=0.,pud=0.,ir=0.;bool fr=cd>1.5;vec2 sf=fr?vec2(al,lat):w;'
    // .66: asphalt darker than the flat colour so it reads as asphalt next to the pavement (our tuning by eye)
    // repair patches: rectangles on a 7 x 4 m grid, about one cell in six; newer ones darker, old ones faded, a tar seam round each
    +'{vec2 g=sf/vec2(7.,4.),c=floor(g),f=fract(g);float h=sH(c+17.3);if(h<.17){vec2 sz=vec2(.3,.35)+.5*vec2(sH(c+3.1),sH(c+9.7)),o=(1.-sz)*vec2(sH(c+5.3),sH(c+7.9)),d=min(f-o,o+sz-f)*vec2(7.,4.);float e=min(d.x,d.y);if(e>0.){dk+=(h<.08?.1:-.07)*mid;dk+=.22*(1.-smoothstep(0.,.05+px,e))*fine;}}}'
    +'if(fr){float k=floor(cd/100.),r=cd-k*100.,fl=step(49.,r),hw=r-50.*fl,nl=max(1.,floor(2.*hw/3.1)),t=fract(lat/3.1+nl*.5),inR=1.-step(nl*1.55,abs(lat));'
    // wheel tracks: two darker polished bands in every lane; an oil drip line down the lane centre, with stains where cars wait at the street end
    +'float wq=(abs(t-.5)-.26)/.085,wp=exp(-wq*wq)*inR;dk+=wp*(.09+.09*sN(vec2(al*.07,lat*.4)))*mid;'
    +'float de=vRq.w,stp=1.-smoothstep(3.,20.,de),oq=(t-.5)/.11,oc=exp(-oq*oq)*inR;dk+=oc*(.035+stp*.34*smoothstep(.5,.85,sN(w*1.6))*smoothstep(.25,.7,sN(w*.3+3.)))*mid;'
    // dusty edge along the kerb (not on the inner edge of a divided street); water gathers there and in the ruts
    +'float ed=hw-abs(lat);if(fl>.5&&lat>0.)ed=9.;float eg=1.-smoothstep(0.,.55+.5*sN(vec2(al*.25,3.)),ed);diffuseColor.rgb*=mix(vec3(1.),vec3(1.16,1.1,.98),eg*.85*mid);pud+=eg*.9+wp*.3;'
    // a manhole cover about every 38 m in a random lane, a drain grate at the kerb every 30 m (generated positions)
    +'{float mc=floor(al/38.),ma=mc*38.+6.+sH(vec2(mc,cd))*26.,ml=(floor(sH(vec2(cd,mc+.5))*nl)-nl*.5+.5)*3.1+(sH(vec2(mc,7.))-.5)*1.2;vec2 dv=vec2(al-ma,lat-ml);float dr=length(dv),mh=1.-smoothstep(.36,.4,dr);if(mh>0.){float ring=smoothstep(.29,.32,dr),pat=step(.5,fract((dv.x+dv.y)*9.))*.12*fine;diffuseColor.rgb*=mix(1.,mix(.44+pat,.3,ring),mh);ir=max(ir,mh);}'
    +'float ga=floor(al/30.)*30.+15.;vec2 gv=vec2(al-ga,ed-.3);if(ed<5.&&abs(gv.x)<.45&&abs(gv.y)<.2){float sl=step(.45,fract(gv.x*11.))*fine;diffuseColor.rgb*=mix(.42,.14,sl);ir=1.;}}}'
    +(hi?'{float cn=sN(w*.42)+.5*sN(w*1.35+5.),cr=abs(cn-.78),cw=.02+px*.25;dk+=.32*(1.-smoothstep(cw*.5,cw,cr))*smoothstep(.5,.66,sN(w*.09+7.))*fine;}roughnessFactor*=1.+(sN(w*.8)-.5)*.18;':'')
    +'pud=wet>0.?clamp(pud*.5+smoothstep(.6,.78,sN(w*.21+11.)),0.,1.)*wet*(1.-ir):0.;diffuseColor.rgb*=.66*(1.-clamp(dk,-.3,.6))*(1.-.22*pud)*mix(vec3(1.),vec3(.62,.61,.6),fv);roughnessFactor=mix(roughnessFactor,.5,ir);roughnessFactor=mix(roughnessFactor,.05,pud);'+UP+'}';
  else if(kind==='p'||kind==='l'||kind==='f')F='{'+B+'float wet=1.-smoothstep(.72,.97,roughness),cd=vRq.z;bool fr=cd>1.5;'
    +(kind==='p'?'float k=fr?floor(cd/100.):(length(w-vec2(15334.,-9600.))<1300.?0.:2.),r=cd-k*100.,hw=fr?r-50.*step(49.,r):0.;vec2 t=fr?vec2(vRq.y,abs(vRq.x)-hw):w;':kind==='l'?'float k=4.;vec2 t=w;':'float k=5.;vec2 t=w;')
    // tile size and tint per kind: basalt slabs in running bond, pink tuff, grey concrete tiles, concrete panels, light granite slabs (pedestrian areas, forecourts), small tiles on park paths
    +'vec2 sz=k<.5?vec2(.8,.5):k<1.5?vec2(.4,.4):k<2.5?vec2(.5,.5):k<3.5?vec2(1.6,1.4):k<4.5?vec2(.9,.6):vec2(.5,.5);vec3 tn=k<.5?vec3(.6,.6,.63):k<1.5?vec3(1.06,.86,.78):k<2.5?vec3(.95,.96,.98):k<3.5?vec3(.97,.97,.97):k<4.5?vec3(.97,.97,1.):vec3(1.03,.95,.9);'
    +'vec2 id;float e=sJ(t,sz,(k<.5||k>3.5&&k<4.5)?.5:0.,id),jw=(k>2.5&&k<3.5?.01:.004)+px*.35,jt=(1.-smoothstep(jw,jw*2.+.004,e))*fine,h=sH(id+k*13.);'
    +'diffuseColor.rgb*=tn*(1.+(h-.5)*(k>.5&&k<1.5?.18:.09))*(1.-.36*jt);if(k>.5&&k<1.5&&h>.8)diffuseColor.rgb*=vec3(1.04,.9,.82);if(k<.5)roughnessFactor*=.85;'
    +(hi?'diffuseColor.rgb*=1.-.1*smoothstep(.55,.85,sN(w*.6+2.))*mid;':'')
    // map tones (fv): pavements and lots a little darker and warmer, toward pink-orange tuff
    +'diffuseColor.rgb*=mix(vec3(1.),vec3(.84,.73,.62),fv);'
    +'float pud=clamp(jt*.5+smoothstep(.66,.82,sN(w*.35+4.)),0.,1.)*wet;diffuseColor.rgb*=1.-.15*pud;roughnessFactor=mix(roughnessFactor,.08,pud);'+UP+'}';
  // kerbstones: light stone, a darker joint every metre, each stone its own shade, grime on the road side
  else if(kind==='k')F='{'+B+'float cd=vRq.z;if(cd>1.5){float s=abs(vRq.x)-cd,f=fract(vRq.y),e=min(f,1.-f),jw=.006+px*.35;float id=floor(vRq.y);diffuseColor.rgb*=(1.+(sH(vec2(id,cd))-.5)*.1)*(1.-.45*(1.-smoothstep(jw,jw*2.+.004,e))*fine)*mix(.8,1.,smoothstep(0.,.14,s));}}';
  // road paint: dirty and worn, broken up close to the camera
  else if(kind==='m')F='{'+B+'float n=sN(w*2.3)*.55+sN(w*9.)*.3+sH(floor(w*40.))*.15;diffuseColor.rgb*=mix(1.,.66,smoothstep(.45,.75,n)*mid);if(n>.76+.4*smoothstep(.02,.07,px))discard;}';
  m.onBeforeCompile=(sh,r)=>{if(pb&&pb!==T.Material.prototype.onBeforeCompile)pb(sh,r);
    sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\n'+(fr?'attribute vec4 rq;':'')+'varying vec4 vRq;varying vec3 vSp;').replace('#include <begin_vertex>','#include <begin_vertex>\nvSp=(modelMatrix*vec4(transformed,1.)).xyz;vRq='+(fr?'vec4(rq.x*.01,rq.y*.02,rq.z,rq.w*.001)':'vec4(0.)')+';');
    sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\n'+C).replace(kind==='m'?'#include <color_fragment>':'#include <emissivemap_fragment>',kind==='m'?'#include <color_fragment>\n'+F:F+'\n#include <emissivemap_fragment>');};
  m.customProgramCacheKey=()=>(pk?pk.call(m):'')+'st'+kind+(hi?1:0);return m;}
// wall textures get a relief map and a gloss map worked out from the drawn picture: mortar lines and window recesses catch the light, glass reflects the sky
function pbrize(m,str){const im=m.map&&m.map.image;if(!im||!im.getContext)return;const w=im.width,h=im.height,src=im.getContext('2d').getImageData(0,0,w,h).data,mk=()=>{const c=document.createElement('canvas');c.width=w;c.height=h;return c;},c1=mk(),c2=mk(),g1=c1.getContext('2d'),g2=c2.getContext('2d'),o=g1.createImageData(w,h),nn=g2.createImageData(w,h),L=new Float32Array(w*h);let avg=0;
  for(let i=0;i<w*h;i++){L[i]=(src[i*4]*.3+src[i*4+1]*.59+src[i*4+2]*.11)/255;avg+=L[i];}avg/=w*h;
  for(let y=0;y<h;y++)for(let x=0;x<w;x++){const i=y*w+x,r=src[i*4],g=src[i*4+1],b=src[i*4+2],gl=L[i]<avg*.62||(b>r*1.12&&b>g*1.02&&L[i]<.75),X=(a,c)=>L[((y+c+h)%h)*w+(x+a+w)%w],dx=X(1,0)-X(-1,0),dy=X(0,1)-X(0,-1),nx=-dx*str,ny=dy*str,l=Math.hypot(nx,ny,1);
    o.data[i*4]=0;o.data[i*4+1]=gl?40:238;o.data[i*4+2]=gl?150:0;o.data[i*4+3]=255;nn.data[i*4]=(nx/l*.5+.5)*255;nn.data[i*4+1]=(ny/l*.5+.5)*255;nn.data[i*4+2]=(1/l*.5+.5)*255;nn.data[i*4+3]=255;}
  g1.putImageData(o,0,0);g2.putImageData(nn,0,0);const mkT=c=>{const x=new T.CanvasTexture(c);x.wrapS=m.map.wrapS;x.wrapT=m.map.wrapT;x.repeat.copy(m.map.repeat);x.anisotropy=m.map.anisotropy;return x;};
  m.roughnessMap=m.metalnessMap=mkT(c1);m.roughness=1;m.metalness=1;m.normalMap=mkT(c2);m.normalScale=new T.Vector2(.8,.8);m.needsUpdate=true;}
function RZ(x,y,dx,dy){const h=HT(x,y);if(!BRH)return h;const i=Math.round(x/8),j=Math.round(y/8);let b=-1e9;for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++){const v=BRH.get((i+a)*100003+(j+c));if(v!==undefined&&v[0]>b&&Math.abs(dx*v[1]+dy*v[2])>.85)b=v[0];}return b>h?b:h;}
// level of a street at (x,y) whose across direction is (nx,ny): flat across, never below the ground at either edge
// one rule for every street surface, so pieces that meet always meet at the same height: the highest ground within 8 m (or the bridge deck)
// (fastload, build speed) the 8 directions' cos/sin are the same numbers as before, computed once; during a city build (LVM on) the result at a point is kept,
// because the pavement ribbon, the road ribbon and the kerb/bank pass ask for the very same points (exact x,y checked on every hit)
const LVC=[0,1,2,3,4,5,6,7].map(k=>Math.cos(k*.7854)),LVS=[0,1,2,3,4,5,6,7].map(k=>Math.sin(k*.7854));let LVM=null;
const LV0=(x,y,hw)=>{let m=HT(x,y);for(let k=0;k<8;k++){const h=HT(x+LVC[k]*hw,y+LVS[k]*hw);if(h>m)m=h;}return m;};
const LV=(x,y,hw)=>{if(!LVM||hw!==8)return LV0(x,y,hw);const key=x*7919.5+y,e=LVM.get(key);if(e!==undefined&&e[0]===x&&e[1]===y)return e[2];const v=LV0(x,y,hw);if(e===undefined)LVM.set(key,[x,y,v]);return v;};
const RL=(x,y,nx,ny,hw,nb)=>{const g=LV(x,y,8);if(nb||!BRH)return g;const b=RZ(x,y,ny,-nx);return b>g?b:g;},LVZ=(x,y)=>LZ+LV(x+TOX,y+TOY,8);
// X (optional) = {a:[],c:code,L:length}: per corner [across offset from the centre line, distance along, street code, street length], the street frame the road and pavement shaders draw lanes, tiles and wear in
function ribbon(pos,p,w,z,rd,X){let cu=0;const h=w/2,X6=X?(a,b)=>X.a.push(h,a,X.c,X.L,-h,a,X.c,X.L,h,b,X.c,X.L,h,b,X.c,X.L,-h,a,X.c,X.L,-h,b,X.c,X.L):null;for(let i=0;i+1<p.length;i++){const A=p[i],B=p[i+1],dx=B[0]-A[0],dy=B[1]-A[1],l=Math.hypot(dx,dy);if(l<.01)continue;const nx=-dy/l*w/2,ny=dx/l*w/2,n=DEM?Math.max(1,Math.ceil(l/(rd?12:25))):1;
    if(rd&&DEM){const ux=-dy/l,uy=dx/l;let zp=z+LZ+RL(A[0]+TOX,A[1]+TOY,ux,uy,rd);for(let k=0;k<n;k++){const ax=A[0]+dx*k/n,ay=A[1]+dy*k/n,bx=A[0]+dx*(k+1)/n,by=A[1]+dy*(k+1)/n,zq=z+LZ+RL(bx+TOX,by+TOY,ux,uy,rd);pos.push(ax+nx,ay+ny,zp,ax-nx,ay-ny,zp,bx+nx,by+ny,zq,bx+nx,by+ny,zq,ax-nx,ay-ny,zp,bx-nx,by-ny,zq);if(X6)X6(cu+l*k/n,cu+l*(k+1)/n);zp=zq;}cu+=l;continue;}
    for(let k=0;k<n;k++){const ax=A[0]+dx*k/n,ay=A[1]+dy*k/n,bx=A[0]+dx*(k+1)/n,by=A[1]+dy*(k+1)/n,P=(x,y)=>pos.push(x,y,z+hz(x,y));P(ax+nx,ay+ny);P(ax-nx,ay-ny);P(bx+nx,by+ny);P(bx+nx,by+ny);P(ax-nx,ay-ny);P(bx-nx,by-ny);if(X6)X6(cu+l*k/n,cu+l*(k+1)/n);}cu+=l;}}
function quad(pos,x,y,h,len,wid,z){const cs=Math.cos(h),sn=Math.sin(h),ax=cs*len/2,ay=sn*len/2,bx=-sn*wid/2,by=cs*wid/2;z+=LVZ(x,y);
  pos.push(x-ax+bx,y-ay+by,z,x-ax-bx,y-ay-by,z,x+ax+bx,y+ay+by,z,x+ax+bx,y+ay+by,z,x-ax-bx,y-ay-by,z,x+ax-bx,y+ay-by,z);}
function triT(pos,a,b,c,z,dep){const ab=Math.hypot(a[0]-b[0],a[1]-b[1]),bc=Math.hypot(b[0]-c[0],b[1]-c[1]),ca=Math.hypot(c[0]-a[0],c[1]-a[1]),m=Math.max(ab,bc,ca);
  if(!DEM||m<22||dep>9){pos.push(a[0],a[1],z+hz(a[0],a[1]),b[0],b[1],z+hz(b[0],b[1]),c[0],c[1],z+hz(c[0],c[1]));return;}
  if(m===ab){const q=[(a[0]+b[0])/2,(a[1]+b[1])/2];triT(pos,a,q,c,z,dep+1);triT(pos,q,b,c,z,dep+1);}else if(m===bc){const q=[(b[0]+c[0])/2,(b[1]+c[1])/2];triT(pos,a,b,q,z,dep+1);triT(pos,a,q,c,z,dep+1);}else{const q=[(c[0]+a[0])/2,(c[1]+a[1])/2];triT(pos,a,b,q,z,dep+1);triT(pos,q,b,c,z,dep+1);}}
function lean(g){g.computeBoundingSphere();g.computeBoundingBox();const drop=function(){this.array=new this.array.constructor(1);};for(const k in g.attributes)g.attributes[k].onUpload(drop);if(g.index)g.index.onUpload(drop);return g;}
// (build speed) the same normals as three's computeVertexNormals — same arithmetic in the same order, so bit for bit equal — without its per-vertex Vector3 calls
function fastN(g){const P=g.attributes.position.array,X=g.index?g.index.array:null,n=g.attributes.position.count,N=new Float32Array(n*3);
  if(X){for(let u=0;u+2<X.length;u+=3){const d=X[u]*3,p=X[u+1]*3,m=X[u+2]*3,bx=P[p],by=P[p+1],bz=P[p+2],cx=P[m]-bx,cy=P[m+1]-by,cz=P[m+2]-bz,ax=P[d]-bx,ay=P[d+1]-by,az=P[d+2]-bz,x=cy*az-cz*ay,y=cz*ax-cx*az,z=cx*ay-cy*ax,
      a0=N[d]+x,a1=N[d+1]+y,a2=N[d+2]+z,o0=N[p]+x,o1=N[p+1]+y,o2=N[p+2]+z,l0=N[m]+x,l1=N[m+1]+y,l2=N[m+2]+z;N[d]=a0;N[d+1]=a1;N[d+2]=a2;N[p]=o0;N[p+1]=o1;N[p+2]=o2;N[m]=l0;N[m+1]=l1;N[m+2]=l2;}}
  else for(let t=0;t+2<n;t+=3){const i=t*3,bx=P[i+3],by=P[i+4],bz=P[i+5],cx=P[i+6]-bx,cy=P[i+7]-by,cz=P[i+8]-bz,ax=P[i]-bx,ay=P[i+1]-by,az=P[i+2]-bz,x=cy*az-cz*ay,y=cz*ax-cx*az,z=cx*ay-cy*ax;N[i]=N[i+3]=N[i+6]=x;N[i+1]=N[i+4]=N[i+7]=y;N[i+2]=N[i+5]=N[i+8]=z;}
  for(let i=0;i<N.length;i+=3){const x=N[i],y=N[i+1],z=N[i+2],s=1/(Math.sqrt(x*x+y*y+z*z)||1);N[i]=x*s;N[i+1]=y*s;N[i+2]=z*s;}g.setAttribute('normal',new T.BufferAttribute(N,3));return g;}
function packRq(a){const n=a.length,o=new Int16Array(n);for(let i=0;i<n;i+=4){const al=a[i+1],L=a[i+3];o[i]=Math.max(-32767,Math.min(32767,Math.round(a[i]*100)));o[i+1]=Math.round(((al%655)+655)%655*50);o[i+2]=Math.round(a[i+2]);o[i+3]=Math.round(Math.max(0,Math.min(20,al,L-al))*1000);}return o;}
function geoOf(pos,uv,rq){const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(pos,3));if(uv)g.setAttribute('uv',new T.Float32BufferAttribute(uv,2));if(rq)g.setAttribute('rq',new T.BufferAttribute(packRq(rq),4));fastN(g);return lean(g);}
function flatTris(pos,poly,z){const tri=T.ShapeUtils.triangulateShape(poly.map(q=>new T.Vector2(q[0],q[1])),[]);for(const t of tri)triT(pos,poly[t[0]],poly[t[1]],poly[t[2]],z,0);}
// landmark stone (models from lmk3, plain vertex colour): ashlar courses drawn on the GPU from the world position on upright faces: 0.45 m courses, 0.9 m blocks set half over on alternate courses,
// each block a little lighter/darker/warmer, thin joints that fade out with distance (no shimmer); dark parts (windows, under 0.25 brightness) are left alone. No textures, no extra draw calls. Sizes are ours.
// lmz: the height in the landmark's own frame (= position.z of the unmerged model), a vertex attribute so landmarks merged into one mesh (see 'landmark clusters') light the same at night
function lmBlocks(m){m.userData.lbk=1;const pb=m.onBeforeCompile,pk=m.customProgramCacheKey;m.extensions=Object.assign(m.extensions||{},{derivatives:true});m.onBeforeCompile=(sh,r)=>{if(pb&&pb!==T.Material.prototype.onBeforeCompile)pb(sh,r);
  sh.uniforms.glLP=GLNU.glLP;sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vLw;varying vec3 vLn;varying float vLz;attribute float lmz;').replace('#include <begin_vertex>','#include <begin_vertex>\nvLw=(modelMatrix*vec4(transformed,1.)).xyz;vLn=mat3(modelMatrix)*objectNormal;vLz=lmz;');
  sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vLw;varying vec3 vLn;varying float vLz;\n#ifndef GLNL\nuniform vec4 glLP;\n#endif\nfloat lH(vec2 p){p=fract(p*vec2(.1031,.1030));p+=dot(p,p.yx+33.33);return fract((p.x+p.y)*p.x);}')
   .replace('#include <color_fragment>','#include <color_fragment>\n{vec3 n=normalize(vLn);float lu=dot(diffuseColor.rgb,vec3(.3,.59,.11));if(abs(n.z)<.6&&lu>.25){vec2 h=normalize(n.xy+1e-4);float s=dot(vLw.xy,vec2(-h.y,h.x))*1.1,z=vLw.z*2.2,cy=floor(z),kp=mod(cy,2.)*.5,bx=floor(s+kp);vec2 f=fract(vec2(s+kp,z)),w=fwidth(vec2(s,z));float j=lH(vec2(bx,cy)),j2=lH(vec2(cy,bx)+7.),fo=1.-smoothstep(.08,.3,max(w.x,w.y));float jn=max(1.-smoothstep(0.,max(w.y*1.2,.03),min(f.y,1.-f.y)),1.-smoothstep(0.,max(w.x*1.2,.02),min(f.x,1.-f.x)))*fo;diffuseColor.rgb*=(1.-.14*jn)*(1.+((j-.5)*.12+(j2-.5)*vec3(.06,0.,-.07))*(.4+.6*fo));}}')
   // glnight: at night the landmarks are floodlit warm from below (walls brightest near the foot, a little brighter under each 7.5 m storey line; tops and roofs only a little),
   // npol: the floodlight falls in pools, one lamp every 8 m along a wall (cosine along the wall, fading into an even wash ~15 m up), and fades a little faster with height, so a long wall is not one flat sheet.
   // The stone itself takes 60 % less of the moon, sky and lamp light at night (its day colour is nearly white, which read as flat cold white), and the floodlight is stronger (.5, was .34), so the warm light carries the wall. Game look.
   // and their fountains glow from inside, slowly changing colour as the singing fountains do (water = the model's blue and foam colours)
   // npol: the Cascade's water (its own greener tint: g between .83 b and .93 b, r under .5 b, so no other landmark colour matches; see lmk3) is lit steady cool white-blue with thin falling streaks on upright faces, so it no longer turns into a magenta square. Game look.
   .replace('#include <emissivemap_fragment>','#include <emissivemap_fragment>\nif(glLP.x>.004){vec3 c0=diffuseColor.rgb;if(c0.b>c0.r*1.12&&c0.b>.55){if(c0.g>c0.b*.83&&c0.g<c0.b*.93&&c0.r<c0.b*.5){float up=1.-smoothstep(.3,.7,abs(normalize(vLn).z));totalEmissiveRadiance+=vec3(.5,.74,1.)*(.28+up*.34*(.6+.4*sin(vLw.z*2.6+glLP.z*5.+lH(vec2(floor((vLw.x+vLw.y)*2.5),3.))*6.2832)))*glLP.x;}else{float hu=fract(glLP.z*.05+vLw.x*.012+vLw.y*.009);totalEmissiveRadiance+=mix(vec3(.2,.55,1.),.5+.5*cos(6.2832*(hu+vec3(0.,.33,.67))),.75)*(.65+.35*sin(glLP.z*1.3+vLz*1.7))*glLP.x;}}'
     +'else{vec3 fn=normalize(vLn);float fv=1.-smoothstep(.55,.8,abs(fn.z)),fz=max(vLz,0.);vec2 fh=normalize(fn.xy+1e-4);float fp=.5+.5*cos(dot(vLw.xy,vec2(-fh.y,fh.x))*.785);diffuseColor.rgb*=1.-.6*glLP.x;totalEmissiveRadiance+=c0*vec3(1.,.64,.34)*glLP.x*(.04+fv*.5*(.12+.88*exp(-fz*.075))*(.8+.3*pow(1.-fract(vLz/7.5),4.))*mix(1.,.5+fp*fp,exp(-fz*.14)));}}');};
  m.customProgramCacheKey=()=>(pk?pk.call(m):'')+'lbk';m.needsUpdate=true;}
// facade shading, on every graphics level (GPU only, no extra draw calls). Uses the wall picture's alpha (255 = stone, 254 = glass/frames/curtains/units) and the 'fh' attribute
// per wall vertex: x = height above the building's foot, y = building height, z = building seed 0..1. Parts without 'fh' (y = 0) are left alone.
// o.k: t tuff ashlar (block-by-block tone keyed to the 16 x 8 px blocks of the picture), p Soviet panels (panel tone, patchy stains), s plaster/landmark stone, g glass, h shop floor; o.US: metres per picture width; o.tint: stone colour per vertex.
// Every kind: weathering streaks (amount per building), soft dark band under the cornice (h >= 9 m, where the cornice is), slightly darker street level. Strengths are ours (tuned by eye).
function facadeSh(m,o){const pb=m.onBeforeCompile,pk=m.customProgramCacheKey,k=o.k;m.onBeforeCompile=(sh,r)=>{if(pb&&pb!==T.Material.prototype.onBeforeCompile)pb(sh,r);
  sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nattribute vec3 fh;varying vec3 vFh;').replace('#include <begin_vertex>','#include <begin_vertex>\nvFh=fh;');
  sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vFh;\n#ifndef GLNL\nuniform vec4 glLP;\n#endif\nfloat fH(vec2 p){p=fract(p*vec2(.1031,.1030));p+=dot(p,p.yx+33.33);return fract((p.x+p.y)*p.x);}float fN(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(fH(i),fH(i+vec2(1,0)),f.x),mix(fH(i+vec2(0,1)),fH(i+vec2(1,1)),f.x),f.y);}')
   .replace('#include <color_fragment>',(o.tint?'':'#include <color_fragment>\n')+'{float fm=1.;\n#ifdef USE_MAP\nfm=clamp((sampledDiffuseColor.a-.99608)*255.,0.,1.);\n#endif\n'+(o.tint?'#ifdef USE_COLOR\ndiffuseColor.rgb*=mix(vec3(1.),vColor,fm);\n#endif\n':'')
    +'if(vFh.y>.5){float z=vFh.x,H=vFh.y,sd=vFh.z;vec2 uv='+UVM+';float wx=uv.x*'+o.US.toFixed(1)+',f=1.;'
    +(k==='t'?'{float cy=floor(uv.y*32.),kp=1.-mod(cy,2.),bx=floor(uv.x*16.-kp*.5),j=fH(vec2(bx,cy)+sd*37.),j2=fH(vec2(cy,bx)+sd*11.);diffuseColor.rgb*=1.+((j-.5)*.16+(j2-.5)*vec3(.07,-.01,-.08))*fm;}':'')
    +(k==='p'?'{float j=fH(floor(uv*4.)+sd*19.);f*=1.+(j-.5)*.13*fm;f*=1.-.12*smoothstep(.5,.85,fN(vec2(wx,z)*.22+sd*9.))*fm;}':'')
    +(k!=='g'?'{float st=fN(vec2(wx*1.4+sd*50.,z*.07))*.75+fN(vec2(wx*5.,z*.3))*.25;f*=1.-('+(k==='p'?'.08+.14':'.04+.1')+'*fract(sd*7.31))*smoothstep(.5,.85,st)*fm;}':'')
    +'if(H>=9.)f*=1.-.3*smoothstep(H-1.9,H-.45,z)*step(z,H-.4);f*=mix(.88,1.,smoothstep(0.,10.,z));f*=1.-.12*(1.-smoothstep(0.,.8,z))*fm;diffuseColor.rgb*=f;}}')
   // glnight: lit windows per window (cell of the picture) and per building: each building its own share of the picture's lit windows (50-100 %), each window its own brightness, about one in five cool white;
   // late at night (glLP.y) the share drops by up to 45 % (shops: 35 %). Game look, not data.
   .replace('#include <emissivemap_fragment>','#include <emissivemap_fragment>\n#ifdef USE_EMISSIVEMAP\nif(vFh.y>.5){vec2 gc=floor('+UVM+'*'+(k==='h'?'vec2(4.,1.)':'4.')+');float g1=fH(gc+vFh.z*53.1),g2=fH(gc.yx+vFh.z*17.3+3.),gp='+(k==='h'?'.95-.35*glLP.y':'mix(.5,1.,fract(vFh.z*13.7))*(1.-.45*glLP.y)')+';'
     +'totalEmissiveRadiance*=step(g1,gp)*mix(.55,1.35,g2)*(g2<.2?vec3(.72,.92,1.7):vec3(1.));}\n#endif\n');sh.uniforms.glLP=GLNU.glLP;};
  m.customProgramCacheKey=()=>(pk?pk.call(m):'')+'fx'+k+(o.tint?1:0);return m;}
let WCL=[];function materials(eve,night){const M={},ds=T.DoubleSide,walls=['#c98f7c','#d3a384','#b5705c','#d9c3a0','#6f5a55','#c9a274','#8fb0c2','#b9b2a6'];
  // ---- facade pictures, generated (no photos). One wall cell = 64 px = 3.5 m x 3.2 m (one window, one floor); 4 x 4 cells per 256 px picture.
  // Wall stone keeps alpha 255; glass, frames, curtains, AC units and dishes get alpha 254, so the shader (facadeSh) tints and weathers only the stone.
  // The lit-window picture is drawn at half size (128 px) to save memory. Which windows are lit: the same 16 seeds per wall type as before (38% lit).
  // w0, w1, w2, w4, w5 are not made: their walls are merged into wA (one material, stone colour per building), so only wA, w3 (plaster), w6 (glass), w7 (panels) need pictures.
  const FX=s=>()=>{s=(s*1103515245+12345)&0x7fffffff;return s/0x7fffffff;},F=(g,c,x,y,w,h)=>{g.fillStyle=c;g.fillRect(x,y,w,h);},
    unmask=(g,w,h,R)=>{const d=g.getImageData(0,0,w,h),a=d.data;for(const r of R)for(let y=Math.max(0,r[1]|0);y<Math.min(h,(r[1]+r[3])|0);y++)for(let x=Math.max(0,r[0]|0);x<Math.min(w,(r[0]+r[2])|0);x++)a[(y*w+x)*4+3]=254;g.putImageData(d,0,0);},
    FRC=['#ebe9e3','#6a4a33','#4b4f55','#d9d4c8'],LTC=['#ffc869','#ffd79a','#ffb25e','#fff0d2','#e8a050'];
  // one window: carved stone surround and sill (stone), shaded reveal (stone in shade: darker under the lintel, one side lit, one in shade = fake depth), frame, glass with sky reflection, curtains/blinds, glare.
  // c: fr frame colour, cu curtain kind (0 none, 1 side curtains, 2 tulle, 3 blinds, 4 roller blind), cl tone, ac AC unit, ds satellite dish, lc lit colour; em: lit-window picture (on = lit)
  const win=(g,ox,oy,ow,oh,c,kind,em,on,Mk)=>{const fx=ox+3,fy=oy+4,fw=ow-5,fh=oh-5,mx=fx+(fw>>1);
    if(em){if(on){F(g,LTC[c.lc],fx,fy,fw,fh);if(c.cu===1){F(g,'rgba(120,60,10,.45)',fx,fy,fw*.3,fh);F(g,'rgba(120,60,10,.45)',fx+fw*.7,fy,fw*.3,fh);}if(c.cu===3)for(let y=fy+fh*.35;y<fy+fh;y+=3)F(g,'rgba(0,0,0,.35)',fx,y,fw,1);if(c.cu===4)F(g,'rgba(110,50,10,.55)',fx,fy,fw,fh*.4);F(g,'#000',mx-1,fy,2,fh);if(kind==='t')F(g,'#000',fx,fy+fh*.3,fw,2);}
      if(c.ac)F(g,'#000',ox+ow+5,oy+oh-13,11,8);return;}
    if(kind!=='p'){F(g,'rgba(255,250,244,.42)',ox-4,oy-4,ow+8,oh+4);F(g,'rgba(70,40,30,.22)',ox-5,oy-5,ow+10,1);F(g,'rgba(70,40,30,.16)',ox-5,oy-4,1,oh+4);F(g,'rgba(70,40,30,.16)',ox+ow+4,oy-4,1,oh+4);
      if(kind==='t'&&c.ky){F(g,'rgba(255,252,248,.5)',ox+(ow>>1)-3,oy-7,6,7);F(g,'rgba(70,40,30,.2)',ox+(ow>>1)-3,oy-7,1,7);}}
    F(g,'rgba(255,252,246,.6)',ox-4,oy+oh,ow+8,3);F(g,'rgba(40,25,20,.3)',ox-3,oy+oh+3,ow+6,2);F(g,'rgba(40,25,20,.1)',ox-2,oy+oh+5,ow+4,2);
    F(g,'#a39b94',ox,oy,ow,oh);F(g,'rgba(20,10,5,.42)',ox,oy,ow,4);F(g,'rgba(20,10,5,.22)',ox,oy,3,oh);F(g,'rgba(255,255,255,.2)',ox+ow-2,oy+4,2,oh-4);
    Mk.push([fx,fy,fw,fh]);F(g,FRC[c.fr],fx,fy,fw,fh);
    const gr=g.createLinearGradient(0,fy,0,fy+fh),t=c.cl;gr.addColorStop(0,t<.5?'#a7bccb':'#8a9fb0');gr.addColorStop(.45,t<.5?'#46576a':'#3a4652');gr.addColorStop(1,'#232a31');
    const P=[[fx+2,fy+2,mx-fx-3,fh-4],[mx+1,fy+2,fx+fw-mx-3,fh-4]];
    for(const p of P){g.fillStyle=gr;g.fillRect(p[0],p[1],p[2],p[3]);
      if(c.cu===1){F(g,'#e2d6c2',p[0],p[1],p[2]*.35,p[3]);F(g,'rgba(0,0,0,.12)',p[0]+2,p[1],1,p[3]);}
      else if(c.cu===2){F(g,'rgba(236,232,224,.55)',p[0],p[1],p[2],p[3]);for(let x=p[0]+1;x<p[0]+p[2];x+=3)F(g,'rgba(0,0,0,.07)',x,p[1],1,p[3]);}
      else if(c.cu===3){for(let y=p[1]+p[3]*.3;y<p[1]+p[3];y+=2)F(g,'rgba(222,218,208,.75)',p[0],y,p[2],1);}
      else if(c.cu===4)F(g,['#d9c7a2','#b98f5e','#e6e1d6'][Math.floor(c.cl*3)%3],p[0],p[1],p[2],p[3]*.45);}
    if(kind==='t'&&fh>24){F(g,FRC[c.fr],fx,fy+Math.round(fh*.3),fw,2);}
    F(g,'rgba(255,255,255,.16)',fx+3,fy+3,2,fh*.5);F(g,'rgba(0,0,0,.25)',fx,fy+fh-1,fw,1);
    // AC unit under the right side of the window, with a drip stain below; a satellite dish by the upper left corner
    if(c.ac){const ax=ox+ow+5,ay=oy+oh-13;F(g,'rgba(40,25,20,.2)',ax+1,ay+8,11,2);F(g,'rgba(60,45,35,.12)',ax+8,ay+10,2,18);Mk.push([ax,ay,11,8]);F(g,'#d6d6d2',ax,ay,11,8);for(let x=ax+1;x<ax+7;x+=2)F(g,'#9a9a96',x,ay+1,1,6);F(g,'#7d7d79',ax+7,ay+2,3,4);}
    if(c.ds){const dx=ox-8,dy=oy+5;F(g,'rgba(40,25,20,.18)',dx-2,dy+1,8,8);Mk.push([dx-4,dy-4,8,8]);g.fillStyle='#dcdcd8';g.beginPath();g.arc(dx,dy,4,0,6.283);g.fill();g.fillStyle='rgba(0,0,0,.18)';g.beginPath();g.arc(dx+1,dy+1,2.5,0,6.283);g.fill();F(g,'#555',dx,dy,4,1);}};
  const mkW=(base,wi,key)=>{const lit=[];{const r=FX(wi*131+7);for(let i=0;i<16;i++)lit.push(r()<.38);}
    const kind=wi===6?'g':wi===7?'p':wi===3?'s':'t',C=[];{const r=FX(wi*977+5);for(let i=0;i<16;i++)C.push({fr:r()<.55?0:r()<.5?1:r()<.5?2:3,cu:Math.floor(r()*5),cl:r(),ac:r()<.16,ds:r()<.07,lc:Math.floor(r()*5),ky:r()<.4});}
    const draw=em=>(g,w,h)=>{const R=FX(wi*97+13),Mk=[];if(em){g.fillStyle='#000';g.fillRect(0,0,w,h);g.scale(.5,.5);}
      else if(kind==='t'){F(g,'#f4f1ec',0,0,256,256);
        // tuff ashlar: courses 0.4 m (8 px), blocks 0.875 m (16 px) set half a block over on every second course; each block a little lighter, darker, warmer or cooler; porous speckle
        for(let y=0,k=0;y<256;y+=8,k++){for(let x=(k%2)*8-16;x<256;x+=16){const q=R();F(g,q<.25?'rgba(150,80,55,.09)':q<.45?'rgba(90,70,60,.07)':q>.8?'rgba(255,255,255,.5)':q>.65?'rgba(120,120,135,.06)':'rgba(0,0,0,0)',x,y,16,8);F(g,'rgba(95,65,55,.11)',x,y,1,8);}F(g,'rgba(95,65,55,.13)',0,y,256,1);F(g,'rgba(255,255,255,.18)',0,y+1,256,1);}
        for(let i=0;i<900;i++){F(g,R()<.6?'rgba(90,55,45,.16)':'rgba(255,255,255,.35)',R()*256,R()*256,1,1);}}
      else if(kind==='s'){F(g,base,0,0,256,256);for(let i=0;i<60;i++){const x=R()*256,y=R()*256,r=6+R()*18;g.fillStyle=R()<.5?'rgba(255,255,255,.06)':'rgba(80,60,40,.05)';g.beginPath();g.arc(x,y,r,0,6.283);g.fill();}
        for(let r=0;r<4;r++){F(g,'rgba(255,255,255,.3)',0,r*64,256,3);F(g,'rgba(60,40,25,.18)',0,r*64+3,256,1);}for(let i=0;i<600;i++)F(g,'rgba(70,50,30,.1)',R()*256,R()*256,1,1);}
      else if(kind==='p'){F(g,base,0,0,256,256);
        // Soviet panel block: one panel per cell, pebble-dash grain, each panel its own tone, dark joints with lighter sealant, rain stains under joints and sills
        for(let r=0;r<4;r++)for(let c=0;c<4;c++){const q=R();F(g,q<.3?'rgba(70,60,50,.08)':q>.7?'rgba(255,255,255,.12)':'rgba(0,0,0,0)',c*64,r*64,64,64);}
        for(let i=0;i<2600;i++)F(g,R()<.5?'rgba(60,55,50,.13)':'rgba(255,255,250,.18)',R()*256,R()*256,1,1);
        for(let r=0;r<4;r++)for(let c=0;c<4;c++){const x=c*64,y=r*64;if(R()<.6){const gr=g.createLinearGradient(0,y,0,y+40);gr.addColorStop(0,'rgba(55,50,45,.16)');gr.addColorStop(1,'rgba(55,50,45,0)');g.fillStyle=gr;g.fillRect(x+2+R()*50,y+2,3+R()*6,40);}
          if(R()<.18){const gr=g.createLinearGradient(0,y+46,0,y+64);gr.addColorStop(0,'rgba(120,65,30,.16)');gr.addColorStop(1,'rgba(120,65,30,0)');g.fillStyle=gr;g.fillRect(x+30,y+46,3,18);}}
        for(let i=0;i<4;i++){F(g,'rgba(35,32,30,.5)',0,i*64,256,2);F(g,'rgba(240,236,228,.22)',0,i*64+2,256,1);F(g,'rgba(35,32,30,.5)',i*64,0,2,256);F(g,'rgba(240,236,228,.22)',i*64+2,0,1,256);}}
      else{F(g,'#5d6e7a',0,0,256,256);}
      for(let r=0;r<4;r++)for(let c=0;c<4;c++){const cx=c*64,cy=r*64,on=lit[r*4+c],cc=C[r*4+c];
        if(kind==='g'){// curtain wall: a spandrel band at each floor, four panes per cell, each pane its own tone; offices lit in whole cells
          if(em){if(on){F(g,'#fff1d6',cx,cy,64,50);for(let k=0;k<4;k++)if((k+r+c)%3===0)F(g,'#000',cx+k*16,cy,16,50);for(let k=0;k<=4;k++)F(g,'#000',cx+k*16-1,cy,2,50);}continue;}
          Mk.push([cx,cy,64,64]);F(g,cc.cl<.5?'#66747e':'#7c8890',cx,cy+50,64,14);F(g,'rgba(255,255,255,.18)',cx,cy+50,64,1);
          for(let k=0;k<4;k++){const gr=g.createLinearGradient(0,cy,0,cy+50),v=FX(r*31+c*7+k*3+wi)();gr.addColorStop(0,v<.5?'#b7cbd6':'#9fb8c8');gr.addColorStop(.6,v<.3?'#4f6a7e':'#6f8a9c');gr.addColorStop(1,'#3e5262');g.fillStyle=gr;g.fillRect(cx+k*16,cy,16,50);if(v>.8)for(let y=cy+2;y<cy+30;y+=2)F(g,'rgba(230,230,225,.5)',cx+k*16,y,16,1);}
          for(let k=0;k<=4;k++)F(g,'#2f363c',cx+k*16-1,cy,2,64);F(g,'#2f363c',cx,cy+49,64,2);continue;}
        const p=kind==='p',ow=p?24:26,oh=p?30:36,ox=cx+(p?20:19),oy=cy+(p?14:10);win(g,ox,oy,ow,oh,cc,kind,em,on,Mk);}
      if(!em&&Mk.length)unmask(g,w,h,Mk);};
    const m=new T.MeshStandardMaterial({map:ctex(256,256,draw(false)),roughness:kind==='g'?.35:.9,metalness:kind==='g'?.3:0,side:ds});{m.emissiveMap=ctex(128,128,draw(true));m.emissive=new T.Color('#ffb04a');m.emissiveIntensity=0;m.userData.ei=1.1;}M[key]=m;m.userData.fx={k:kind,US:14,tint:key==='wA'};};
  [3,6,7].forEach(wi=>mkW(walls[wi],wi,'w'+wi));mkW('#ffffff',0,'wA');M.wA.vertexColors=true;WCL=walls;
  // landmark stone: tuff with an arcade at the base and tall arched windows, as on Republic Square (256 px; courses, framed arched windows with shaded reveals, pilasters)
  const lmd=em=>(g,w,h)=>{if(em){F(g,'#000',0,0,w,h);g.scale(.5,.5);}else{F(g,'#f0c9a4',0,0,256,256);const R=FX(71);for(let y=0,k=0;y<256;y+=12,k++){for(let x=(k%2)*12-24;x<256;x+=24){const q=R();F(g,q<.3?'rgba(150,70,40,.08)':q>.75?'rgba(255,245,230,.25)':'rgba(0,0,0,0)',x,y,24,12);F(g,'rgba(120,60,35,.18)',x,y,1,12);}F(g,'rgba(120,60,35,.2)',0,y,256,1);}for(let i=0;i<700;i++)F(g,'rgba(110,55,35,.14)',R()*256,R()*256,1,1);}
    const arch=(x,y,ww,hh,fill)=>{g.fillStyle=fill;g.beginPath();g.moveTo(x,y+hh);g.lineTo(x,y+ww/2);g.arc(x+ww/2,y+ww/2,ww/2,Math.PI,0);g.lineTo(x+ww,y+hh);g.fill();};
    for(let c=0;c<4;c++){const x=c*64+16;
      if(!em){F(g,'rgba(255,240,225,.3)',c*64+2,0,8,256);F(g,'rgba(110,50,30,.18)',c*64+10,0,1,256);arch(x-3,256-66,38,66,'rgba(255,240,225,.35)');}
      arch(x,256-60,32,60,em?'#ffc869':'#4a3328');if(!em){F(g,'rgba(0,0,0,.35)',x,256-44,32,6);}
      for(let r=0;r<2;r++){const y=24+r*76;if(!em){arch(x-3,y-3,30,52,'rgba(255,240,225,.4)');F(g,'rgba(255,240,225,.6)',x-5,y+48,32,3);F(g,'rgba(60,30,20,.3)',x-4,y+51,30,2);arch(x,y,24,48,'#8f7363');F(g,'rgba(30,15,10,.35)',x,y+12,3,36);}
        arch(x+3,y+4,18,42,em?'#ffc869':'#2f3a44');if(!em){F(g,'rgba(160,185,200,.35)',x+3,y+8,18,10);F(g,'#e6ddd0',x+11,y+4,2,42);F(g,'#e6ddd0',x+3,y+24,18,2);}}}};
  M.ws=new T.MeshStandardMaterial({map:ctex(256,256,lmd(false)),roughness:.85,side:ds});{M.ws.emissiveMap=ctex(128,128,lmd(true));M.ws.emissive=new T.Color('#ffb04a');M.ws.emissiveIntensity=0;M.ws.userData.ei=1;}M.ws.userData.fx={k:'s',US:14};
  // shop floor: four shop fronts per 28 m picture (512 x 128 px), each 7 m: stone piers, lintel and plinth (tinted with the building's stone), an abstract sign band (colour blocks, no text or logos), a striped or plain awning on some,
  // a display window with shelves and goods as small colour blocks, a glazed door. Lit at night: windows, door and half of the signs.
  const shopT=em=>ctex(em?256:512,em?64:128,(g,w,h)=>{const Mk=[],SC=['#9e2a2b','#1d5c63','#2e6b3a','#c48a1c','#23305a','#f1ede4','#5b2a4a','#3d3d3d'];if(em){F(g,'#000',0,0,w,h);g.scale(.5,.5);}else F(g,'#efe9e1',0,0,512,128);
    for(let u=0;u<4;u++){const R=FX(4242+u*977),Q=FX(99+u*31),x0=u*128,sg=R()<.85,sc=SC[Math.floor(R()*SC.length)],aw=R()<.55,ac=SC[Math.floor(R()*5)],st=R()<.5,dl=R()<.5,lit=R()<.85,sl=R()<.5,gt=Math.floor(R()*3);
      if(!em){F(g,'rgba(90,60,45,.18)',x0+13,0,1,128);F(g,'rgba(90,60,45,.18)',x0+115,0,1,128);for(let y=0;y<128;y+=9)F(g,'rgba(90,60,45,.12)',x0,y,14,1);F(g,'rgba(0,0,0,.2)',x0,118,128,10);}
      // the opening: glass from y 28 to 118 between the piers
      const gx=x0+14,gw=100,dx=dl?gx+2:gx+gw-26;
      if(em){if(lit){F(g,'#ffcf86',gx,28,gw,90);F(g,'#000',dx-2,28,2,90);}if(sg&&sl){F(g,sc==='#f1ede4'?'#fff6dc':'#ffe0a0',gx-4,8,gw+8,20);}continue;}
      Mk.push([gx-4,8,gw+8,110]);
      const gr=g.createLinearGradient(0,28,0,118);gr.addColorStop(0,'#5a4a3c');gr.addColorStop(.5,'#3c342e');gr.addColorStop(1,'#2a2420');g.fillStyle=gr;g.fillRect(gx,28,gw,90);
      // goods: shelves (gt 0), racks of clothes (1), crates of fruit at the bottom (2)
      if(gt===0)for(let y=52;y<112;y+=16){F(g,'rgba(220,210,190,.35)',gx+4,y,gw-30,2);for(let x=gx+6;x<gx+gw-30;x+=5+Q()*4)F(g,SC[Math.floor(Q()*SC.length)],x,y-6,3,6);}
      else if(gt===1){F(g,'rgba(200,200,200,.4)',gx+8,50,gw-36,1);for(let x=gx+10;x<gx+gw-30;x+=6)F(g,SC[Math.floor(Q()*SC.length)],x,51,4,24+Q()*8);}
      else for(let x=gx+6;x<gx+gw-30;x+=14){F(g,'#7a5530',x,100,12,16);for(let k=0;k<6;k++)F(g,['#d94b2b','#e8a530','#7bb03a'][Math.floor(Q()*3)],x+1+k*2,97+Q()*3,2,3);}
      F(g,'rgba(170,195,210,.28)',gx,28,gw,22);g.fillStyle='rgba(255,255,255,.08)';g.beginPath();g.moveTo(gx+20,118);g.lineTo(gx+45,28);g.lineTo(gx+60,28);g.lineTo(gx+35,118);g.fill();
      F(g,'#2b2b2b',gx,28,gw,2);F(g,'#2b2b2b',gx,116,gw,2);F(g,'#2b2b2b',gx,28,2,90);F(g,'#2b2b2b',gx+gw-2,28,2,90);
      F(g,'#2b2b2b',dx-2,28,26,90);const dg=g.createLinearGradient(0,30,0,116);dg.addColorStop(0,'#4d5a63');dg.addColorStop(1,'#1d2226');g.fillStyle=dg;g.fillRect(dx+1,31,20,84);F(g,'#c9c9c9',dl?dx+17:dx+3,70,2,10);
      // sign band: plain colour with abstract light bars (no lettering); or stone with a small board
      if(sg){F(g,sc,gx-4,8,gw+8,20);const lc=sc==='#f1ede4'?'#3d3d3d':'#f4efe3';let x=gx+10+Q()*20;const n=3+Math.floor(Q()*4);for(let k=0;k<n&&x<gx+gw-14;k++){const bw=6+Q()*16;F(g,lc,x,13,bw,9);x+=bw+3+Q()*4;}F(g,'rgba(0,0,0,.25)',gx-4,27,gw+8,1);}
      else{F(g,'rgba(250,246,240,1)',gx-4,8,gw+8,20);F(g,sc,gx+30,11,40,13);}
      // awning: stripes or plain, with a scalloped edge and its shadow on the glass
      if(aw){for(let x=gx-4;x<gx+gw+4;x+=8)F(g,st&&((x-gx)/8|0)%2?'#f3efe6':ac,x,28,8,16);F(g,'rgba(0,0,0,.18)',gx-4,28,gw+8,3);g.fillStyle=ac;for(let x=gx-4;x<gx+gw+4;x+=8){g.beginPath();g.arc(x+4,44,4,0,3.1416);g.fill();}F(g,'rgba(0,0,0,.35)',gx,48,gw,6);}}
    if(!em)unmask(g,w,h,Mk);});
  M.shop=new T.MeshStandardMaterial({map:shopT(false),roughness:.7,side:ds,vertexColors:true});{M.shop.emissiveMap=shopT(true);M.shop.emissive=new T.Color('#ffb04a');M.shop.emissiveIntensity=0;M.shop.userData.ei=1.2;}M.shop.userData.fx={k:'h',US:28,tint:true};
  ['#b5533c','#8d837a','#968c82','#5d6470','#9c4a3a','#6f8a80'].forEach((c,i)=>{M['r'+i]=new T.MeshStandardMaterial({color:new T.Color(c).multiplyScalar(eve?.6:1),roughness:.8,side:ds});});
  M.rB=new T.MeshStandardMaterial({color:'#ffffff',vertexColors:true,roughness:.8,side:ds});M.pl=new T.MeshStandardMaterial({color:'#ffffff',vertexColors:true,roughness:.9,side:ds});
  M.lot=new T.MeshStandardMaterial({color:eve?'#857b6e':'#9a846f',roughness:1,side:ds});M.tree=new T.MeshStandardMaterial({color:eve?'#35593a':'#4f7f43',roughness:1,flatShading:true});M.cor=new T.MeshStandardMaterial({color:eve?'#8f7f72':'#cfc4b2',roughness:.9,side:ds});M.box=new T.MeshStandardMaterial({color:eve?'#6f6862':'#a8a39b',roughness:.9});
  M.dirt=new T.MeshStandardMaterial({color:eve?'#8a7458':'#cfae7c',roughness:1,side:ds});M.fence=new T.MeshStandardMaterial({color:eve?'#2f5f96':'#4a8fd6',roughness:.8,side:ds});M.slab=new T.MeshStandardMaterial({color:eve?'#77736e':'#b9b5ae',roughness:1,side:ds});M.crane=new T.MeshStandardMaterial({color:'#ffc21a',roughness:.6});
  M.wc=new T.MeshStandardMaterial({map:ctex(128,128,(g,w,h)=>{g.fillStyle=eve?'#8d8a86':'#c4c0b8';g.fillRect(0,0,w,h);for(let r=0;r<4;r++){g.fillStyle='rgba(0,0,0,.25)';g.fillRect(0,r*32,w,3);for(let c=0;c<4;c++){g.fillStyle='#3a3836';g.fillRect(c*32+7,r*32+8,18,19);}}}),roughness:1,side:ds});
  M.net=new T.MeshStandardMaterial({map:ctex(64,64,(g,w,h)=>{g.fillStyle=eve?'#2f7a52':'#3fae72';g.fillRect(0,0,w,h);g.strokeStyle='rgba(0,0,0,.22)';for(let i=0;i<=w;i+=8){g.beginPath();g.moveTo(i,0);g.lineTo(i,h);g.moveTo(0,i);g.lineTo(w,i);g.stroke();}}),roughness:1,side:ds});
  // street surfaces by day (tuned 7 Dec for the warm sunny look): darker asphalt, pavements, lots and paths in warm tuff beige rather than pale grey, so roads, pavements, parks and buildings read apart from the map view (lots: M.lot above)
  M.asp=new T.MeshStandardMaterial({color:eve?'#34363c':'#3a3d42',roughness:.95,side:ds});M.pave=new T.MeshStandardMaterial({color:eve?'#7f796f':'#a8917b',roughness:1,side:ds});
  M.grass=new T.MeshStandardMaterial({color:eve?'#3c5f38':'#86ae5e',roughness:1,side:ds});M.water=new T.MeshStandardMaterial({color:eve?'#2b566e':'#5fb5cf',roughness:.15,metalness:.35,side:ds});
  M.mark=new T.MeshBasicMaterial({color:eve?'#c9c4bd':'#f7f4ee',side:ds});M.ao=new T.MeshBasicMaterial({vertexColors:true,transparent:true,depthWrite:false,side:ds,polygonOffset:true,polygonOffsetFactor:-1,polygonOffsetUnits:-2});M.dark=new T.MeshStandardMaterial({color:'#22222a',roughness:.6});
  M.asp2=new T.MeshStandardMaterial({color:eve?'#3c3d41':'#44474c',roughness:1,side:ds});M.kerb=new T.MeshStandardMaterial({color:eve?'#b3ac9f':'#e8dfcf',roughness:1,side:ds});M.wall=new T.MeshStandardMaterial({color:eve?'#6f675d':'#9c9284',roughness:1,side:ds});M.bank=new T.MeshStandardMaterial({color:eve?'#55533f':'#8a8660',roughness:1,side:ds});
  {const bal=(glz,lit,em)=>ctex(64,64,(g,w,h)=>{g.fillStyle=em?'#000':(eve?'#8d877c':'#cdc6b8');g.fillRect(0,0,w,h);
      if(glz){g.fillStyle=em?(lit?'#ffc869':'#000'):(lit?'#ffe08a':eve?'#2b3a57':'#5f7c8e');g.fillRect(4,5,56,34);if(!em){g.fillStyle='rgba(255,255,255,.22)';g.fillRect(4,5,56,6);g.fillStyle=eve?'#77726a':'#e9e4d8';[4,22,40,58].forEach(x=>g.fillRect(x-1,5,3,34));g.fillRect(4,20,56,2);}}
      else{g.fillStyle=em?(lit?'#7a5a2a':'#000'):(lit?'#8a6a3a':eve?'#1c1d24':'#2c2f36');g.fillRect(3,4,58,36);if(!em){g.fillStyle='rgba(255,255,255,.07)';g.fillRect(3,4,7,36);g.fillRect(54,4,7,36);g.fillStyle=eve?'#3a3d47':'#4a515c';g.fillRect(22,10,20,30);}}
      if(!em){g.fillStyle='rgba(0,0,0,.28)';g.fillRect(0,39,w,2);g.fillStyle='rgba(0,0,0,.1)';for(let x=0;x<w;x+=16)g.fillRect(x,41,1,23);g.fillStyle='rgba(255,255,255,.25)';g.fillRect(0,0,w,3);}});
    [['bl0',0,0],['bl1',1,0],['bl0L',0,1],['bl1L',1,1]].forEach(q=>{const m=new T.MeshStandardMaterial({map:bal(q[1],q[2]&&eve,false),roughness:.9,side:ds});if(q[2]){m.emissiveMap=bal(q[1],true,true);m.emissive=new T.Color('#ffb04a');m.emissiveIntensity=0;m.userData.ei=1.1;}M[q[0]]=m;});M.door=new T.MeshStandardMaterial({color:eve?'#1d1a18':'#2e2823',roughness:.8,side:ds});}
  M.path=new T.MeshStandardMaterial({color:eve?'#8f897f':'#b19c83',roughness:1,side:ds});M.trk=new T.MeshStandardMaterial({color:eve?'#7d6f56':'#b9a47f',roughness:1,side:ds});M.gls=new T.MeshStandardMaterial({color:'#9fc4d8',transparent:true,opacity:.45,roughness:.1,side:ds,depthWrite:false});M.sign=new T.MeshBasicMaterial({color:'#2f7fd6',side:ds});M.mark.polygonOffset=true;M.mark.polygonOffsetFactor=-1;M.mark.polygonOffsetUnits=-1;
  if(QLV>0){for(const k in M){const m=M[k];if(m&&m.isMeshStandardMaterial&&m.map&&/^(w\d|wA|shop|bl\d)/.test(k))try{pbrize(m,/^w6/.test(k)?1.2:2.4);}catch(e){}}
    // (draw calls) the four balcony pictures (open / glazed, unlit / lit at night) side by side in one 256 x 64 picture, so the balconies of a tile are one mesh: one draw (and one shadow draw) instead of four.
    // The tile build puts each balcony's u into its quarter (see BX). Normal and roughness pictures are made per balcony first (pbrize above), then joined, so every pixel is the same as before; the edge columns of all four pictures are alike, so filtering across a quarter's edge changes nothing.
    {const K=['bl0','bl1','bl0L','bl1L'],J=(f,lin,bk)=>{const c=document.createElement('canvas');c.width=256;c.height=64;const g=c.getContext('2d');if(bk){g.fillStyle='#000';g.fillRect(0,0,256,64);}K.forEach((k,i)=>{const t=f(M[k]);if(t&&t.image)g.drawImage(t.image,i*64,0);});const x=new T.CanvasTexture(c);x.wrapS=x.wrapT=T.RepeatWrapping;x.anisotropy=4;return lin?x:SRGB(x);},a=M.bl0L,m=new T.MeshStandardMaterial({map:J(q=>q.map),roughness:.9,side:ds});
      if(a.roughnessMap){m.roughnessMap=m.metalnessMap=J(q=>q.roughnessMap,1);m.roughness=1;m.metalness=1;m.normalMap=J(q=>q.normalMap,1);m.normalScale=a.normalScale.clone();}
      m.emissiveMap=J(q=>q.emissiveMap,0,1);m.emissive=new T.Color('#ffb04a');m.emissiveIntensity=0;m.userData.ei=1.1;M.blA=m;K.forEach(k=>{delete M[k];});}
    const PH=!!texSet(),d=(nm,mode,k,s,ns)=>PH?{nm,mode,k,s,ns}:undefined;
    [['asp',.9,.12,.045,.22,.06,d('asphalt_01','w',3.2,.85)],['asp2',.9,.12,.045,.22,.06,d('asphalt_01','w',3.2,.85)],['pave',1.6,.06,.08,.14,.05,d('concrete_pavement_02','w',2.6,.8)],['lot',1.6,.06,.06,.14,.05,d('concrete_pavement_02','w',2.6,.7)],['path',1.6,.06,.08,.12,.05,d('concrete_pavement_02','w',2.2,.8)],
     ['trk',.5,.14,.05,.2,0,d('dirt_aerial_03','w',7,.8)],['grass',.7,.22,.03,.3,0],['dirt',.6,.14,.05,.2,0,d('dirt_aerial_03','w',7,.8)],['bank',.6,.14,.05,.2,0,d('dirt_aerial_03','w',7,.7)],['wall',.5,.1,.05,.16,.06,d('sandstone_blocks_04','v',2.4,.9)],
     ['r0',.35,.08,.06,.14,0,d('bitumen','w',3,.75)],['r1',.35,.08,.06,.14,0,d('bitumen','w',3,.75)],['r2',.35,.08,.06,.14,0,d('bitumen','w',3,.75)],['r3',.35,.08,.06,.14,0,d('bitumen','w',3,.75)],['r4',.35,.06,.06,.12,0,d('corrugated_iron','w',2.2,.85)],
     ['w0',0,0,0,0,0,d('sandstone_blocks_04','uv',2.6,.9)],['w1',0,0,0,0,0,d('sandstone_blocks_04','uv',2.6,.9)],['w2',0,0,0,0,0,d('sandstone_blocks_04','uv',2.6,.9)],['w3',0,0,0,0,0,d('painted_plaster_wall','uv',3,.7)],['w4',0,0,0,0,0,d('sandstone_blocks_04','uv',2.6,.9)],['w5',0,0,0,0,0,d('sandstone_blocks_04','uv',2.6,.9)],['w7',0,0,0,0,0,d('concrete_slab_wall_02','uv',3.4,.45)],['wA',0,0,0,0,0,d('sandstone_blocks_04','uv',2.6,.5)],['rB',.35,.08,.06,.14,0,d('bitumen','w',3,.75)]]
      .forEach(q=>{const m=M[q[0]];if(m&&m.isMeshStandardMaterial&&(q[1]||q[6]))GRN(m,q[1],q[2],q[3],q[4],q[5],q[6]);});}
  // facade shading on the wall, landmark and shop materials, after GRN (which sets its own onBeforeCompile); the merged wall wA gets its stone colour per building here (stone pixels only)
  for(const k in M){const m=M[k];if(m&&m.userData.fx)facadeSh(m,m.userData.fx);}
  // street props that fade near the street camera (see nearFade)
  ['tree','dark','gls','sign'].forEach(k=>nearFade(M[k]));
  // street surfaces at eye level (see STR)
  [['asp','a'],['asp2','a2'],['pave','p'],['lot','l'],['path','f'],['kerb','k'],['mark','m']].forEach(q=>STR(M[q[0]],q[1]));
  // glight: fake ambient occlusion at the foot of the walls (see glAO)
  // (not applied: the facade shader already darkens wall feet from the fh height attribute, and facade UVs are offset per building, so uv.y is no longer height)
  return M;}
// ---- streets as real roads. Built once and kept between day / dusk / night rebuilds. Lane counts come from the street class (3, 3, 2, 1), the same rule the cars use — they are not mapped lanes.
// Every piece takes its height from the same 12 m samples as the asphalt, so kerbs and paint lie exactly on the street on any slope.
let RS=null,SG=null;
function roadStatics(){if(RS)return RS;const t0=performance.now(),L={kerb:{},mark:{},fill:{},ms:{},mt:{},fp:{},wall:{},bank:{},bsd:{},bsg:{},bss:{}},LP={},boxP=new T.BoxGeometry(1,1,1).toNonIndexed().attributes.position.array,HC=60,hash=new Map();
  const bk=(nm,x,y)=>{const k=Math.floor(x/900)+','+Math.floor(y/900),o=L[nm];return o[k]||(o[k]={p:[],i:[]});},
    Q=(nm,x1,y1,z1,x2,y2,z2,x3,y3,z3,x4,y4,z4,at)=>{const b=bk(nm,x1,y1),n=b.p.length/3;b.p.push(x1,y1,z1,x2,y2,z2,x3,y3,z3,x4,y4,z4);b.i.push(n,n+1,n+2,n+2,n+1,n+3);if(at){const A=b.a||(b.a=[]);for(let q=0;q<16;q++)A.push(at[q]);}},
    /* street frame per corner for the kerb, median and back-street shaders: [across, along, code, length] x4 (see ribbon) */FA=(o1,o2,a,b,c,L)=>[o1,a,c,L,o2,a,c,L,o1,b,c,L,o2,b,c,L],
    segs=p=>{const o=[];let d0=0;for(let i=0;i+1<p.length;i++){const A=p[i],B=p[i+1],dx=B[0]-A[0],dy=B[1]-A[1],l=Math.hypot(dx,dy);if(l<.01)continue;const ux=dx/l,uy=dy/l,n=Math.max(1,Math.ceil(l/12)),z=[],br=[];
        for(let k=0;k<=n;k++){const x=A[0]+dx*k/n,y=A[1]+dy*k/n,g=LV(x,y,8),b=BRH?RZ(x,y,ux,uy):g;z.push(b>g?b:g);br.push(b>g+.05);}o.push({x:A[0],y:A[1],ux,uy,l,n,z,br,d0});d0+=l;}o.L=d0;return o;},
    zAt=(s,d)=>{const f=Math.max(0,Math.min(s.n-1e-6,d/s.l*s.n)),k=Math.floor(f);return s.z[k]+(s.z[k+1]-s.z[k])*(f-k);},
    mit=(a,b)=>{const d=1+a[0]*b[0]+a[1]*b[1];return d<.35?b:[(a[0]+b[0])/d,(a[1]+b[1])/d];},
    // where a street stands above the slope beside it: a graded bank up to 3 m, a retaining wall above that
    side=(s,zo,eo)=>{const sg=eo<0?-1:1;for(let k=0;k<s.n;k+=3){const k2=Math.min(s.n,k+3);if(s.br[k]||s.br[k2]||s.br[k+1])continue;const a=s.l*k/s.n,b=s.l*k2/s.n,ax=s.x+s.ux*a-s.uy*eo,ay=s.y+s.uy*a+s.ux*eo,bx=s.x+s.ux*b-s.uy*eo,by=s.y+s.uy*b+s.ux*eo,z0=s.z[k]+zo,z1=s.z[k2]+zo,h0=z0-HT(ax,ay),h1=z1-HT(bx,by),hm=Math.max(h0,h1);if(hm<.6)continue;
        const r0=Math.max(.5,h0)*1.6*sg,r1=Math.max(.5,h1)*1.6*sg,cx=ax-s.uy*r0,cy=ay+s.ux*r0,dx=bx-s.uy*r1,dy=by+s.ux*r1;if(hm>=3||onOther(cx,cy,s.o)||onOther(dx,dy,s.o)||onOther((cx+dx)/2,(cy+dy)/2,s.o)){Q('wall',ax,ay,z0,ax,ay,z0-Math.max(0,h0)-.6,bx,by,z1,bx,by,z1-Math.max(0,h1)-.6);continue;}
        Q('bank',ax,ay,z0,cx,cy,Math.min(z0,HT(cx,cy))-.3,bx,by,z1,dx,dy,Math.min(z1,HT(dx,dy))-.3);}};
  let nz=0;const idx=(S,w,mn,tw)=>S.forEach(s=>{s.w=w;s.o=S;s.mn=mn;s.tw=tw;for(let d=0;d<=s.l;d+=30){const key=Math.floor((s.x+s.ux*d)/HC)*100003+Math.floor((s.y+s.uy*d)/HC);let a=hash.get(key);if(!a)hash.set(key,a=[]);if(a[a.length-1]!==s)a.push(s);}});
  roads.forEach(r=>{idx(r.sg=segs(r.p),r.w,0,r.tw>=0||r.pr>0);});const MS=minor.map(p=>{const S=segs(p);S.w=p.w||5.5;S.t=p.t||0;idx(S,S.w,1,false);return S;});
  const runs=(s,fn)=>{for(let k=0;k<s.n;){let k2=k+1;while(k2<s.n){let ok=true;for(let q=k+1;q<=k2;q++)if(Math.abs(s.z[q]-(s.z[k]+(s.z[k2+1]-s.z[k])*(q-k)/(k2+1-k)))>.012){ok=false;break;}if(!ok)break;k2++;}fn(k,k2);k=k2;}};let nl=0;
  // is this point on another street (its asphalt or pavement)? Banks must not spill onto a neighbouring carriageway.
  const onOther=(x,y,own)=>{const ci=Math.floor(x/HC),cj=Math.floor(y/HC);for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++){const L2=hash.get((ci+a)*100003+cj+c);if(!L2)continue;for(const s of L2){if(s.o===own)continue;const t=Math.max(0,Math.min(s.l,(x-s.x)*s.ux+(y-s.y)*s.uy));if(Math.hypot(x-s.x-s.ux*t,y-s.y-s.uy*t)<(s.mn?s.w/2+.4:s.w/2+3.7))return true;}}return false;};
  roads.forEach((r,ri)=>{const S=r.sg,w=r.w,nS=S.length,tw=r.tw>=0,lf=tw?3:r.pr?Math.min(4,Math.max(.1,r.pr/2-w/2+.3)):-1;
    S.forEach((s,i)=>{const N=[-s.uy,s.ux],m0=i?mit([-S[i-1].uy,S[i-1].ux],N):N,m1=i<nS-1?mit(N,[-S[i+1].uy,S[i+1].ux]):N;
      runs(s,(k,k2)=>{const a=s.l*k/s.n,b=s.l*k2/s.n,x0=s.x+s.ux*a,y0=s.y+s.uy*a,x1=s.x+s.ux*b,y1=s.y+s.uy*b,zs0=s.z[k]+LZ,zs1=s.z[k2]+LZ,e0=k?N:m0,e1=k2<s.n?N:m1,S4=(nm,o1,o2,dz,c)=>Q(nm,x0+e0[0]*o1,y0+e0[1]*o1,zs0+dz,x0+e0[0]*o2,y0+e0[1]*o2,zs0+dz,x1+e1[0]*o1,y1+e1[1]*o1,zs1+dz,x1+e1[0]*o2,y1+e1[1]*o2,zs1+dz,c===undefined?null:FA(o1,o2,s.d0+a,s.d0+b,c,S.L));
        if(r.c<3){S4('kerb',-w/2,-w/2-.45,-.1,w/2);if(lf<0)S4('kerb',w/2,w/2+.45,-.1,w/2);}
        // two-way street: asphalt carried across the middle to meet the other direction, and one solid centre line for the pair
        if(lf>0){S4('fill',w/2-.2,w/2+lf,.06,-2);if(tw&&r.c<3&&r.tw>ri)S4('mark',w/2-.24,w/2-.06,.1);}});
      side(s,LZ-.2,-(w+7)/2);if(lf<0)side(s,LZ-.2,(w+7)/2);
      // street lamps on the kerb side, about every 45 m (generated positions)
      if(r.c<3)for(let d=((17+ri*7-s.d0)%45+45)%45;d<s.l;d+=45){const o=-(w/2+1.3),x=s.x+s.ux*d-s.uy*o,y=s.y+s.uy*d+s.ux*o,k=Math.floor(x/900)+','+Math.floor(y/900);(LP[k]||(LP[k]=[])).push(x,y,zAt(s,d)+LZ-.2,Math.atan2(s.uy,s.ux));nl++;}
      // dashed lane lines between the lanes the cars use
      if(r.c<3&&S.L>=30){const offs=r.c<2?[-1.55,1.55]:[0];for(let d=((4-s.d0)%12+12)%12;d+3<=s.l;d+=12){const D0=s.d0+d;if(D0<9||D0+3>S.L-9)continue;const za=zAt(s,d)+LZ+.1,zb=zAt(s,d+3)+LZ+.1,xa=s.x+s.ux*d,ya=s.y+s.uy*d,xb=xa+s.ux*3,yb=ya+s.uy*3,hx=-s.uy*.1,hy=s.ux*.1;
          for(const o of offs){const cx=-s.uy*o,cy=s.ux*o;Q('mark',xa+cx-hx,ya+cy-hy,za,xa+cx+hx,ya+cy+hy,za,xb+cx-hx,yb+cy-hy,zb,xb+cx+hx,yb+cy+hy,zb);}}}});});
  // zebra crossings on every arm of a junction where three or more street ends meet
  {const E=[];roads.forEach(r=>{const S=r.sg;if(!S.length)return;const a=S[0],b=S[S.length-1];E.push({x:a.x,y:a.y,r,end:0},{x:b.x+b.ux*b.l,y:b.y+b.uy*b.l,r,end:1});});
    const CS=20,cell={},par=E.map((_,i)=>i),find=i=>{while(par[i]!==i)i=par[i]=par[par[i]];return i;};E.forEach((e,i)=>{const k=Math.floor(e.x/CS)+','+Math.floor(e.y/CS);(cell[k]||(cell[k]=[])).push(i);});
    E.forEach((e,i)=>{const gx=Math.floor(e.x/CS),gy=Math.floor(e.y/CS);for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++)(cell[(gx+a)+','+(gy+c)]||[]).forEach(o=>{if(o>i&&Math.hypot(E[o].x-e.x,E[o].y-e.y)<CS)par[find(o)]=find(i);});});
    const grp={};E.forEach((e,i)=>{const f=find(i);(grp[f]||(grp[f]=[])).push(e);});
    for(const f in grp){const g=grp[f];if(g.length<3)continue;g.forEach(e=>{const r=e.r,S=r.sg,w=r.w;if(r.c>2||S.L<40)return;const s=e.end?S[S.length-1]:S[0];if(s.l<7||s.br[e.end?s.n:0])return;const dA=e.end?s.l-5:2,dB=dA+3,za=zAt(s,dA)+LZ+.1,zb=zAt(s,dB)+LZ+.1,xa=s.x+s.ux*dA,ya=s.y+s.uy*dA,xb=s.x+s.ux*dB,yb=s.y+s.uy*dB;nz++;r.zb=(r.zb||0)|(1<<e.end);/* crowds: which street ends have a zebra (bit 0 start, bit 1 end) */
        for(let o=-w/2+.5;o+.6<=w/2-.4;o+=1.2){const o2=o+.6;Q('mark',xa-s.uy*o,ya+s.ux*o,za,xa-s.uy*o2,ya+s.ux*o2,za,xb-s.uy*o,yb+s.ux*o,zb,xb-s.uy*o2,yb+s.ux*o2,zb);}});}}
  // back streets: retaining walls only
  MS.forEach(S=>{const nm=S.t===2?'mt':'ms',w=S.w,nS=S.length;S.forEach((s,i)=>{const N=[-s.uy,s.ux],m0=i?mit([-S[i-1].uy,S[i-1].ux],N):N,m1=i<nS-1?mit(N,[-S[i+1].uy,S[i+1].ux]):N;
      runs(s,(k,k2)=>{const a=s.l*k/s.n,b=s.l*k2/s.n,x0=s.x+s.ux*a,y0=s.y+s.uy*a,x1=s.x+s.ux*b,y1=s.y+s.uy*b,z0=s.z[k]+LZ+.05,z1=s.z[k2]+LZ+.05,e0=k?N:m0,e1=k2<s.n?N:m1,h=w/2;Q(nm,x0-e0[0]*h,y0-e0[1]*h,z0,x0+e0[0]*h,y0+e0[1]*h,z0,x1-e1[0]*h,y1-e1[1]*h,z1,x1+e1[0]*h,y1+e1[1]*h,z1,FA(-h,h,s.d0+a,s.d0+b,300+h,S.L));});
      if(S.t!==1){side(s,LZ+.05,w/2);side(s,LZ+.05,-w/2);}});});
  // footpaths, steps and pedestrian streets lie on the ground itself
  FPATH.forEach(p=>{const h=p.w/2;for(let i=0;i+1<p.length;i++){const A=p[i],B=p[i+1],dx=B[0]-A[0],dy=B[1]-A[1],l=Math.hypot(dx,dy);if(l<.05)continue;const nx=-dy/l*h,ny=dx/l*h,n=Math.max(1,Math.ceil(l/18)),V=(x,y)=>HT(x,y)+LZ-.04;
      for(let k=0;k<n;k++){const ax=A[0]+dx*k/n,ay=A[1]+dy*k/n,bx=A[0]+dx*(k+1)/n,by=A[1]+dy*(k+1)/n;Q('fp',ax-nx,ay-ny,V(ax-nx,ay-ny),ax+nx,ay+ny,V(ax+nx,ay+ny),bx-nx,by-ny,V(bx-nx,by-ny),bx+nx,by+ny,V(bx+nx,by+ny));}}});
  // bus shelters at the mapped stops, moved to the kerb of the nearest street and turned to face it
  const near=(x,y)=>{let best=null,bd=40,bt=0,side=1;const ci=Math.floor(x/HC),cj=Math.floor(y/HC);for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++)(hash.get((ci+a)*100003+cj+c)||[]).forEach(s=>{if(s.mn)return;const t=Math.max(0,Math.min(s.l,(x-s.x)*s.ux+(y-s.y)*s.uy)),sd=(-(x-s.x)*s.uy+(y-s.y)*s.ux)>=0?1:-1,d=Math.hypot(x-s.x-s.ux*t,y-s.y-s.uy*t)+(s.tw&&sd>0?9:0);if(d<bd){bd=d;best=s;bt=t;side=s.tw?-1:sd;}});return best&&{s:best,t:bt,side};},
    box=(nm,cx,cy,cz,h,lx,ly,lz,sx,sy,sz)=>{const c=Math.cos(h),sn=Math.sin(h),b=bk(nm,cx,cy);for(let i=0;i<boxP.length;i+=3){const px=lx+boxP[i]*sx,py=ly+boxP[i+1]*sy;b.i.push(b.p.length/3);b.p.push(cx+px*c-py*sn,cy+px*sn+py*c,cz+lz+boxP[i+2]*sz);}};
  let nb=0,nbs=0,nsh=0;green().b.forEach((q,qi)=>{let x=q[0],y=q[1],h=0,z=HT(x,y)+LZ;const n=near(x,y);if(n){const s=n.s,o=n.side*(s.w/2+2.1);x=s.x+s.ux*n.t-s.uy*o;y=s.y+s.uy*n.t+s.ux*o;h=n.side>0?Math.atan2(-s.uy,-s.ux):Math.atan2(s.uy,s.ux);z=zAt(s,n.t)+LZ-.2;nbs++;}nb++;
    // a shelter only where the map says the stop has one; untagged stops get one often enough to match the city's figure (408 shelters at about 1,200 stops); every stop keeps its sign
    const sv=GN.bs?GN.bs[qi]:1,sh=sv===1||(sv===2&&((qi*2654435761>>>0)%1000)<(GN.bsp===undefined?1:GN.bsp)*1000);(roadStatics.bst||(roadStatics.bst=[])).push([x,y,h,sh?1:0]);/* crowds: stop positions for people waiting */if(typeof PKIT!=='undefined')return;/* bprops: the shelter and stop-sign models come from world3_props.js */if(!sh){box('bsd',x,y,z,h,0,.3,1.25,.07,.07,2.5);box('bss',x,y,z,h,0,.3,2.75,.55,.07,.55);return;}nsh++;
    box('bsd',x,y,z,h,0,-.1,2.5,3.6,1.6,.12);box('bsd',x,y,z,h,0,-.5,.5,2.2,.4,.08);box('bsd',x,y,z,h,2.4,.3,1.25,.07,.07,2.5);
    box('bsg',x,y,z,h,0,-.8,1.35,3.3,.05,2.1);box('bss',x,y,z,h,2.4,.3,2.75,.55,.07,.55);});
  RS={};let tri=0;const cnt={};let mb=0;for(const nm in L){RS[nm]=Object.values(L[nm]).map(a=>({p:new Float32Array(a.p),i:new Uint32Array(a.i),a:a.a&&a.a.length*3===a.p.length*4?new Float32Array(a.a):null}));cnt[nm]=RS[nm].reduce((a,v)=>a+v.i.length/3,0);tri+=cnt[nm];mb+=RS[nm].reduce((a,v)=>a+v.p.byteLength*(nm==='mark'||nm==='bss'?1:2)+v.i.byteLength,0);}
  RS.lamp=Object.keys(LP).map(k=>new Float32Array(LP[k]));RS.stat={shelters:nsh,lamps:nl,ms:Math.round(performance.now()-t0),tri,mb:Math.round(mb/1048576),cnt,zebra:nz,stops:nb,snapped:nbs};return RS;}

// ---- trees (gtrees track) ---- the mapped OSM trees are drawn in two layers:
// far = one instanced mesh per 900 m block (trunk and a lumpy crown merged in one geometry; the leafy look comes from a shader, no texture),
// near = one instanced mesh of leaf-card trees for the few hundred trees closest to the camera, re-picked as the camera moves; a dithered band hides the switch.
// Three looks, picked per tree by a hash (parks get more conifers): plane/sycamore (broad crown, mottled light bark), acacia/locust (smaller, airy, yellow-green), conifer (dark cone).
// Seasons follow the real month (window.YV_MONTH = 0-11 overrides it, for tests): bare crowns Dec-Mar, fresh green in April, autumn colours Oct-Nov. Wind sway in the vertex shader; snow whitens the tops of crowns.
// The look (sizes, colours, month table, species shares) is ours, tuned by eye; the tree positions are OSM data.
const TRW={value:new T.Vector4()},TRN={value:new T.Vector4()};// TRW: x time s, y snow 0/1, z hide trunks (far map), TRN: near layer centre x,y, radius, band (m)
function trSeason(){const o=window.YV_MONTH,mo=o!=null&&o>=0&&o<12?Math.floor(o):8 /* game month: September by default (owner's 'warm sunny Yerevan' look, 7 Dec); window.YV_MONTH=0..11 overrides */;
  // L leaf amount 0-1, A share of autumn colour, fr fresh spring green, gd grass dryness, gt grass tint (all by month, judgment from Yerevan's climate: leaves fall in Nov, bud in April, grass burns yellow in Jul-Sep)
  return {mo,L:[.1,.1,.2,.72,1,1,1,1,1,.92,.62,.15][mo],A:[1,1,1,0,0,0,0,.05,.15,.55,.95,1][mo],fr:mo===3||mo===4?1:0,gd:[.55,.55,.35,0,0,.15,.5,.7,.6,.4,.5,.55][mo],
    gt:[[.86,.84,.7],[.86,.84,.7],[.92,.93,.78],[.98,1.06,.9],[1,1.04,.92],[1,1,.94],[1.02,.98,.86],[1.04,.97,.8],[1.02,.97,.82],[.98,.95,.82],[.92,.88,.74],[.88,.85,.71]][mo]};}
// one 512 px atlas, drawn once in code: plane leaves | acacia leaflets / conifer needles | bare twigs with a few dry leaves (grey leaves, tinted per tree; twigs keep their colour)
let TRA=null;function trAtlas(){if(TRA)return TRA;const c=document.createElement('canvas');c.width=c.height=512;const g=c.getContext('2d');let sd=11;const r=()=>{sd=(sd*16807)%2147483647;return sd/2147483647;};
  const gr=v=>{const k=Math.max(0,Math.min(255,Math.round(v*255)));return 'rgb('+k+','+k+','+k+')';},Q=(ox,oy,f)=>{g.save();g.translate(ox,oy);g.beginPath();g.rect(5,5,246,246);g.clip();f();g.restore();},
    pt=(R)=>{let x,y;do{x=r()*2-1;y=r()*2-1;}while(x*x+y*y>1);return [128+x*R,128+y*R];},
    twig=(x,y,a,l,w,d,col)=>{const x2=x+Math.cos(a)*l,y2=y+Math.sin(a)*l;g.strokeStyle=col;g.lineWidth=w;g.lineCap='round';g.beginPath();g.moveTo(x,y);g.lineTo(x2,y2);g.stroke();if(d>0){twig(x2,y2,a-.25-r()*.5,l*.74,w*.66,d-1,col);twig(x2,y2,a+.25+r()*.5,l*.74,w*.66,d-1,col);if(r()<.35)twig(x2,y2,a+(r()-.5)*.3,l*.6,w*.6,d-1,col);}},
    leaf5=(x,y,s,a,col)=>{g.save();g.translate(x,y);g.rotate(a);g.fillStyle=col;g.beginPath();for(let i=0;i<5;i++){const t=i/5*6.2832-1.5708,t2=t+.6283,R=s*(i===0?1:i===1||i===4?.92:.62);g.lineTo(Math.cos(t)*R,Math.sin(t)*R);g.lineTo(Math.cos(t2)*s*.42,Math.sin(t2)*s*.42);}g.closePath();g.fill();g.restore();};
  // plane / sycamore: a few twigs, then ~110 broad five-lobed leaves, lighter towards the top
  Q(0,0,()=>{twig(128,250,-1.57,60,7,3,gr(.32));for(let i=0;i<110;i++){const p=pt(108),v=.5+.42*r()+.12*(1-p[1]/256);leaf5(p[0],p[1],13+r()*11,r()*6.28,gr(v));}});
  // acacia / locust: pinnate stems with pairs of small oval leaflets
  Q(256,0,()=>{for(let s=0;s<26;s++){const p=pt(80),a=r()*6.28,l=40+r()*40,v=.55+.45*r();g.strokeStyle=gr(.4);g.lineWidth=1.5;g.beginPath();g.moveTo(p[0],p[1]);g.lineTo(p[0]+Math.cos(a)*l,p[1]+Math.sin(a)*l);g.stroke();
      for(let d=4;d<l;d+=6.5)for(const sg of [-1,1]){const x=p[0]+Math.cos(a)*d+Math.cos(a+sg*1.2)*5,y=p[1]+Math.sin(a)*d+Math.sin(a+sg*1.2)*5;g.fillStyle=gr(v*(.85+.3*r()));g.beginPath();g.ellipse(x,y,5.5,2.8,a+sg*1.2,0,6.28);g.fill();}}});
  // conifer: dense branchlets of short needles
  Q(0,256,()=>{for(let s=0;s<34;s++){const p=pt(92),a=r()*6.28,l=34+r()*34,v=.45+.45*r();g.strokeStyle=gr(v*.7);g.lineWidth=2.4;g.beginPath();g.moveTo(p[0],p[1]);g.lineTo(p[0]+Math.cos(a)*l,p[1]+Math.sin(a)*l);g.stroke();g.lineWidth=2;
      for(let d=0;d<l;d+=3.2)for(const sg of [-1,1]){const x=p[0]+Math.cos(a)*d,y=p[1]+Math.sin(a)*d,b=a+sg*(.7+r()*.3),n=7+r()*5;g.strokeStyle=gr(v*(.8+.4*r()));g.beginPath();g.moveTo(x,y);g.lineTo(x+Math.cos(b)*n,y+Math.sin(b)*n);g.stroke();}}});
  // bare crown: branching twigs (own grey-brown colour) with a few dry leaves left
  Q(256,256,()=>{for(let k=0;k<3;k++)twig(100+k*28,252,-1.57+(k-1)*.35,58,6,5,'rgb(150,136,122)');for(let i=0;i<22;i++){const p=pt(100);leaf5(p[0],p[1],7+r()*5,r()*6.28,'rgb('+(150+r()*40|0)+','+(95+r()*30|0)+','+(45+r()*20|0)+')');}});
  const t=new T.CanvasTexture(c);t.anisotropy=4;TRA=t;return t;}
// base geometries in "unit" space (trunk: radius 1, z 0..1; crown: unit sphere); the vertex shader stretches them to each tree's species shape
const TRG={};function trGeo(near,lq){const k=(near?'n':'f')+(lq?'l':'');if(TRG[k])return TRG[k];const P=[],N=[],U=[],C=[],A=[],D=[];let sd=near?5:3;const r=()=>{sd=(sd*16807)%2147483647;return sd/2147483647;};
  const V=(p,n,u,c,a,cd)=>{P.push(p[0],p[1],p[2]);N.push(n[0],n[1],n[2]);U.push(u[0],u[1]);C.push(c,c,c);A.push(a);D.push(cd);},nz=v=>{const l=Math.hypot(v[0],v[1],v[2])||1;return [v[0]/l,v[1]/l,v[2]/l];},cr=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const ns=near?6:lq?4:5;for(let i=0;i<ns;i++){const a0=i/ns*6.2832,a1=(i+1)/ns*6.2832,c0=[Math.cos(a0),Math.sin(a0)],c1=[Math.cos(a1),Math.sin(a1)];[[c0,0],[c1,0],[c1,1],[c0,0],[c1,1],[c0,1]].forEach(e=>V([e[0][0],e[0][1],e[1]],[e[0][0],e[0][1],0],[0,0],.72+.28*e[1],0,0));}
  // crown blobs with per-vertex ambient occlusion (darker underneath)
  const blob=(s,o,ao,cd)=>{const g=new T.IcosahedronGeometry(1,0),a=g.attributes.position.array;for(let i=0;i<a.length;i+=3){const x=a[i],y=a[i+1],z=a[i+2];V([o[0]+x*s,o[1]+y*s,o[2]+z*s],[x,y,z],[.5,.5],ao+(1-ao)*(.5+.5*z),1,cd);}g.dispose();};
  if(!near){blob(1,[0,0,0],.55,0);if(!lq)blob(.62,[.42,-.2,.36],.62,0);}
  else{blob(.7,[0,0,0],.42,-1);const nc=lq?26:42;
    // leaf cards: quads scattered through the crown, facing roughly outwards; normals bent outwards so the crown lights like a soft ball
    for(let i=0;i<nc;i++){const dz=r()*2-1,ph=r()*6.2832,rr=Math.sqrt(1-dz*dz),d=nz([rr*Math.cos(ph),rr*Math.sin(ph),Math.max(dz,-.55)]),rad=.42+.52*Math.sqrt(r()),c=d.map(v=>v*rad),n=nz([d[0]+(r()-.5)*.9,d[1]+(r()-.5)*.9,d[2]+(r()-.5)*.9]);
      let t=cr([0,0,1],n);if(Math.hypot(t[0],t[1],t[2])<.1)t=[1,0,0];t=nz(t);let b=cr(n,t);const an=(r()-.5)*1.2,ca=Math.cos(an),sa=Math.sin(an),t2=t.map((v,j)=>v*ca+b[j]*sa);b=b.map((v,j)=>v*ca-t[j]*sa);t=t2;
      const s=.5+r()*.22,ao=Math.min(1.05,.5+.3*rad+.25*(.5+.5*d[2])),cd=r(),Q=[[-1,-1],[1,-1],[1,1],[-1,-1],[1,1],[-1,1]];
      Q.forEach(q=>{const p=[0,1,2].map(j=>c[j]+t[j]*s*q[0]+b[j]*s*q[1]),pn=nz(p);V(p,nz([pn[0]*.75+n[0]*.25,pn[1]*.75+n[1]*.25,pn[2]*.75+n[2]*.25]),[.03+.47*(q[0]+1),.03+.47*(q[1]+1)],ao,1,cd);});}}
  const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(P,3));g.setAttribute('normal',new T.Float32BufferAttribute(N,3));g.setAttribute('uv',new T.Float32BufferAttribute(U,2));g.setAttribute('color',new T.Float32BufferAttribute(C,3));g.setAttribute('aPt',new T.Float32BufferAttribute(A,1));g.setAttribute('aCd',new T.Float32BufferAttribute(D,1));g.userData.keep=1;TRG[k]=g;return g;}
// shader parts shared by the colour and the shadow (depth) materials. aTr per tree = species (0 plane, 1 acacia, 2 conifer), seed, leaf amount, height factor
const TRV='attribute vec4 aTr;attribute float aPt;attribute float aCd;uniform vec4 trW;uniform vec4 trN;varying float vPt;varying float vFd;varying vec3 vOp;varying vec3 vWn;varying vec4 vTr;\n'
  +'void trM(inout vec3 p,inout vec3 n){vTr=aTr;vPt=aPt;float sp=aTr.x;vec2 ip=instanceMatrix[3].xy;float w=trN.z>0.?clamp((trN.z-distance(ip,trN.xy))/trN.w,0.,1.):0.;vFd=w;vOp=p;vWn=vec3(0.,0.,1.);\n'
  +'#ifdef TRNEAR\nif(w<=0.){p=vec3(0.,0.,-900.);return;}\n#else\nif(w>=1.){p=vec3(0.,0.,-900.);return;}\n#endif\n'
  +'float zc=7.,rh=3.4,rv=2.8,tk=.32;if(sp>1.5){zc=5.;rh=2.4;rv=4.4;tk=.24;}else if(sp>.5){zc=5.4;rh=3.;rv=2.;tk=.22;}zc*=aTr.w;rv*=aTr.w;bool bare=sp<1.5&&aTr.z<.4;\n'
  +'if(aPt<.5){float z=p.z;p.xy*=tk*(1.-.4*z);p.z=z*zc;n=normalize(vec3(n.xy,.1));\n#ifndef TRNEAR\nif(trW.z>.5)p=vec3(0.,0.,-900.);\n#endif\n}else{\n'
  +'#ifdef TRNEAR\nif(aCd<0.?bare:(bare?aCd>.75:aCd>aTr.z*1.15)){p=vec3(0.,0.,-900.);return;}\n#endif\n'
  +'vec3 q=p;if(sp>1.5){float t=clamp(q.z*.5+.5,0.,1.);q.xy*=mix(1.12,.1,t);n=normalize(n*vec3(1.,1.,.6)+vec3(0.,0.,.2));}else{q*=1.+(sp>.5?.18:.07)*sin(q.x*3.1+aTr.y*40.)*sin(q.y*2.9+q.z*2.+aTr.y*23.);n=normalize(n*vec3(rv,rv,rh));}\n'
  +'p=vec3(q.xy*rh,q.z*rv+zc);float h=clamp(p.z/(zc+rv),0.,1.),ph=aTr.y*6.283+ip.x*.031+ip.y*.027,t=trW.x,s=sin(t*1.1+ph)*.65+sin(t*2.3+ph*1.7)*.35;p.xy+=vec2(.8,.55)*s*.22*h*h;\n'
  +'#ifdef TRNEAR\np+=n*sin(t*6.5+dot(position,vec3(13.1,17.3,19.7))+ph)*.05;\n#endif\n}\nvOp=p;vWn=normalize(mat3(instanceMatrix)*n);\n'
  +'#ifdef TRNEAR\n'+UVM+'=uv*.5+(bare?vec2(.5,0.):sp>1.5?vec2(0.):sp>.5?vec2(.5,.5):vec2(0.,.5));\n#endif\n}\n';
const TRF0='float th3(vec3 p){p=fract(p*.3183099+.1);p*=17.;return fract(p.x*p.y*p.z*(p.x+p.y+p.z));}\n'
  +'float tn3(vec3 x){vec3 i=floor(x),f=fract(x);f=f*f*(3.-2.*f);return mix(mix(mix(th3(i),th3(i+vec3(1.,0.,0.)),f.x),mix(th3(i+vec3(0.,1.,0.)),th3(i+vec3(1.,1.,0.)),f.x),f.y),mix(mix(th3(i+vec3(0.,0.,1.)),th3(i+vec3(1.,0.,1.)),f.x),mix(th3(i+vec3(0.,1.,1.)),th3(i+vec3(1.,1.,1.)),f.x),f.y),f.z);}\n';
const TRF='uniform vec4 trW;varying float vPt;varying float vFd;varying vec3 vOp;varying vec3 vWn;varying vec4 vTr;\n'+TRF0;
// leaves: near = alpha-tested card (alpha kept up in small mip levels so far cards do not melt away); far = procedural leaf clumps, holes when bare; trunk = bark colour (plane: mottled cream/olive)
const TRMAP='{float dh=fract(52.9829189*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715))));\n#ifdef TRNEAR\nif(dh>=vFd)discard;\n#else\nif(dh<vFd)discard;\n#endif\nbool bare=vTr.x<1.5&&vTr.z<.4;if(vPt>.5){\n'
  +'#ifdef TRNEAR\nvec4 tc=texture2D(map,'+UVM+');vec2 ts='+UVM+'*512.;float md=max(dot(dFdx(ts),dFdx(ts)),dot(dFdy(ts),dFdy(ts)));if(tc.a*(1.+max(0.,.5*log2(md))*.35)<.5)discard;diffuseColor.rgb*=tc.rgb;\n'
  +'#else\nfloat c=tn3(vOp*1.3+vTr.y*37.),c2=tn3(vOp*3.7);if(bare){if(c*.45+c2*.55<.5)discard;diffuseColor.rgb*=vec3(.62,.55,.47);}diffuseColor.rgb*=.62+.5*c*c2+.22*c2;\n#endif\n'
  +'}else diffuseColor.rgb=vTr.x<.5?mix(vec3(.22,.21,.17),vec3(.46,.44,.36),smoothstep(.42,.58,tn3(vOp*vec3(1.6,1.6,.9)+vTr.y*5.))):vec3(.25,.21,.17)*(.75+.5*tn3(vOp*vec3(2.2,2.2,.9)+vTr.y*11.));}\n';
function trPatch(sh,std){sh.uniforms.trW=TRW;sh.uniforms.trN=TRN;let v=sh.vertexShader.replace('void main() {',TRV+'void main() {'),f=sh.fragmentShader.replace('#include <common>','#include <common>\n'+TRF).replace('#include <map_fragment>',TRMAP);
  if(std){v=v.replace('#include <beginnormal_vertex>','vec3 objectNormal=normal;vec3 trP=position;trM(trP,objectNormal);').replace('#include <begin_vertex>','vec3 transformed=trP;')
      .replace('#include <color_vertex>','#if defined(USE_COLOR)||defined(USE_INSTANCING_COLOR)\nvColor=vec3(1.);\n#endif\n#ifdef USE_COLOR\nvColor*=color;\n#endif\n#ifdef USE_INSTANCING_COLOR\nvColor*=mix(vec3(1.),instanceColor,aPt);\n#endif\n');
    // cards are lit by their bent normals from both sides; far crowns get a bumpy leaf-clump normal (only within 400 m: beyond, a crown is a few pixels); snow sits on the upper side of crowns
    f=f.replace('#include <normal_fragment_begin>','#include <normal_fragment_begin>\n#ifdef DOUBLE_SIDED\nnormal=normalize(vNormal);\n#endif\n#ifdef TRLEAF\nif(vPt>.5&&dot(vViewPosition,vViewPosition)<160000.){vec3 gq=vOp*2.1;normal=normalize(normal+(viewMatrix*vec4(tn3(gq)-.5,tn3(gq+5.2)-.5,tn3(gq+9.4)-.5,0.)).xyz*1.2);}\n#endif\n')
      .replace('#include <color_fragment>','#include <color_fragment>\nif(vPt>.5)diffuseColor.rgb=mix(diffuseColor.rgb,vec3(.92,.94,.98),trW.y*smoothstep(.3,.8,vWn.z)*.85);');}
  else v=v.replace('#include <begin_vertex>','vec3 transformed=position;{vec3 tn=normal;trM(transformed,tn);}');sh.vertexShader=v;sh.fragmentShader=f;}
function trMat(near,lq,ds){const m=new T.MeshStandardMaterial({roughness:.95,vertexColors:true,map:trAtlas(),side:near||ds?T.DoubleSide:T.FrontSide});m.defines=near?{TRNEAR:''}:lq?{}:{TRLEAF:''};m.extensions={derivatives:true};
  m.onBeforeCompile=sh=>trPatch(sh,true);m.customProgramCacheKey=()=>'tr'+(near?'n':'f')+(lq?'l':'')+(ds?'d':'');return nearFade(m);}
function trDepth(near){const m=new T.MeshDepthMaterial({depthPacking:T.RGBADepthPacking,map:trAtlas()});if(near)m.defines={TRNEAR:''};m.extensions={derivatives:true};m.onBeforeCompile=sh=>trPatch(sh,false);m.customProgramCacheKey=()=>'trd'+(near?'n':'f');return m;}
// per-tree data, worked out once: species (park polygons tested on a 250 m grid), seeds, size
// keep trees off the carriageway (owner bug report: trees standing in driving lanes): every street centre line (roads, junction joins, the Republic Square ring) goes into a 16 m grid of segments;
// a tree closer than half the street width + 0.8 m is pushed out sideways to half width + 1.2 m if that is at most 3 m away and clear of other streets, otherwise dropped. Pavements, wide medians and parks keep their trees.
function trRoadGrid(lines){const G=new Map(),CS=16,S=[];lines.forEach(L=>{const p=L.p,hw=L.w/2+.8;for(let i=0;i+1<p.length;i++){const a=p[i],b=p[i+1],si=S.length;S.push([a[0],a[1],b[0],b[1],L.w/2]);
    for(let x=Math.floor((Math.min(a[0],b[0])-hw)/CS);x<=Math.floor((Math.max(a[0],b[0])+hw)/CS);x++)for(let y=Math.floor((Math.min(a[1],b[1])-hw)/CS);y<=Math.floor((Math.max(a[1],b[1])+hw)/CS);y++){const k=x*100003+y;let c=G.get(k);if(!c)G.set(k,c=[]);c.push(si);}}});
  // worst(x,y) = [how far inside the no-tree band (m, >0 = on the road), push direction x, y]
  const worst=(x,y)=>{const c=G.get(Math.floor(x/CS)*100003+Math.floor(y/CS));let w=-1e9,nx=0,ny=0;if(c)for(const si of c){const q=S[si],dx=q[2]-q[0],dy=q[3]-q[1],l2=dx*dx+dy*dy||1e-6,t=Math.max(0,Math.min(1,((x-q[0])*dx+(y-q[1])*dy)/l2)),px=x-q[0]-dx*t,py=y-q[1]-dy*t,d=Math.hypot(px,py),v=q[4]+.8-d;if(v>w){w=v;nx=d>1e-3?px/d:-dy/Math.sqrt(l2);ny=d>1e-3?py/d:dx/Math.sqrt(l2);}}return [w,nx,ny];};
  return {worst,on:(x,y)=>worst(x,y)[0]>0};}
let TRD=null;function trData(GR,lines){if(TRD)return TRD;const RG=trRoadGrid(lines),P0=GR.t,P=[];let nRm=0,nMv=0;
  for(const q of P0){const w=RG.worst(q[0],q[1]);if(w[0]<=0){P.push(q);continue;}const sh=w[0]+.4;if(sh<=3){const x=q[0]+w[1]*sh,y=q[1]+w[2]*sh;if(!RG.on(x,y)){P.push([x,y]);nMv++;continue;}}nRm++;}
  const n=P.length,x=new Float32Array(n),y=new Float32Array(n),ro=new Float32Array(n),sc=new Float32Array(n),sp=new Uint8Array(n),sd=new Float32Array(n),s2=new Float32Array(n),hv=new Float32Array(n);
  const hs=(a,b,c)=>{let h=((a*73856093)^(b*19349663)^(c*83492791))>>>0;h=Math.imul(h^(h>>>15),2246822519)>>>0;h=Math.imul(h^(h>>>13),3266489917)>>>0;return ((h^(h>>>16))>>>0)/4294967296;};
  const G={},BB=[],pip=(px,py,Q)=>{let c=false;for(let i=0,j=Q.length-1;i<Q.length;j=i++){const a=Q[i],b=Q[j];if((a[1]>py)!==(b[1]>py)&&px<(b[0]-a[0])*(py-a[1])/(b[1]-a[1])+a[0])c=!c;}return c;};
  GR.g.forEach((Q,qi)=>{let x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;for(const q of Q){x0=Math.min(x0,q[0]);y0=Math.min(y0,q[1]);x1=Math.max(x1,q[0]);y1=Math.max(y1,q[1]);}BB[qi]=[x0,y0,x1,y1];for(let i=Math.floor(x0/250);i<=Math.floor(x1/250);i++)for(let j=Math.floor(y0/250);j<=Math.floor(y1/250);j++)(G[i+','+j]||(G[i+','+j]=[])).push(qi);});
  for(let i=0;i<n;i++){const X=P[i][0],Y=P[i][1],xi=Math.round(X),yi=Math.round(Y),L=G[Math.floor(X/250)+','+Math.floor(Y/250)];x[i]=X;y[i]=Y;let pk=false;if(L)for(const qi of L){const b=BB[qi];if(X>=b[0]&&X<=b[2]&&Y>=b[1]&&Y<=b[3]&&pip(X,Y,GR.g[qi])){pk=true;break;}}
    // neighbours share a species two times in three (rows along a street, groves in a park)
    const u=hs(xi,yi,1)<.66?hs(Math.floor(X/45),Math.floor(Y/45),7):hs(xi,yi,2);sp[i]=pk?(u<.38?0:u<.68?1:2):(u<.56?0:u<.97?1:2);
    sd[i]=hs(xi,yi,3);s2[i]=hs(xi,yi,4);ro[i]=hs(xi,yi,5)*6.2832;const q=hs(xi,yi,6);sc[i]=sp[i]===0?.95+q*.45:sp[i]===1?.85+q*.35:.8+q*.5;hv[i]=.88+hs(xi,yi,8)*.26;}
  TRD={n,x,y,ro,sc,sp,sd,s2,hv,rg:RG,nRm,nMv,n0:P0.length};console.log('trees: '+P0.length+' mapped, '+nMv+' moved off the carriageway, '+nRm+' dropped');return TRD;}
// courtyard trees made with the tiles (generated, merged per tile, material M.tree) and park grass: season colour and a procedural texture, no extra geometry
function trTile(m,se){const pb=m.onBeforeCompile,pk=m.customProgramCacheKey,bare=se.L<.4,au=se.A.toFixed(2);if(bare)m.side=T.DoubleSide;m.color.setHSL(se.fr?.24:.27,.4,se.fr?.44:.37);
  m.onBeforeCompile=(sh,r)=>{if(pb&&pb!==T.Material.prototype.onBeforeCompile)pb(sh,r);sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vTw;').replace('#include <begin_vertex>','#include <begin_vertex>\nvTw=(modelMatrix*vec4(transformed,1.)).xyz;');
    sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vTw;'+TRF0).replace('#include <color_fragment>','#include <color_fragment>\n{float c=tn3(vTw*1.2),c2=tn3(vTw*3.1),id=th3(floor(vTw/7.));'
      +(bare?'if(c*.45+c2*.55<.5)discard;diffuseColor.rgb=vec3(.36,.31,.26);':'diffuseColor.rgb=mix(diffuseColor.rgb,mix(vec3(.6,.38,.14),vec3(.78,.62,.2),id),clamp('+au+'+(id-.5)*.7,0.,1.));')+'diffuseColor.rgb*=.62+.5*c*c2+.22*c2;}');};
  m.customProgramCacheKey=()=>(pk?pk.call(m):'')+'trT'+(bare?'b':au);}
function trGrass(m,se,lq){const pb=m.onBeforeCompile,pk=m.customProgramCacheKey,v3=a=>'vec3('+a.map(x=>x.toFixed(3)).join(',')+')';
  m.onBeforeCompile=(sh,r)=>{if(pb&&pb!==T.Material.prototype.onBeforeCompile)pb(sh,r);sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vGw;').replace('#include <begin_vertex>','#include <begin_vertex>\nvGw=(modelMatrix*vec4(transformed,1.)).xyz;');
    // dry yellow patches (more in summer and winter), darker lush clumps, fine blade grain that fades out with distance, season tint
    sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vGw;'+TRF0).replace('#include <color_fragment>','#include <color_fragment>\n{vec3 q=vec3(vGw.xy,0.);float n1=tn3(q*.06),n2=tn3(q*.31+7.);'
      +'diffuseColor.rgb*=mix(vec3(1.),vec3(1.16,1.02,.6),smoothstep(.5,.8,n1*.65+n2*.35)*'+se.gd.toFixed(2)+')*(.84+.3*n2)*'+v3(se.gt)+';'
      +(lq?'':'float fw=fwidth(vGw.x)+fwidth(vGw.y);diffuseColor.rgb*=1.+(tn3(q*3.3)-.5)*.3*(1.-smoothstep(.04,.3,fw))+(tn3(vec3(vGw.xy*vec2(9.,13.),0.))-.5)*.22*(1.-smoothstep(.02,.12,fw));')+'}');};
  m.customProgramCacheKey=()=>(pk?pk.call(m):'')+'trG'+se.mo+(lq?'l':'');}
// ==== glight (7 Dec 2026): warm sunny Yerevan light, cheap on the GPU. Shared shader pieces every built-in material picks up — no extra pass, no extra draw call on Low.
// GLS: values the Low sky, Ararat and the haze share; DN.apply fills them every light change. sd sun (or moon) direction, sc its colour (brightest channel 1), sk how strong it is (0-1), top/hor sky colours, n night.
// GLT: daytime light levels (sun, sky light, exposure) the DN block uses; kept here so they can be tuned in one place
const GLT={sun:1.5,hemi:.26,ex:.95,env:.5};
const GLS={sd:{value:new T.Vector3(0,0,1)},sc:{value:new T.Color(1,1,1)},sk:{value:1},top:{value:new T.Color('#3b8ae0')},hor:{value:new T.Color('#d3e3ec')},n:{value:0}};
// colour grade in display space (replaces the old CSS saturate/contrast filter on the canvas, which cost phones a full-screen compositing pass): tuff pinks and oranges a little richer, greens left natural, a touch of contrast,
// shadows lifted slightly warm. ex = tone mapping exposure, which DN sets to 1 by day, 1.08 at dusk and 1.3 at night, so the grade eases off at night without a new uniform.
const GLG='vec3 glGrade(vec3 c,float ex){float nt=clamp((ex-1.08)/.22,0.,1.),l=dot(c,vec3(.299,.587,.114)),wm=clamp((c.r-c.b)*2.5,0.,1.)*(1.-clamp((c.g-max(c.r,c.b))*5.,0.,1.));'
  +'c=l+(c-l)*mix(1.12+.14*wm,1.04,nt);c=(c-.5)*mix(1.05,1.02,nt)+.5;c+=(1.-smoothstep(0.,.42,l))*vec3(.024,.013,0.)*(1.-nt);return clamp(c,0.,1.);}\n';
function glInstall(){const S=T.ShaderChunk;if(S.glOn)return;S.glOn=1;
  // distance haze: every fogged material keeps its camera-space position; the haze warms toward the sun (sun colour) and cools away from it, and a thin layer of air starts at 40 m so the street depth reads before the real fog
  S.fog_pars_vertex+='\n#ifdef USE_FOG\nvarying vec3 vGlV;\n#endif\n';S.fog_vertex+='\n#ifdef USE_FOG\nvGlV=mvPosition.xyz;\n#endif\n';
  S.fog_pars_fragment+='\n#ifdef USE_FOG\nvarying vec3 vGlV;\n#endif\n#ifdef TONE_MAPPING\n'+GLG+'#endif\n';
  S.fog_fragment='#ifdef USE_FOG\n#ifdef FOG_EXP2\nfloat fogFactor=1.0-exp(-fogDensity*fogDensity*vFogDepth*vFogDepth);\n#else\nfloat fogFactor=max(smoothstep(fogNear,fogFar,vFogDepth),.13*smoothstep(40.,fogNear*1.4,vFogDepth));\n#endif\nvec3 glFc=fogColor;\n'
    +'#if (defined(STANDARD)||defined(LAMBERT)||defined(PHONG)||defined(TOON)) && NUM_DIR_LIGHTS>0\n{vec3 c=directionalLights[0].color;float l=max(max(c.r,c.g),c.b),s=max(dot(normalize(vGlV),directionalLights[0].direction),0.);s*=s*s;glFc*=mix(vec3(1.),mix(vec3(.95,.985,1.04),mix(vec3(1.),c/max(l,1e-3),.45)*1.07,s),min(l,1.));}\n#endif\n'
    +'gl_FragColor.rgb=mix(gl_FragColor.rgb,glFc,fogFactor);\n#endif\n#ifdef TONE_MAPPING\ngl_FragColor.rgb=glGrade(gl_FragColor.rgb,toneMappingExposure);\n#endif\n';}
// Low sky: a painted dome (one draw call, drawn first, behind everything): deep blue overhead, the haze colour at the horizon warming toward the sun, a soft sun glow and disc by day, a small moon at night.
// Medium and up use the photo sky dome instead. renderOrder -20 marks it as the sky for the weather (life_w.js hides it under a grey sky).
function glSkyMesh(){const m=new T.ShaderMaterial({uniforms:GLS,depthTest:false,depthWrite:false,fog:false,side:T.BackSide,
    vertexShader:'varying vec3 vD;void main(){vD=position;vec4 p=projectionMatrix*vec4(mat3(viewMatrix)*position,1.);gl_Position=vec4(p.xy,p.w*.9999,p.w);}',
    fragmentShader:'uniform vec3 sd,sc,top,hor;uniform float sk,n;varying vec3 vD;void main(){vec3 d=normalize(vD);float s=max(dot(d,sd),0.),s3=s*s*s,e=clamp(d.z,0.,1.);vec3 h=hor*mix(vec3(1.),mix(vec3(.95,.985,1.04),mix(vec3(1.),sc,.45)*1.07,s3),sk);'
      +'vec3 c=mix(h,top,pow(e,.35)*(1.-.4*s3*(1.-n)));c+=sc*(pow(s,8.)*.2+pow(s,90.)*.4)*sk*(1.-n)+sc*smoothstep(.99955,.9998,s)*(1.-n);c+=vec3(.85,.9,1.)*smoothstep(.99975,.9999,s)*n;'
      // glnight: at night stars (one in ~40 cells of a 0.6° grid on the sky, each its own brightness and tint, thinning toward the hazy horizon and near the moon), a soft glow round the moon,
      // and the warm glow of the city's lights low over the horizon
      +'if(n>0.){vec3 sp=d*95.,ci=floor(sp);float hs=fract(sin(dot(ci,vec3(12.9898,78.233,37.719)))*43758.5453);if(hs>.974){float b=(hs-.974)/.026;vec3 o=vec3(fract(hs*71.3),fract(hs*137.1),fract(hs*193.7))*.5+.25;'
      +'c+=mix(vec3(.72,.82,1.),vec3(1.,.88,.7),fract(hs*31.))*(1.-smoothstep(.08,.18+.12*b,length(fract(sp)-o)))*(.35+.9*b*b)*n*smoothstep(.05,.3,d.z)*(1.-smoothstep(.96,.995,s));}'
      +'c+=vec3(.55,.62,.8)*(pow(s,40.)*.1+pow(s,700.)*.3)*n;c+=vec3(1.,.5,.24)*.12*n*exp(-max(d.z,0.)*10.);}'
      +'if(d.z<0.)c=h*mix(1.,.9,clamp(-d.z*5.,0.,1.));'
      +'c+=(fract(sin(dot(gl_FragCoord.xy,vec2(12.9898,78.233)))*43758.5453)-.5)/255.;gl_FragColor=vec4(c,1.);}'});
  const s=new T.Mesh(new T.SphereGeometry(1,32,16),m);s.renderOrder=-20;s.frustumCulled=false;s.userData.gsky=1;return s;}
// Ararat (Masis and Sis): a jagged mountain mesh and a snow mesh for both peaks (2 draw calls), shaded by the sun and hazier toward the foot. Heights are scaled so the peaks stand about as high in the view as the real ones do from the centre.
function glArarat(mt,snw){const P=[[-1790,-5300,690,1650,.6],[-850,-5900,420,880,.82]],NI=56,NJ=14,rk=[],sn=[],ix=[],sx=[],nz=(a,b)=>{const v=Math.sin(a*12.9898+b*78.233)*43758.5453;return v-Math.floor(v);};
  P.forEach((q,pi)=>{const[cx,cy,H,R,st]=q,o=rk.length/3,g=[];for(let j=0;j<=NJ;j++){const t=j/NJ;for(let i=0;i<NI;i++){const a=i/NI*Math.PI*2,w=1+(.16*Math.sin(a*3+pi)+.1*Math.sin(a*7+1.3*pi)+.14*(nz(i,j+pi*20)-.5))*(1-t*.6),r=j===NJ?R*.012:R*Math.pow(1-t,1.45)*w;g.push([cx+Math.cos(a)*r,cy+Math.sin(a)*r,-20+H*(j===NJ?1:t+.012*(nz(i+9,j)-.5))]);}}
    g.forEach(v=>rk.push(v[0],v[1],v[2]));for(let j=0;j<NJ;j++)for(let i=0;i<NI;i++){const a=o+j*NI+i,b=o+j*NI+(i+1)%NI,c=a+NI,d=b+NI;ix.push(a,b,d,a,d,c);}
    // snow: from a ragged line (gullies reach lower) to the top, lifted a hair off the rock
    const so=sn.length/3;for(let j=0;j<=NJ;j++)for(let i=0;i<NI;i++){const v=g[j*NI+i];sn.push(cx+(v[0]-cx)*1.006,cy+(v[1]-cy)*1.006,v[2]+.5);}
    for(let j=0;j<NJ;j++)for(let i=0;i<NI;i++){const lim=st+.12*(nz(i*3+1,pi)-.5)+.07*Math.sin(i*.9);if(j/NJ<lim)continue;const a=so+j*NI+i,b=so+j*NI+(i+1)%NI,c=a+NI,d=b+NI;sx.push(a,b,d,a,d,c);}});
  const mk=(p,i,m)=>{const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(p,3));g.setIndex(i);g.computeVertexNormals();
    m.onBeforeCompile=sh=>{Object.assign(sh.uniforms,{sd:GLS.sd,hor:GLS.hor,n:GLS.n});sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nvarying vec3 vGN;varying float vGZ;').replace('#include <begin_vertex>','#include <begin_vertex>\nvGN=normalize(mat3(modelMatrix)*normal);vGZ=position.z;');
      sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nuniform vec3 sd,hor;uniform float n;varying vec3 vGN;varying float vGZ;').replace('#include <color_fragment>','#include <color_fragment>\n{float t=clamp((vGZ+20.)/700.,0.,1.);diffuseColor.rgb*=.8+.34*max(dot(normalize(vGN),sd),0.)*(1.-n*.6);diffuseColor.rgb=mix(diffuseColor.rgb,hor,(1.-smoothstep(0.,.7,t))*.6);}');};
    m.customProgramCacheKey=()=>'glar';const ms=new T.Mesh(g,m);ms.userData.ararat=1;return ms;};
  const G=new T.Group();G.add(mk(rk,ix,mt));G.add(mk(sn,sx,snw));return G;}
// walls: soft darkening toward the foot of every building and in the lowest metre where it meets the pavement (fake ambient occlusion; mostly the sky light is cut, the sun a little). k = metres per texture row (uv.y*k = height above the building's lowest corner).
function glAO(m,k){if(!m||m.userData.gao)return m;m.userData.gao=1;const pb=m.onBeforeCompile,pk=m.customProgramCacheKey;m.onBeforeCompile=(sh,r)=>{if(pb&&pb!==T.Material.prototype.onBeforeCompile)pb(sh,r);
    sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nvarying float vGlZ;').replace('#include <begin_vertex>','#include <begin_vertex>\nvGlZ=uv.y*'+k.toFixed(2)+';');
    sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying float vGlZ;').replace('#include <aomap_fragment>','#include <aomap_fragment>\n{float ga=mix(.6,1.,smoothstep(0.,8.,vGlZ))*mix(.78,1.,smoothstep(0.,.9,vGlZ));reflectedLight.indirectDiffuse*=ga;reflectedLight.directDiffuse*=mix(1.,ga,.45);}');};
  m.customProgramCacheKey=()=>(pk?pk.call(m):'')+'gao';return m;}
// ==== end glight block
// ==== glnight (7 Dec 2026, track night): Yerevan at night, cheap on phones. No extra render pass. Low gets +2 draw calls (lamp and car-light halos, headlight beams on the road)
// and stops drawing the old additive pool discs (their light now comes from the light map below), so the night count stays about the same.
// GLNU: uniforms every lit material shares (see glNL). glLT = light map around the view: rgb = light falling on the ground from street lamps, path lamps and lit shop windows
// (0..6, linear), a = ground height; glLO = map centre x, y, 1/size, base height; glLP = lamp level (0 by day, 1 at night), late-night share (fewer lit windows and shops after ~22:00),
// seconds (fountain colours), height range of the map; glLW = how wet the streets are (0 dry, 1 rain; read from the asphalt roughness the weather sets). GLNF: on once the light map exists; dirty when a building tile (with its shop fronts) was added.
const GLNU={glLT:{value:null},glLO:{value:new T.Vector4(0,0,1e-9,0)},glLP:{value:new T.Vector4(0,0,0,128)},glLW:{value:0}},GLNF={on:false,dirty:0};
// the light map term, added to every lit material that carries the GLNL define: lamp light on the ground, on walls up to ~10 m above the ground under it and on cars and people
// (less on faces turned down), plus on wet, smooth surfaces (rain puddles) a mirror of the light map 6 m up along the reflected view ray, so lamps and shops streak on wet asphalt.
const GLNFR='\n#ifdef GLNL\nif(glLP.x>.004){vec3 gW=cameraPosition-vViewPosition*mat3(viewMatrix);vec2 gu=(gW.xy-glLO.xy)*glLO.z+.5,ge=min(gu,1.-gu);float gk=smoothstep(0.,.07,min(ge.x,ge.y));'
  +'if(gk>0.){vec4 gL=texture2D(glLT,gu);float gh=gW.z-glLO.w-(gL.a-.5)*glLP.w,gz=smoothstep(-4.,-1.5,gh);vec3 gN=normal*mat3(viewMatrix);'
  +'reflectedLight.directDiffuse+=gL.rgb*(6.*gk*gz*(1.-smoothstep(1.5,11.,gh))*(.6+.4*gN.z)*glLP.x)*material.diffuseColor;'
  +'\n#ifdef STANDARD\n{float gw=glLW*(1.-smoothstep(.1,.6,material.roughness));if(gw>0.){vec3 gr=reflect(-normalize(vViewPosition),normal)*mat3(viewMatrix);if(gr.z>.03){vec2 gq=(gW.xy+gr.xy*min(6./gr.z,80.)-glLO.xy)*glLO.z+.5,gx=min(gq,1.-gq);'
  +'reflectedLight.directSpecular+=texture2D(glLT,gq).rgb*(6.*gw*gw*.4*glLP.x*gz*smoothstep(0.,.07,min(gx.x,gx.y)));}}}\n#endif\n}}\n#endif\n';
function glnInstall(){const S=T.ShaderChunk;if(S.glnOn)return;S.glnOn=1;S.lights_pars_begin='#ifdef GLNL\nuniform sampler2D glLT;uniform vec4 glLO,glLP;uniform float glLW;\n#endif\n'+S.lights_pars_begin;S.lights_fragment_end+=GLNFR;}
// a lit material (standard, lambert, phong) joins the light map: GLNL define, the shared uniforms, its own program key kept apart
function glNL(m){if(!m||!m.userData||m.userData.gnl||!(m.isMeshStandardMaterial||m.isMeshLambertMaterial||m.isMeshPhongMaterial))return m;m.userData.gnl=1;m.defines=Object.assign({},m.defines||{},{GLNL:''});
  const P=T.Material.prototype,pb=m.onBeforeCompile,pk=m.customProgramCacheKey,ps=pb.toString();
  m.onBeforeCompile=function(sh,r){if(pb!==P.onBeforeCompile)pb.call(this,sh,r);sh.uniforms.glLT=GLNU.glLT;sh.uniforms.glLO=GLNU.glLO;sh.uniforms.glLP=GLNU.glLP;sh.uniforms.glLW=GLNU.glLW;};
  m.customProgramCacheKey=function(){return (pk!==P.customProgramCacheKey?pk.call(this):ps)+'gnl';};m.needsUpdate=true;return m;}
// every lit material in the scene joins (new tiles share the same materials, so after the first pass this only meets the odd new one)
function glnScan(sc){sc.traverse(o=>{if(!o.isMesh)return;const m=o.material;if(Array.isArray(m))m.forEach(glNL);else glNL(m);});}
// Republic Square: the 16 lamp posts round the oval in the landmark model (same formula as lmk3.js), x, y relative to the oval centre
const GLRSQ=(()=>{const a=[];for(let k=0;k<16;k++){const t=k/16*2*Math.PI,x=Math.cos(t)*49.5,y=Math.sin(t)*15.5;a.push(15342-7.8+x*.673+y*.74,-9597+2.7+x*-.74+y*.673);}return a;})();
// the light map, the halos and the headlight beams for one scene build. o: lamps (far lamp blocks: x, y, z, heading per lamp), lampC (block centres), tiles, road(x,y), rsq (Republic Square model is in)
function glnMake(sc,o){const N=PHONE?128:160,TX=new Uint8Array(N*N*4),F=new Float32Array(N*N*3),Hg=new Float32Array(N*N),Wb=new Float32Array(N*N),tex=new T.DataTexture(TX,N,N,T.RGBAFormat);
  tex.magFilter=tex.minFilter=T.LinearFilter;tex.wrapS=tex.wrapT=T.ClampToEdgeWrapping;tex.generateMipmaps=false;tex.needsUpdate=true;GLNU.glLT.value=tex;GLNF.on=true;
  // light colours (linear): street LED (most of Yerevan's lamps now), older sodium lamps, park lamps, shop windows, the gilded lamps of Republic Square (shares are our guess)
  const LED=[1,.8,.56],SOD=[1,.54,.2],PATH=[1,.76,.48],SHOP=[1,.72,.42],GOLD=[1,.72,.38];
  let cx=1e9,cy=1e9,S=0,t=1,lt=0,pr=null,hx=1e9,hy=1e9,hn=0,last=0;
  const add=(k,w,c,z)=>{F[k*3]+=w*c[0];F[k*3+1]+=w*c[1];F[k*3+2]+=w*c[2];if(w>Wb[k]){Wb[k]=w;if(w>.06)Hg[k]=z;}};
  // one light: a pool under a lamp head h metres up (cosine-law falloff, 1 under the head; with g: a brighter pool of 2*g m2 'spread' over a faint cosine-law skirt, so lamps along a street
  // leave separate pools instead of an evenly lit road), cut off at R metres; z = the lamp's foot, written as the ground height under the pool
  // (so lamps on bridges light the deck). Texels too big for the pool (map view): its whole light goes to the 4 nearest texels.
  const splat=(x,y,z,h,R,I,c,g)=>{const fx=(x-cx+S/2)/t-.5,fy=(y-cy+S/2)/t-.5;
    if(R<t*1.5){const i=Math.floor(fx),j=Math.floor(fy),u=fx-i,v=fy-j,E=Math.min(2,I*4.7*h*h/(t*t));if(i<0||j<0||i>=N-1||j>=N-1)return;const k=j*N+i;add(k,E*(1-u)*(1-v),c,z);add(k+1,E*u*(1-v),c,z);add(k+N,E*(1-u)*v,c,z);add(k+N+1,E*u*v,c,z);return;}
    const r=R/t,i0=Math.max(0,Math.ceil(fx-r)),i1=Math.min(N-1,Math.floor(fx+r)),j0=Math.max(0,Math.ceil(fy-r)),j1=Math.min(N-1,Math.floor(fy+r)),h2=h*h,R2=R*R;
    for(let j=j0;j<=j1;j++){const dy=(j-fy)*t;for(let i=i0;i<=i1;i++){const dx=(i-fx)*t,d2=dx*dx+dy*dy;if(d2>=R2)continue;const q=1+d2/h2,sk=1/(q*Math.sqrt(q));add(j*N+i,I*(g?.82*Math.exp(-d2/g)+.18*sk:sk)*(1-d2/R2),c,z);}}};
  let GLHq=null;
  const build=()=>{const x0=cx-S/2,y0=cy-S/2,zb=HT(cx,cy),HR=S<700?128:S<1500?256:512,m=S/2+20;F.fill(0);Wb.fill(0);
    // (review 7 Dec) heights on a half-size grid, bilinear between: 4x fewer terrain lookups per rebuild (light map alpha only needs the ground height roughly)
    {const H2=(N>>1)+1,t2=t*2;if(!GLHq||GLHq.length!==H2*H2)GLHq=new Float32Array(H2*H2);for(let j=0;j<H2;j++)for(let i=0;i<H2;i++)GLHq[j*H2+i]=HT(x0+(i*2+.5)*t,y0+(j*2+.5)*t);
     for(let j=0;j<N;j++){const jj=j>>1,v=(j&1)*.5;for(let i=0;i<N;i++){const ii=i>>1,u=(i&1)*.5,k=jj*H2+ii,a=GLHq[k],b=GLHq[k+1],c=GLHq[k+H2],d=GLHq[k+H2+1];Hg[j*N+i]=(a*(1-u)+b*u)*(1-v)+(c*(1-u)+d*u)*v;}}}
    // street lamps: the pool centre is under the head, 1.64 m out along the arm (the lamp model's head); about one in four still sodium (hash per lamp)
    o.lamps.forEach((a,b)=>{const c=o.lampC[b];if(c&&(Math.abs(c.x-cx)>m+700||Math.abs(c.y-cy)>m+700))return;for(let i=0;i<a.length;i+=4){const r=a[i+3],x=a[i]-Math.sin(r)*1.64,y=a[i+1]+Math.cos(r)*1.64;if(Math.abs(x-cx)>m||Math.abs(y-cy)>m)continue;splat(x,y,a[i+2],7.9,18,2.3,((i*2654435761+b*40503)>>>0)%100<24?SOD:LED,60);}});
    // path lamps of the street props (parks, squares; placed a few seconds after the start)
    if(PRPL)for(let i=Math.floor((cx-m)/64);i<=Math.floor((cx+m)/64);i++)for(let j=Math.floor((cy-m)/64);j<=Math.floor((cy+m)/64);j++){const a=PRPL.cells.get(i*100003+j);if(a)for(let q=0;q<a.length;q+=7)if(a[q+5]===2)splat(a[q+1],a[q+2],a[q+3],4.5,11,1.6,PATH);}
    if(o.rsq){const z=HT(15342,-9597);for(let k=0;k<GLRSQ.length;k+=2)splat(GLRSQ[k],GLRSQ[k+1],z,7.5,16,1.4,GOLD,40);}
    // lit shop windows: a strip of warm light on the ground in front of the shop floors (every wall with the shop picture; about four in five fronts lit; one every 3.5 m along the wall)
    if(S<=720)for(const k in o.tiles){const sp=o.tiles[k].userData.shp;if(!sp)continue;for(let q=0;q<sp.length;q+=5){const ax=sp[q],ay=sp[q+1],dx=sp[q+2]-ax,dy=sp[q+3]-ay,l=Math.hypot(dx,dy);if(l<3)continue;
      const ux=dx/l,uy=dy/l,mx=ax+dx/2,my=ay+dy/2;if(Math.abs(mx-cx)>m+l||Math.abs(my-cy)>m+l)continue;
      for(let s=1.75;s<l;s+=3.5){if((((Math.floor(ax+s*ux)*73856093)^(Math.floor(ay+s*uy)*19349663))>>>0)%100<20)continue;splat(ax+ux*s+uy*1.8,ay+uy*s-ux*1.8,sp[q+4],2.6,6.5,.9,SHOP);}}}
    // map view (texels over 4 m): a soft knee so a street full of lamps glows instead of burning white
    const kn=t>4?1/2.5:0;for(let k=0;k<N*N;k++){const k4=k*4,f=42.5/(1+F[k*3]*kn);TX[k4]=Math.min(255,F[k*3]*f);TX[k4+1]=Math.min(255,F[k*3+1]*f);TX[k4+2]=Math.min(255,F[k*3+2]*f);TX[k4+3]=Math.max(0,Math.min(255,Math.round(((Hg[k]-zb)/HR+.5)*255)));}
    tex.needsUpdate=true;GLNU.glLO.value.set(cx,cy,1/S,zb);GLNU.glLP.value.w=HR;};
  // halos (fake bloom): one billboard per lamp head and car lamp near the camera, additive, one draw call; size grows a little with distance so far lamps still sparkle, fades out by ~300 m
  const HC=PHONE?640:960,hp=new Float32Array(HC*4),hc=new Float32Array(HC*3),HL=new Float32Array(720*7);
  const hg=new T.InstancedBufferGeometry();hg.index=new T.BufferAttribute(new Uint16Array([0,1,2,0,2,3]),1);hg.setAttribute('position',new T.BufferAttribute(new Float32Array([-1,-1,0,1,-1,0,1,1,0,-1,1,0]),3));
  const hpa=new T.InstancedBufferAttribute(hp,4).setUsage(T.DynamicDrawUsage),hca=new T.InstancedBufferAttribute(hc,3).setUsage(T.DynamicDrawUsage);hg.setAttribute('hp',hpa);hg.setAttribute('hc',hca);hg.instanceCount=0;
  const hu={uK:{value:0},uR:{value:300}},halo=new T.Mesh(hg,new T.ShaderMaterial({uniforms:hu,transparent:true,depthWrite:false,blending:T.AdditiveBlending,fog:false,
    vertexShader:'attribute vec4 hp;attribute vec3 hc;uniform float uK,uR;varying vec2 vU;varying vec3 vC;void main(){vec4 c=viewMatrix*vec4(hp.xyz,1.);float d=-c.z;c.xyz+=normalize(-c.xyz)*min(.8,d*.2);c.xy+=position.xy*hp.w*(1.+d*.01);vU=position.xy;vC=hc*uK*smoothstep(2.5,7.,d)*(1.-smoothstep(uR*.55,uR,d));gl_Position=projectionMatrix*c;}',
    fragmentShader:'varying vec2 vU;varying vec3 vC;void main(){float r=dot(vU,vU),a=exp(-r*4.5)*.45+exp(-r*30.)*.8;if(r>1.||a*max(vC.r,max(vC.g,vC.b))<.003)discard;gl_FragColor=vec4(vC*a,1.);}'}));
  halo.frustumCulled=false;halo.renderOrder=6;halo.visible=false;halo.userData.nocull=1;sc.add(halo);
  // headlight beams: a soft cone on the road ahead of each car near the camera and a red glow behind it (two quads per car, instanced, one draw call)
  const BC=PHONE?48:96,bp=new Float32Array(BC*4),bg=new T.InstancedBufferGeometry();bg.index=new T.BufferAttribute(new Uint16Array([0,1,2,0,2,3,4,5,6,4,6,7]),1);
  bg.setAttribute('position',new T.BufferAttribute(new Float32Array([0,-1,0,1,-1,0,1,1,0,0,1,0,0,-1,1,1,-1,1,1,1,1,0,1,1]),3));const bpa=new T.InstancedBufferAttribute(bp,4).setUsage(T.DynamicDrawUsage);bg.setAttribute('cp',bpa);
  // vlights: per car the front and back lamp offsets (m from the middle), a width factor and the light state (brake + 2*reverse)
  // npol: + 4 for the player's own car (state bit 16 from put): its beam reaches 34 m (others 22 m), is a third wider at the far end and about twice as bright, so the driver sees the road it lights. Game look.
  const bq=new Float32Array(BC*4),bqa=new T.InstancedBufferAttribute(bq,4).setUsage(T.DynamicDrawUsage);bg.setAttribute('cq',bqa);bg.instanceCount=0;
  const bu={uK:{value:0}},beam=new T.Mesh(bg,new T.ShaderMaterial({uniforms:bu,transparent:true,depthWrite:false,blending:T.AdditiveBlending,fog:false,polygonOffset:true,polygonOffsetFactor:-2,polygonOffsetUnits:-8,
    vertexShader:'attribute vec4 cp,cq;uniform float uK;varying vec3 vA;varying float vK;varying vec3 vS;void main(){float u=position.x,v=position.y,k=position.z,ow=step(3.5,cq.w),cw=cq.w-4.*ow,gr=step(1.5,cw),gb=cw-2.*gr,lx=k<.5?cq.x+u*(22.+12.*ow):-cq.y-u*(3.4+1.6*gb+3.*gr),ly=v*cq.z*(k<.5?.95+u*(4.2+1.4*ow):1.05+.4*gr),c=cos(cp.w),s=sin(cp.w);vS=vec3(gb,gr,ow);'
      +'vec4 mv=viewMatrix*vec4(cp.x+lx*c-ly*s,cp.y+lx*s+ly*c,cp.z+.1+(k<.5?u*.4:0.),1.);vA=vec3(u,v,k);vK=uK*(1.-smoothstep(60.,110.,-mv.z));gl_Position=projectionMatrix*mv;}',
    fragmentShader:'varying vec3 vA;varying float vK;varying vec3 vS;void main(){float u=vA.x,v=vA.y;vec3 c=vA.z<.5?vec3(1.,.9,.72)*(.38+.47*vS.z)*pow(1.-u,2.)*smoothstep(0.,.05,u)*exp(-v*v*3.):mix(vec3(1.,.07,.03)*(.2+.22*vS.x),vec3(1.,.95,.88)*.3,vS.y)*(1.-u)*(1.-u)*exp(-v*v*3.5);gl_FragColor=vec4(c*vK,1.);}'}));
  beam.frustumCulled=false;beam.renderOrder=3;beam.visible=false;beam.userData.nocull=1;sc.add(beam);
  // cars near the camera this frame (filled by J3.draw's put): x, y, z, heading, length class
  const CC=PHONE?60:110,CB=new Float32Array(CC*6);let cpx=0,cpy=0;
  // vlights: lamps per kind (0 car, 1 minibus, 2 bus or trolleybus), from their models with the game's scale: front x, y, z, halo size, back x, y, z, halo size, beam width factor
  const KL=new Float32Array([2.42,.74,.78,.42,-2.45,.76,.98,.3,1, 3.07,.8,.99,.44,-3.1,.9,1.15,.3,1.15, 6.05,1,.78,.5,-6.05,1.05,1,.36,1.45]);
  // lamp heads near the camera for the halos, re-listed when the camera moves 25 m: x, y, z, size, colour
  const lampList=(px,py,RH)=>{hn=0;const RH2=RH*RH,put=(x,y,z,s,c,k)=>{if(hn>=720)return;const dx=x-px,dy=y-py;if(dx*dx+dy*dy>RH2)return;const j=hn*7;HL[j]=x;HL[j+1]=y;HL[j+2]=z;HL[j+3]=s;HL[j+4]=c[0]*k;HL[j+5]=c[1]*k;HL[j+6]=c[2]*k;hn++;};
    o.lamps.forEach((a,b)=>{const c=o.lampC[b];if(c&&(Math.abs(c.x-px)>RH+700||Math.abs(c.y-py)>RH+700))return;for(let i=0;i<a.length;i+=4){const r=a[i+3];put(a[i]-Math.sin(r)*1.64,a[i+1]+Math.cos(r)*1.64,a[i+2]+7.85,1.5,((i*2654435761+b*40503)>>>0)%100<24?SOD:LED,.85);}});
    const K=PRPL&&typeof prpKit==='function'?prpKit():null;if(K)for(let i=Math.floor((px-RH)/64);i<=Math.floor((px+RH)/64);i++)for(let j=Math.floor((py-RH)/64);j<=Math.floor((py+RH)/64);j++){const a=PRPL.cells.get(i*100003+j);if(a)for(let q=0;q<a.length;q+=7){if(a[q+5]!==2)continue;const x=a[q+1],y=a[q+2],z=a[q+3],h=a[q+4],orn=/orn/.test(K.list[a[q]].n);
      if(orn)[-.62,.62].forEach(e=>put(x+Math.cos(h)*e,y+Math.sin(h)*e,z+4.19,.75,PATH,.7));else put(x,y,z+3.71,.8,PATH,.7);}}
    if(o.rsq){const z=HT(15342,-9597)+7.5;for(let k=0;k<GLRSQ.length;k+=2)put(GLRSQ[k],GLRSQ[k+1],z,1.3,GOLD,.9);}};
  let cn=0,scn=-1,sct=0;
  return {get cn(){return cn;},set cn(v){cn=v;},halo,beam,
    // a car this frame (cheap reject first: only cars within ~110 m of the camera, at night)
    car(x,y,z,h,kd,st){if(cn>=CC||bu.uK.value<.01)return;const dx=x-cpx,dy=y-cpy;if(dx*dx+dy*dy>12100)return;const j=cn*6;CB[j]=x;CB[j+1]=y;CB[j+2]=z;CB[j+3]=h;CB[j+4]=kd|0;CB[j+5]=st|0;cn++;},
    tick(dt,cam,L,WC){const now=performance.now();GLNU.glLP.value.z=now/1000%3600;if(o.M&&o.M.asp)GLNU.glLW.value=Math.max(0,Math.min(1,(.9-o.M.asp.roughness)/.4));cpx=cam.position.x;cpy=cam.position.y;bu.uK.value=hu.uK.value=L;
      // new materials (a tile, the crowd, the props) join the light map; checked when the scene's top-level list changes
      if(sc.children.length!==scn&&now-sct>400){scn=sc.children.length;sct=now;glnScan(sc);}
      halo.visible=beam.visible=L>.01;if(L<=.01)return;
      // map size steps with the camera distance (street view 320 m, map view up to 2.4 km); in street view the map sits ahead of the camera
      const S2=[320,480,720,1080,1620,2430].find(v=>v>=WC.dist*2.4)||2430,fw=WC.dist<40?1:Math.max(0,1-(WC.el-.35)/.5),tx=WC.x-Math.cos(WC.az)*S2*.28*fw,ty=WC.y-Math.sin(WC.az)*S2*.28*fw;
      if(PRPL!==pr){pr=PRPL;GLNF.dirty=1;hx=1e9;}
      if(S2!==S||((Math.abs(tx-cx)>S/9||Math.abs(ty-cy)>S/9)&&now-lt>500)||(GLNF.dirty&&now-lt>700)){S=S2;t=S/N;cx=Math.round(tx/t)*t;cy=Math.round(ty/t)*t;GLNF.dirty=0;lt=now;build();last=performance.now()-now;}
      const RH=Math.min(420,260+WC.dist*.4);hu.uR.value=RH;if(Math.abs(cpx-hx)>25||Math.abs(cpy-hy)>25){hx=cpx;hy=cpy;lampList(cpx,cpy,RH+30);}
      // halos: lamp heads, then the head and tail lamps of the cars listed this frame (front pair warm white, back pair red); beams for the same cars
      let n=0;for(let i=0;i<hn&&n<HC;i++,n++){const j=i*7;hp[n*4]=HL[j];hp[n*4+1]=HL[j+1];hp[n*4+2]=HL[j+2];hp[n*4+3]=HL[j+3];hc[n*3]=HL[j+4];hc[n*3+1]=HL[j+5];hc[n*3+2]=HL[j+6];}
      // vlights: braking cars' tail halos grow and burn hotter; reversing adds two white halos inside them; an indicator adds amber halos at the front and back corner of its side, blinking at 1.5 Hz
      const bl=now/1000*1.5%1>=.5;
      for(let i=0;i<cn;i++){const j=i*6,x=CB[j],y=CB[j+1],z=CB[j+2],h=CB[j+3],K=CB[j+4]*9,st=CB[j+5],c=Math.cos(h),s=Math.sin(h),br=st&1,rv=st&2,ind=bl?st&12:0;
        if(i<BC){bp[i*4]=x;bp[i*4+1]=y;bp[i*4+2]=z;bp[i*4+3]=h;bq[i*4]=KL[K];bq[i*4+1]=-KL[K+4];bq[i*4+2]=KL[K+8];bq[i*4+3]=(br?1:0)+(rv?2:0)+(st&16?4:0);}
        for(let q=0;q<8&&n<HC;q++){if(q>3&&q<6&&!rv||q>5&&!ind)continue;const fr=q<2||q===6,sd=q<6?(q&1?1:-1):(ind&4?1:-1);
          const o=fr?0:4,lx=KL[K+o],ly=sd*KL[K+o+1]*(q<4?1:q<6?.55:1.08),k=n*4,m=n*3;hp[k]=x+lx*c-ly*s;hp[k+1]=y+lx*s+ly*c;hp[k+2]=z+KL[K+o+2];
          if(q<2){hp[k+3]=KL[K+3];hc[m]=1;hc[m+1]=.92;hc[m+2]=.8;}else if(q<4){hp[k+3]=KL[K+7]*(br?1.5:1);hc[m]=br?1.7:.9;hc[m+1]=br?.12:.05;hc[m+2]=br?.06:.03;}
          else if(q<6){hp[k+3]=.32;hc[m]=1;hc[m+1]=.95;hc[m+2]=.88;}else{hp[k+3]=.36;hc[m]=1.4;hc[m+1]=.6;hc[m+2]=.06;}n++;}}
      hg.instanceCount=n;hpa.needsUpdate=hca.needsUpdate=true;hpa.updateRange.count=n*4;hca.updateRange.count=n*3;bg.instanceCount=Math.min(cn,BC);bpa.needsUpdate=bqa.needsUpdate=true;bpa.updateRange.count=bqa.updateRange.count=Math.min(cn,BC)*4;},
    stat(){return {S,cx,cy,hn,cn,ms:Math.round(last*10)/10};},
    // test hook: the light map at a world point (rgb 0..6, ground height)
    at(x,y){const i=Math.floor((x-cx+S/2)/t),j=Math.floor((y-cy+S/2)/t);if(i<0||j<0||i>=N||j>=N)return null;const k=(j*N+i)*4;return [TX[k]/42.5,TX[k+1]/42.5,TX[k+2]/42.5,Math.round(((TX[k+3]/255-.5)*GLNU.glLP.value.w+GLNU.glLO.value.w)*10)/10,Math.round(HT(x,y)*10)/10];},
    // test hook: average time of a light map rebuild (ms) over k runs
    bench(k){const t0=performance.now();for(let i=0;i<k;i++)build();return Math.round((performance.now()-t0)/k*10)/10;},
    dispose(){tex.dispose();hg.dispose();bg.dispose();halo.material.dispose();beam.material.dispose();GLNF.on=false;GLNU.glLT.value=null;}};}
// ==== end glnight block
function startJ3(){if(!T)return;LVM=new Map();/* (review) set back to null below if the renderer fails */bootMark();glInstall();glnInstall();const cv=$('jx3'),eve=false,night=false;let tod=todOf(lightHr());
  // r155+ uses physical light units by default (every light x pi, different lamp falloff); useLegacyLights keeps the r150 light units all our intensities were tuned in
  try{if(!R3){R3=new T.WebGLRenderer({canvas:cv,antialias:true,powerPreference:'high-performance'});R3.shadowMap.enabled=true;R3.shadowMap.type=T.PCFSoftShadowMap;R3.toneMapping=T.NoToneMapping;if('outputColorSpace' in R3)R3.outputColorSpace='srgb';else R3.outputEncoding=T.sRGBEncoding;if('useLegacyLights' in R3)R3.useLegacyLights=true;}}catch(e){R3=null;LVM=null;return;}
  // graphics level button: Low / Medium / High / Ultra (Ultra adds ambient occlusion); the choice is kept in the browser and stops the automatic step-down
  if(!$('gfxB')){const b=document.createElement('button');b.id='gfxB';b.type='button';b.className='plate';b.style.cssText='position:absolute;left:14px;bottom:66px;z-index:6;font-size:12px;font-weight:600;padding:8px 11px;opacity:.92';const nm=['Low','Medium','High','Ultra'],lab=()=>{b.textContent='Graphics: '+nm[QLV];};lab();b.onclick=()=>{QLV=(QLV+1)%4;QLOCK=true;try{localStorage.setItem('yvGfx',QLV);}catch(e){}lab();startJ3();};(cv.parentNode||document.body).appendChild(b);}
  if(J3)J3.dispose();
  const sc=new T.Scene(),hor=night?'#2a3170':eve?'#ffb37a':'#cfe6f7',top=night?'#0a0f2e':eve?'#4b3f8f':'#3d8fe0',M=materials(eve,night),disp=[],dm=new T.Object3D();
  sc.background=ctex(4,256,(g,w,h)=>{const gr=g.createLinearGradient(0,0,0,h);gr.addColorStop(0,top);gr.addColorStop(.6,hor);gr.addColorStop(1,hor);g.fillStyle=gr;g.fillRect(0,0,w,h);});sc.fog=new T.Fog(hor,night?450:eve?500:700,night?2400:eve?2800:3400);cv.style.filter='';/* glight: the colour grade moved into the shaders (GLG) */
  const hemi=new T.HemisphereLight(night?'#6f83c9':eve?'#b6a2e0':'#a9ccff',night?'#2a2433':eve?'#6a4638':'#c8a37e',night?.34:eve?.30:.34);sc.add(hemi);
  const sun=new T.DirectionalLight(night?'#9db4ff':eve?'#ff9a55':'#ffe7c2',night?.55:eve?1.45:1.5),sd=[0,0,1];R3.toneMapping=T.ACESFilmicToneMapping;R3.toneMappingExposure=night?1.3:eve?1.08:1.0;
  const sunAt=h=>{h=((h%24)+24)%24;const f=Math.max(0,Math.min(1,(h-6)/14)),sa=(90+180*f)*Math.PI/180,se=Math.max(8,50*Math.sin(Math.PI*f))/* glight: noon sun at 50° (was 62°) so facades catch more light than the ground */*Math.PI/180,n=litK(h).n,ma=200*Math.PI/180,me=30*Math.PI/180/* glnight: moon at 30° (was 42°) so it shows in the street view */,
    x=Math.cos(se)*Math.sin(sa)*(1-n)+Math.cos(me)*Math.sin(ma)*n,y=Math.cos(se)*Math.cos(sa)*(1-n)+Math.cos(me)*Math.cos(ma)*n,z=Math.sin(se)*(1-n)+Math.sin(me)*n,l=Math.hypot(x,y,z);sd[0]=x/l;sd[1]=y/l;sd[2]=z/l;};sunAt(lightHr());
  let dome=null;
  sun.castShadow=QP().sh>0;sun.shadow.mapSize.set(QP().sh||512,QP().sh||512);sun.shadow.bias=-.0006;sun.shadow.normalBias=.6;sc.add(sun);sc.add(sun.target);
  const ground=new T.Mesh(new T.PlaneGeometry(90000,90000),new T.MeshStandardMaterial({color:eve?'#6a6a52':'#b0ae80',roughness:1}));ground.receiveShadow=true;ground.position.z=DEM?-40:-.05;sc.add(ground);
  if(DEM){const n=DEM.nx,m=DEM.ny,pos=new Float32Array(n*m*3),idx=[];for(let r=0;r<m;r++)for(let c=0;c<n;c++){const i=(r*n+c)*3;pos[i]=DEM.x0+c*DEM.s;pos[i+1]=-(DEM.y0+r*DEM.s);pos[i+2]=DEM.h[r*n+c];}
    for(let r=0;r+1<m;r++)for(let c=0;c+1<n;c++){const A=r*n+c,B=A+1,D=A+n,C=D+1;idx.push(A,C,B,A,D,C);}
    const g=new T.BufferGeometry();g.setAttribute('position',new T.BufferAttribute(pos,3));g.setIndex(idx);fastN(g);{const col=new Float32Array(n*m*3),nz=g.attributes.normal.array,st=[[0,'#a9ae7c'],[170,'#b3b081'],[300,'#bdb388'],[450,'#c4b68f'],[800,'#cbbd9c']].map(q=>[q[0],new T.Color(q[1])]),rock=new T.Color('#96866a'),k=eve?(night?.42:.62):1,c=new T.Color();let hmin=1e9;for(const v of DEM.h)hmin=Math.min(hmin,v);
      for(let i=0;i<n*m;i++){const h=DEM.h[i]-hmin;let a=0;while(a<st.length-2&&h>st[a+1][0])a++;const f=Math.max(0,Math.min(1,(h-st[a][0])/(st[a+1][0]-st[a][0])));c.copy(st[a][1]).lerp(st[a+1][1],f);const sl=Math.max(0,Math.min(1,(1-nz[i*3+2])*11));c.lerp(rock,sl*.85);col[i*3]=c.r*k;col[i*3+1]=c.g*k;col[i*3+2]=c.b*k;}{const gc=new T.Color(eve?'#3c5f38':'#6f9a52');green().g.forEach(P=>{let x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;for(const q of P){if(q[0]<x0)x0=q[0];if(q[0]>x1)x1=q[0];if(q[1]<y0)y0=q[1];if(q[1]>y1)y1=q[1];}const c0=Math.max(0,Math.ceil((x0-DEM.x0)/DEM.s)),c1=Math.min(n-1,Math.floor((x1-DEM.x0)/DEM.s)),r0=Math.max(0,Math.ceil((-y1-DEM.y0)/DEM.s)),r1=Math.min(m-1,Math.floor((-y0-DEM.y0)/DEM.s));
        for(let r=r0;r<=r1;r++)for(let c=c0;c<=c1;c++){const x=DEM.x0+c*DEM.s,y=-(DEM.y0+r*DEM.s);let ins=false;for(let i=0,j=P.length-1;i<P.length;j=i++){const A=P[i],B=P[j];if((A[1]>y)!==(B[1]>y)&&x<(B[0]-A[0])*(y-A[1])/(B[1]-A[1])+A[0])ins=!ins;}if(ins){const i3=(r*n+c)*3;col[i3]=gc.r;col[i3+1]=gc.g;col[i3+2]=gc.b;}}});}
      g.setAttribute('color',new T.BufferAttribute(col,3));}
    const tmat=GRN(new T.MeshStandardMaterial({vertexColors:true,roughness:1,polygonOffset:true,polygonOffsetFactor:4,polygonOffsetUnits:8}),.5,.14,.02,.26,0,texSet()?{nm:'dirt_aerial_03',mode:'w',k:9,s:.6,ns:.7}:undefined);tmat.onBeforeCompile=sh=>{sh.vertexShader='varying float vH;\n'+sh.vertexShader.replace('#include <begin_vertex>','#include <begin_vertex>\nvH=position.z;');sh.fragmentShader='varying float vH;\n'+sh.fragmentShader.replace('#include <dithering_fragment>','#include <dithering_fragment>\nfloat lw=fwidth(vH)*1.2;float c1=abs(fract(vH/25.0-.5)-.5)*25.0;float c2=abs(fract(vH/100.0-.5)-.5)*100.0;float l1=1.0-smoothstep(lw*.5,lw*1.5,c1);float l2=1.0-smoothstep(lw,lw*2.6,c2);gl_FragColor.rgb=mix(gl_FragColor.rgb,gl_FragColor.rgb*.66,max(l1*.4,l2*.85));');};{const P=g.attributes.position.array,N=g.attributes.normal.array,Cc=g.attributes.color.array,BK=64;/* (draw calls) 64 x 64 cells (2.56 km) per terrain block, was 32: a quarter as many draws for a few thousand more triangles */for(let r0=0;r0<m-1;r0+=BK)for(let c0=0;c0<n-1;c0+=BK){const r1=Math.min(m-1,r0+BK),c1=Math.min(n-1,c0+BK),w=c1-c0+1,hh=r1-r0+1,p=new Float32Array(w*hh*3),nn=new Float32Array(w*hh*3),cc=new Float32Array(w*hh*3),ix=[];for(let r=r0;r<=r1;r++)for(let c=c0;c<=c1;c++){const a=(r*n+c)*3,b=((r-r0)*w+(c-c0))*3;for(let k=0;k<3;k++){p[b+k]=P[a+k];nn[b+k]=N[a+k];cc[b+k]=Cc[a+k];}}for(let r=0;r+1<hh;r++)for(let c=0;c+1<w;c++){const A=r*w+c,B=A+1,D=A+w,C=D+1;ix.push(A,C,B,A,D,C);}const bg=new T.BufferGeometry();bg.setAttribute('position',new T.BufferAttribute(p,3));bg.setAttribute('normal',new T.BufferAttribute(nn,3));bg.setAttribute('color',new T.BufferAttribute(cc,3));bg.setIndex(ix);bg.computeBoundingSphere();const tm=new T.Mesh(bg,tmat);tm.name='dem';tm.receiveShadow=true;sc.add(tm);}g.dispose();}}
  // static city-wide layers: streets, parks, water, mapped trees, landmarks
  // (build speed) their geometry depends only on the map data, so it is made on the first build and kept in SG; a later rebuild (graphics level, photo textures arriving) only puts the new materials on it
  const GR=green(),SG1=!SG;if(SG1)SG={conns:[],L:[]};const conns=SG.conns,pv=[],rp=[],rp2=[],gp=[],wp=[],bgp=[],pvA=[],rpA=[];
  // street frame for the road and pavement shaders (see ribbon): code = pavement kind x100 + half width (+50 when the inner edge meets the other direction). Pavement kind (our choice by street class and place): 0 basalt slabs (main streets in the centre), 1 pink tuff tiles (side streets in the centre), 2 grey concrete tiles (main streets elsewhere), 3 cast concrete panels (side streets elsewhere)
  const plen=p=>{let l=0;for(let i=1;i<p.length;i++)l+=Math.hypot(p[i][0]-p[i-1][0],p[i][1]-p[i-1][1]);return l;},pkOf=r=>{const m=r.p[r.p.length>>1],cen=Math.hypot(m[0]-15334,m[1]+9600)<1300;return cen?(r.c<=1?0:1):(r.c<=1?2:3);},sfr=(r,w,L,a)=>({a,c:pkOf(r)*100+w/2+((r.tw>=0||r.pr>0)?50:0),L}),J0=a=>a.push(0,0,-1,0,0,0,-1,0,0,0,-1,0);
  if(SG1){
  // bridges named as such in the street data (Kievyan, Victory, Davtashen, Erebuni-Yerevan...): the deck runs straight from one end of the mapped bridge to the other
  if(DEM&&!BRH){BRH=new Map();BRG=[];roads.forEach(r=>{const nm=D.names[D.nameOf[r.k]]||'';if(!/կամուրջ|bridge/i.test(nm)||r.L<40)return;const p=r.p,hw=r.w/2+4,za=HT(p[0][0],p[0][1]),zb=HT(p[p.length-1][0],p[p.length-1][1]);let acc=0;
      for(let i=0;i+1<p.length;i++){const P=p[i],Q=p[i+1],l=Math.hypot(Q[0]-P[0],Q[1]-P[1]);if(l<.5)continue;const ux=(Q[0]-P[0])/l,uy=(Q[1]-P[1])/l,pts=[];
        for(let d=0;d<=l;d+=4){const x=P[0]+ux*d,y=P[1]+uy*d,z=za+(zb-za)*(acc+d)/r.L;if(z<HT(x,y)+.3)continue;pts.push([x,y,z]);for(let o=-hw-2;o<=hw+2;o+=4){const key=Math.round((x-uy*o)/8)*100003+Math.round((y+ux*o)/8),v=BRH.get(key);if(v===undefined||z>v[0])BRH.set(key,[z,ux,uy]);}}
        acc+=l;if(pts.length>3)BRG.push({ux,uy,hw,pts,name:nm,len:pts.length*4});}});}
  if(BRG)BRG.forEach(b=>{const e=b.hw-.2,nx=-b.uy,ny=b.ux,Q=(x1,y1,x2,y2,z0a,z1a,z0b,z1b)=>bgp.push(x1,y1,z0a,x2,y2,z0b,x2,y2,z1b,x1,y1,z0a,x2,y2,z1b,x1,y1,z1a);
    for(let i=0;i+1<b.pts.length;i++){const p=b.pts[i],q=b.pts[i+1];if(Math.hypot(q[0]-p[0],q[1]-p[1])>5)continue;[-1,1].forEach(sg=>{const ox=nx*e*sg,oy=ny*e*sg;Q(p[0]+ox,p[1]+oy,q[0]+ox,q[1]+oy,p[2]-2,p[2]+1.1,q[2]-2,q[2]+1.1);});
      Q(p[0]-nx*e,p[1]-ny*e,p[0]+nx*e,p[1]+ny*e,p[2]-2,p[2]-2,q[2]-2,q[2]-2);bgp.push(p[0]-nx*e,p[1]-ny*e,p[2]-2,q[0]+nx*e,q[1]+ny*e,q[2]-2,q[0]-nx*e,q[1]-ny*e,q[2]-2);
      if(i%11===5){const g=HT(p[0],p[1]);if(p[2]-g>7){const w2=e*.7,t=1.5,C=[[-w2,-t],[w2,-t],[w2,t],[-w2,t]].map(k=>[p[0]+nx*k[0]+b.ux*k[1],p[1]+ny*k[0]+b.uy*k[1]]);for(let k=0;k<4;k++){const a=C[k],c2=C[(k+1)%4];Q(a[0],a[1],c2[0],c2[1],g-2,p[2]-2,g-2,p[2]-2);}}}}});
  const disc=(pos,x,y,rad,z,X,tx,ty,d)=>{const hw=rad>3?9:4,zc=z+LZ+Math.max(RL(x,y,1,0,hw,1),RL(x,y,0,1,hw,1)),F=(u,v)=>X.a.push((u-x)*-ty+(v-y)*tx,d+(u-x)*tx+(v-y)*ty,X.c,X.L);for(let k=0;k<8;k++){const a=k/8*6.2832,b=(k+1)/8*6.2832,x1=x+Math.cos(a)*rad,y1=y+Math.sin(a)*rad,x2=x+Math.cos(b)*rad,y2=y+Math.sin(b)*rad;pos.push(x,y,zc,x1,y1,zc,x2,y2,zc);F(x,y);F(x1,y1);F(x2,y2);}},
    tan=(p,i)=>{const a=p[Math.max(0,i-1)],b=p[Math.min(p.length-1,i+1)],dx=b[0]-a[0],dy=b[1]-a[1],l=Math.hypot(dx,dy)||1;return [dx/l,dy/l];};
  roads.forEach(r=>{const w=r.w,n=r.p.length,L=plen(r.p),Xp=sfr(r,w,L,pvA),Xr=sfr(r,w,L,rpA);ribbon(pv,r.p,w+7,-.2,9,Xp);ribbon(rp,r.p,w,.06,9,Xr);let cu=0;
    r.p.forEach((q,i)=>{if(i)cu+=Math.hypot(q[0]-r.p[i-1][0],q[1]-r.p[i-1][1]);const end=i===0||i===n-1;if(!end){const a=r.p[i-1],b=r.p[i+1],d=Math.abs(Math.atan2(b[1]-q[1],b[0]-q[0])-Math.atan2(q[1]-a[1],q[0]-a[0]));if(Math.min(d,6.2832-d)<.2)return;}const t=tan(r.p,i);disc(rp,q[0],q[1],w/2,.06,Xr,t[0],t[1],cu);if(end)disc(pv,q[0],q[1],(w+7)/2,-.2,Xp,t[0],t[1],cu);});});
  
  // Republic Square: traffic circles the oval. The street data has only the two long sides of the ring, so the two curved ends are added here from OpenStreetMap's roundabout (extract of 4 Dec 2026), and no automatic join may cut across the oval.
  const RSQ={x:15334.2,y:-9594.3,ux:.673,uy:-.74,a:52,b:17.5},inRsq=q=>{const dx=q[0]-RSQ.x,dy=q[1]-RSQ.y,u=(dx*RSQ.ux+dy*RSQ.uy)/(RSQ.a+4),v=(dx*RSQ.uy-dy*RSQ.ux)/(RSQ.b+4);return u*u+v*v<1;};
  {const near=(k,i,x,y)=>{const r=roads[k];if(!r)return false;const q=r.p[i<0?r.p.length-1:0];return Math.hypot(q[0]-15300-x,q[1]+9600-y)<12;};
    if(near(5113,0,80,-6)&&near(5113,-1,22,55)&&near(6120,0,-6,14)&&near(6120,-1,43,-40))[[6120,[[22,55],[17,59],[13,61],[4,59],[-4,56],[-10,51],[-13,45],[-16,37],[-16,28],[-13,22],[-6,14]]],[5113,[[43,-40],[47,-44],[54,-46],[61,-47],[69,-45],[77,-41],[81,-37],[86,-29],[88,-21],[86,-15],[84,-9],[80,-6]]]].forEach(a=>{
      const r=roads[a[0]],raw=a[1].map(q=>[q[0]+15300,q[1]-9600]),pts=[];for(let i=0;i+1<raw.length;i++){const A=raw[i],B=raw[i+1],n=Math.max(1,Math.ceil(Math.hypot(B[0]-A[0],B[1]-A[1])/5));for(let s=0;s<n;s++)pts.push([A[0]+(B[0]-A[0])*s/n,A[1]+(B[1]-A[1])*s/n]);}pts.push(raw[raw.length-1]);
      const w=r.w,c=[0];for(let s=1;s<pts.length;s++)c.push(c[s-1]+Math.hypot(pts[s][0]-pts[s-1][0],pts[s][1]-pts[s-1][1]));const L=c[c.length-1],Xp=sfr(r,w,L,pvA),Xr=sfr(r,w,L,rpA);ribbon(pv,pts,w+7,-.2,9,Xp);ribbon(rp,pts,w,.06,9,Xr);for(let s=1;s<pts.length-1;s++){const t=tan(pts,s);disc(rp,pts[s][0],pts[s][1],w/2,.06,Xr,t[0],t[1],c[s]);}conns.push({cum:{p:pts,c,L:c[c.length-1]},r,x:pts[0][0],y:pts[0][1]});});}
  // where street ends meet, join them with a patch of asphalt and pavement (the street data stops at each junction's edge)
  {const E=[];roads.forEach(r=>{const w=r.w,n=r.p.length;[[r.p[0],r.p[1]],[r.p[n-1],r.p[n-2]]].forEach(q=>{const dx=q[0][0]-q[1][0],dy=q[0][1]-q[1][1],l=Math.hypot(dx,dy)||1;E.push({x:q[0][0],y:q[0][1],nx:-dy/l,ny:dx/l,w,r,s:q[0]===r.p[0]});});});
    const CS=20,cell={},par=E.map((_,i)=>i),find=i=>{while(par[i]!==i)i=par[i]=par[par[i]];return i;};E.forEach((e,i)=>{const k=Math.floor(e.x/CS)+','+Math.floor(e.y/CS);(cell[k]||(cell[k]=[])).push(i);});
    E.forEach((e,i)=>{const gx=Math.floor(e.x/CS),gy=Math.floor(e.y/CS);for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++)(cell[(gx+a)+','+(gy+c)]||[]).forEach(o=>{if(o>i&&Math.hypot(E[o].x-e.x,E[o].y-e.y)<CS)par[find(o)]=find(i);});});
    const grp={};E.forEach((e,i)=>{const f=find(i);(grp[f]||(grp[f]=[])).push(e);});const cr=(o,a,b)=>(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0]);
    for(const f in grp){const g=grp[f];if(g.length<2)continue;const pts=[];let x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;g.forEach(e=>{pts.push([e.x+e.nx*e.w/2,e.y+e.ny*e.w/2],[e.x-e.nx*e.w/2,e.y-e.ny*e.w/2]);x0=Math.min(x0,e.x);x1=Math.max(x1,e.x);y0=Math.min(y0,e.y);y1=Math.max(y1,e.y);});if(x1-x0>70||y1-y0>70)continue;
      pts.sort((u,v)=>u[0]-v[0]||u[1]-v[1]);const lo=[],up=[];pts.forEach(q=>{while(lo.length>1&&cr(lo[lo.length-2],lo[lo.length-1],q)<=0)lo.pop();lo.push(q);});pts.slice().reverse().forEach(q=>{while(up.length>1&&cr(up[up.length-2],up[up.length-1],q)<=0)up.pop();up.push(q);});
      const H=lo.slice(0,-1).concat(up.slice(0,-1));if(H.length<3)continue;const cx=H.reduce((a,q)=>a+q[0],0)/H.length,cy=H.reduce((a,q)=>a+q[1],0)/H.length;
      for(let i=0;i<H.length;i++){const a=H[i],b=H[(i+1)%H.length];rp.push(cx,cy,.06+LVZ(cx,cy),a[0],a[1],.06+LVZ(a[0],a[1]),b[0],b[1],.06+LVZ(b[0],b[1]));J0(rpA);const ex=q=>{const d=Math.hypot(q[0]-cx,q[1]-cy)||1;return [q[0]+(q[0]-cx)/d*3.5,q[1]+(q[1]-cy)/d*3.5];},a2=ex(a),b2=ex(b);pv.push(cx,cy,-.2+LVZ(cx,cy),a2[0],a2[1],-.2+LVZ(a2[0],a2[1]),b2[0],b2[1],-.2+LVZ(b2[0],b2[1]));J0(pvA);}}
    // wide junctions and squares: the street data stops at the junction's edge and the ends are too far apart for one patch. Join each street end to the nearest ends that face it with a curved piece of street (generated; the data has no geometry inside a junction).
    {const okG={};for(const f in grp){const g=grp[f];let x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;g.forEach(e=>{x0=Math.min(x0,e.x);x1=Math.max(x1,e.x);y0=Math.min(y0,e.y);y1=Math.max(y1,e.y);});okG[f]=g.length>1&&x1-x0<=70&&y1-y0<=70;}
      // (build speed) the same cells under number keys: this search looks at 225 cells per street end, and string keys made it slow
      const cN=new Map();for(const k in cell){const q=k.split(',');cN.set(+q[0]*100003+(+q[1]),cell[k]);}
      const done=new Set(),RR=130,span=Math.ceil(RR/CS);let gapN=0;
      E.forEach((e,i)=>{const dx=e.ny,dy=-e.nx,gx=Math.floor(e.x/CS),gy=Math.floor(e.y/CS),c=[];
        for(let a=-span;a<=span;a++)for(let b2=-span;b2<=span;b2++)(cN.get((gx+a)*100003+gy+b2)||[]).forEach(j=>{if(j===i)return;const o=E[j];if(o.r===e.r)return;const vx=o.x-e.x,vy=o.y-e.y,d=Math.hypot(vx,vy);if(d<1||d>RR)return;if((vx*dx+vy*dy)/d<.25||(-vx*o.ny+vy*o.nx)/d<.25)return;c.push([d,j]);});
        if(!c.length)return;c.sort((u,v)=>u[0]-v[0]);const lim=Math.max(30,c[0][0]*1.7);
        c.slice(0,3).forEach(q=>{if(q[0]>lim)return;const j=q[1],o=E[j],key=i<j?i+'_'+j:j+'_'+i;if(done.has(key))return;done.add(key);if(find(i)===find(j)&&okG[find(i)])return;
          const L=q[0],k=L*.36,ax=e.x+dx*k,ay=e.y+dy*k,bx=o.x+o.ny*k,by=o.y-o.nx*k,n=Math.max(2,Math.ceil(L/8)),pts=[],w=(e.w+o.w)/2;
          for(let s=0;s<=n;s++){const u=s/n,m=1-u;pts.push([m*m*m*e.x+3*m*m*u*ax+3*m*u*u*bx+u*u*u*o.x,m*m*m*e.y+3*m*m*u*ay+3*m*u*u*by+u*u*u*o.y]);}
          if(pts.some(inRsq))return;
          const Lc=plen(pts),Xp=sfr(e.r,w,Lc,pvA),Xr=sfr(e.r,w,Lc,rpA);Xp.c=Xr.c=Xr.c%100>=50?Xr.c-50:Xr.c;ribbon(pv,pts,w+7,-.2,9,Xp);ribbon(rp,pts,w,.06,9,Xr);if(e.s!==o.s){const pp=e.s?pts.slice().reverse():pts,c=[0];for(let s=1;s<pp.length;s++)c.push(c[s-1]+Math.hypot(pp[s][0]-pp[s-1][0],pp[s][1]-pp[s-1][1]));conns.push({cum:{p:pp,c,L:c[c.length-1]},r:e.s?o.r:e.r,x:pp[0][0],y:pp[0][1]});}{let cu=0;for(let s=1;s<n;s++){cu+=Math.hypot(pts[s][0]-pts[s-1][0],pts[s][1]-pts[s-1][1]);const t=tan(pts,s);disc(rp,pts[s][0],pts[s][1],w/2,.06,Xr,t[0],t[1],cu);}}gapN++;});});window.__gapN=gapN;}}
  const kp=[],pdp=[],QP2=a=>{const q=[];for(let i=0;i<a.length;i+=2)q.push([a[i],-a[i+1]]);return q;};(GN.k||[]).forEach(a=>{try{flatTris(kp,QP2(a),-.1);}catch(e){}});(GN.pd||[]).forEach(a=>{try{flatTris(pdp,QP2(a),-.08);}catch(e){}});
  GR.g.forEach(p=>{try{flatTris(gp,p,-.2);}catch(e){}});GR.w.forEach(p=>{try{flatTris(wp,p,-.14);}catch(e){}});GR.r.forEach(r=>ribbon(wp,r.p,r.w,-.14));
  // static layers are cut into 900 m chunks so that only what the camera sees is drawn
  // (draw calls) X: extra indexed pieces of the same layer (asphalt fill and median strips from roadStatics, same material, same street frame) go into the chunk's mesh too: one draw per chunk instead of three. Returns the pieces it could not take.
  // (draw calls) layers with few triangles (side-street asphalt, lots, water, construction plots and fences, bridges) are cut into 1.8 km chunks instead of 900 m: about half as many draws, a few thousand more triangles drawn
  const CZ={asp2:1800,lot:1800,water:1800,dirt:1800,fence:1800,cor:1800};
  // (fastload, build speed) two passes into exact (64-bit) typed arrays instead of pushing value by value; buckets keyed by number, in the same first-seen order
  const chunk=(pos,mk,A,X)=>{const bk=new Map(),left=[],cs=CZ[mk]||900,nt=pos.length/9,tb=new Array(nt);for(let i=0,t=0;t<nt;i+=9,t++){const k=Math.floor(pos[i]/cs)*100003+Math.floor(pos[i+1]/cs);let a=bk.get(k);if(!a)bk.set(k,a={n:0,o:0,p:null,a:null});a.n++;tb[t]=a;}
    for(const a of bk.values()){a.p=new Float64Array(a.n*9);if(A)a.a=new Float64Array(a.n*12);}
    for(let t=0;t<nt;t++){const a=tb[t],o=a.o++,i=t*9,j=t*12;for(let q=0;q<9;q++)a.p[o*9+q]=pos[i+q];if(A)for(let q=0;q<12;q++)a.a[o*12+q]=A[j+q];}
    (X||[]).forEach(x=>{if(!A||!x.a||!x.p.length){left.push(x);return;}const k=Math.floor(x.p[0]/900)*100003+Math.floor(x.p[1]/900);let a=bk.get(k);if(!a)bk.set(k,a={p:[],a:[]});(a.x||(a.x=[])).push(x);});
    for(const b of bk.values()){let g;if(!b.x)g=geoOf(b.p,null,b.a);else{const n0=b.p.length/3;let nv=n0,ni=n0;b.x.forEach(x=>{nv+=x.p.length/3;ni+=x.i.length;});const P=new Float32Array(nv*3),Q=new Float32Array(nv*4),I=new Uint32Array(ni);P.set(b.p);Q.set(b.a);for(let i=0;i<n0;i++)I[i]=i;let v=n0,o=n0;
      b.x.forEach(x=>{P.set(x.p,v*3);Q.set(x.a,v*4);for(let i=0;i<x.i.length;i++)I[o+i]=x.i[i]+v;v+=x.p.length/3;o+=x.i.length;});g=new T.BufferGeometry();g.setAttribute('position',new T.BufferAttribute(P,3));g.setIndex(new T.BufferAttribute(I,1));g.setAttribute('rq',new T.BufferAttribute(packRq(Q),4));fastN(g);lean(g);}
      g.userData.keep=1;SG.L.push([g,mk,1,0,0]);}return left;};
  // construction plots mapped in OpenStreetMap: bare earth and a site fence
  const dp=[],fp=[];if(CONS)CONS.s.forEach(o=>{const P=[];for(let k=0;k<o.p.length;k+=2)P.push([o.p[k],-o.p[k+1]]);try{flatTris(dp,P,.045);}catch(e){}for(let i=0;i<P.length;i++){const a=P[i],b=P[(i+1)%P.length],za=hz(a[0],a[1]),zb2=hz(b[0],b[1]);fp.push(a[0],a[1],za,b[0],b[1],zb2,b[0],b[1],zb2+2.2,a[0],a[1],za,b[0],b[1],zb2+2.2,a[0],a[1],za+2.2);}});
  if(pvA.length*3!==pv.length*4||rpA.length*3!==rp.length*4)console.warn('street frame mismatch',pv.length,pvA.length,rp.length,rpA.length);
  const R0x=roadStatics(),aspX=R0x.fill.concat(R0x.ms);let aspL=aspX;
  [[pv,'pave',pvA],[rp,'asp',rpA],[kp,'asp2'],[pdp,'lot'],[gp,'grass'],[wp,'water'],[dp,'dirt'],[fp,'fence'],[bgp,'cor']].forEach(a=>{if(a[0].length){const l=chunk(a[0],a[1],a[2]&&a[2].length*3===a[0].length*4?a[2]:null,a[1]==='asp'?aspX:null);if(a[1]==='asp')aspL=l;}a[0].length=0;if(a[2])a[2].length=0;});
  // streets as real roads: kerbstones, lane lines, zebra crossings, bus shelters (hidden from far away) and retaining walls where a street stands above the slope
  {const R0=roadStatics(),add=(arrs,mk,lit,sh,lod)=>arrs.forEach(a=>{const g=new T.BufferGeometry();g.setAttribute('position',new T.BufferAttribute(a.p,3));g.setIndex(new T.BufferAttribute(a.i,1));if(a.a)g.setAttribute('rq',new T.BufferAttribute(packRq(a.a),4));if(lit)fastN(g);lean(g);g.userData.keep=1;SG.L.push([g,mk,lit,sh,lod]);});
    // (draw calls) addM: retaining walls, banks and tram tracks (few triangles, no fading out) are joined from 900 m blocks into 1.8 km blocks before they become meshes
    const mergeIx=L=>{let nv=0,ni=0;const ra=L.every(a=>a.a);L.forEach(a=>{nv+=a.p.length/3;ni+=a.i.length;});const P=new Float32Array(nv*3),I=new Uint32Array(ni),Q=ra?new Float32Array(nv*4):null;let v=0,o=0;L.forEach(a=>{P.set(a.p,v*3);if(Q)Q.set(a.a,v*4);for(let i=0;i<a.i.length;i++)I[o+i]=a.i[i]+v;v+=a.p.length/3;o+=a.i.length;});return {p:P,i:I,a:Q};},
    addM=(arrs,mk,lit,sh,lod)=>{const B={};arrs.forEach(a=>{if(!a.p.length)return;const k=Math.floor(a.p[0]/1800)+','+Math.floor(a.p[1]/1800)+(a.a?'r':'');(B[k]||(B[k]=[])).push(a);});add(Object.values(B).map(L=>L.length===1?L[0]:mergeIx(L)),mk,lit,sh,lod);};
    add(R0.kerb,'kerb',1,0,1);add(R0.mark,'mark',0,0,1);add(aspL,'asp',1,0,0);addM(R0.mt,'trk',1,0,0);add(R0.fp,'path',1,0,1);addM(R0.wall,'wall',1,0,0);addM(R0.bank,'bank',1,0,0);add(R0.bsd,'dark',1,1,1);add(R0.bsg,'gls',1,0,1);add(R0.bss,'sign',0,0,1);SG.R0={lamp:R0.lamp,stat:R0.stat};RS=null;}}
  // the kept layers get this build's materials (same meshes, same order as before)
  const lodM=[],lampC=[];let lodV=true;SG.L.forEach(q=>{const m=new T.Mesh(q[0],M[q[1]]);m.receiveShadow=!!q[2];m.castShadow=!!q[3];sc.add(m);if(q[4])lodM.push(m);});
  {const R0=SG.R0;
    // street lamps: one instanced set per 900 m block, lit at dusk and night with a pool of light on the ground
    const pg=new T.CylinderGeometry(.08,.12,8,5).rotateX(Math.PI/2).translate(0,0,4),hg=new T.BoxGeometry(.45,1.7,.18).translate(0,.95,8),hm=nearFade(new T.MeshBasicMaterial({color:eve?'#ffe2b0':'#c9c9cf'})),cg=new T.CircleGeometry(9,16).translate(0,2.2,.6),cm=new T.MeshBasicMaterial({map:(()=>{const x=ctex(64,64,(g,w,h)=>{const gr=g.createRadialGradient(32,32,2,32,32,32);gr.addColorStop(0,'#ffcf8a');gr.addColorStop(.5,'#5a3a18');gr.addColorStop(1,'#000');g.fillStyle=gr;g.fillRect(0,0,w,h);});x.wrapS=x.wrapT=T.ClampToEdgeWrapping;return x;})(),transparent:true,opacity:0,blending:T.AdditiveBlending,depthWrite:false,fog:false});
    // (draw calls) pole and head of a lamp in one instanced mesh (one draw per block instead of two): geometry lg = pole + head with lh = 1 on the head; material lmM = the pole material (as M.dark) that draws the head unlit in the head colour hm.color, as the head's own plain material did.
    // The block keeps three slots (m[0] and m[1] are the same mesh) so the street props and the visibility code work as before.
    const lg=(()=>{const g=new T.BufferGeometry(),na=pg.attributes.position.count,nb=hg.attributes.position.count;['position','normal','uv'].forEach(k=>{const A=pg.attributes[k],B=hg.attributes[k],o=new Float32Array((na+nb)*A.itemSize);o.set(A.array);o.set(B.array,na*A.itemSize);g.setAttribute(k,new T.BufferAttribute(o,A.itemSize));});const l=new Float32Array(na+nb);l.fill(1,na);g.setAttribute('lh',new T.BufferAttribute(l,1));const I=[];for(const i of pg.index.array)I.push(i);for(const i of hg.index.array)I.push(i+na);g.setIndex(I);return g;})(),
      lmM=nearFade(new T.MeshStandardMaterial({color:'#22222a',roughness:.6}));
    {const pb=lmM.onBeforeCompile,pk=lmM.customProgramCacheKey;lmM.onBeforeCompile=function(sh,r){pb.call(this,sh,r);sh.uniforms.lhC={value:hm.color};sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nattribute float lh;varying float vLh;').replace('#include <begin_vertex>','#include <begin_vertex>\nvLh=lh;');sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nuniform vec3 lhC;varying float vLh;').replace('#include <tonemapping_fragment>','if(vLh>.5)gl_FragColor=vec4(lhC,opacity);\n#include <tonemapping_fragment>');};lmM.customProgramCacheKey=function(){return pk.call(this)+'lh';};}
    R0.lamp.forEach(a=>{const n=a.length/4,lm=new T.InstancedMesh(lg,lmM,n),ms=[lm,lm];if(cg)ms.push(new T.InstancedMesh(cg,cm,n));let sx=0,sy=0;for(let i=0;i<n;i++){dm.position.set(a[i*4],a[i*4+1],a[i*4+2]);dm.rotation.set(0,0,a[i*4+3]);dm.scale.set(1,1,1);dm.updateMatrix();ms.forEach(m=>m.setMatrixAt(i,dm.matrix));sx+=a[i*4];sy+=a[i*4+1];}// (speed) each block of lamps gets its own bounding sphere (a geometry that shares the buffers), so blocks outside the view are skipped
      {const cx=sx/n,cy=sy/n;let r=0,z0=1e9,z1=-1e9;for(let i=0;i<n;i++){r=Math.max(r,Math.hypot(a[i*4]-cx,a[i*4+1]-cy));z0=Math.min(z0,a[i*4+2]);z1=Math.max(z1,a[i*4+2]);}const bs=new T.Sphere(new T.Vector3(cx,cy,(z0+z1)/2+4),Math.hypot(r+12,(z1-z0)/2+10));
        ms.forEach(m=>{const g=m.geometry,o=new T.BufferGeometry();o.index=g.index;for(const k in g.attributes)o.setAttribute(k,g.attributes[k]);o.boundingSphere=bs;m.geometry=o;});}
      ms.forEach(m=>{m.frustumCulled=true;m.visible=false;sc.add(m);});lampC.push({x:sx/n,y:sy/n,m:ms});});lampC.hm=hm;lampC.cm=cm;}
  // street furniture (track bprops, world3_props.js): detailed lamps near the camera, benches, bins, shelters, pulpulaks, kiosks... in a few merged meshes
  const PRT=typeof prpInit==='function'?(()=>{try{return prpInit(sc,M,lampC,SG.R0.lamp,QLV);}catch(e){console.warn('street props failed',e);return null;}})():null;
  // trees (see trMat / trData above): far layer = one instanced mesh per 900 m block, near layer = the leaf-card trees closest to the camera (one instanced mesh, re-picked as the camera moves)
  const treeCells=[];let treeTick=()=>{};{const D=trData(GR,roads.map(r=>({p:r.p,w:r.w})).concat(conns.map(c=>({p:c.cum.p,w:c.r?c.r.w:7})))),N=D.n,se=trSeason(),lq=QLV<1,col=new Float32Array(3*N),atr=new Float32Array(4*N),mat=new Float32Array(16*N),C=new T.Color(),bk={};
    trTile(M.tree,se);trGrass(M.grass,se,lq);
    for(let i=0;i<N;i++){const s=D.sp[i],L=s===2?1:Math.max(0,Math.min(1,se.L+(D.s2[i]-.5)*.3)),j=D.sd[i]-.5;
      // colour per tree: bare twigs, conifer blue-green, or a green that turns ochre (plane) / yellow (acacia) with the autumn share of this month
      if(s<2&&L<.4)C.setHSL(.08,.1,.6+j*.08);else if(s===2)C.setHSL(.4+j*.04,.3+.06*D.s2[i],.2+j*.05);
      else{const a=Math.max(0,Math.min(1,se.A+(D.s2[i]-.5)*.7)),g=s===0?[.28,.42,.29]:[.23,.46,.35],u=s===0?[.085,.55,.36]:[.13,.7,.44];C.setHSL(g[0]+(u[0]-g[0])*a+j*.03,g[1]+(u[1]-g[1])*a,g[2]+(u[2]-g[2])*a+j*.08+(se.fr?.05:0));}
      col[i*3]=C.r;col[i*3+1]=C.g;col[i*3+2]=C.b;atr[i*4]=s;atr[i*4+1]=D.sd[i];atr[i*4+2]=L;atr[i*4+3]=D.hv[i];
      dm.position.set(D.x[i],D.y[i],HT(D.x[i],D.y[i]));dm.rotation.set(0,0,D.ro[i]);dm.scale.set(D.sc[i],D.sc[i],D.sc[i]);dm.updateMatrix();dm.matrix.toArray(mat,i*16);const k=Math.floor(D.x[i]/900)+','+Math.floor(D.y[i]/900);(bk[k]||(bk[k]=[])).push(i);}
    dm.scale.set(1,1,1);const mkG=(B,ia)=>{const g=new T.BufferGeometry();for(const a in B.attributes)g.setAttribute(a,B.attributes[a]);g.setAttribute('aTr',ia);return g;},cp=(src,i,dst,j,n)=>{for(let k=0;k<n;k++)dst[j*n+k]=src[i*n+k];};
    const FG=trGeo(false,lq),fm=trMat(false,lq,se.L<.4),fd=trDepth(false);
    for(const k in bk){const L=bk[k],n=L.length,ta=new Float32Array(4*n),m=new T.InstancedMesh(mkG(FG,new T.InstancedBufferAttribute(ta,4)),fm,n);m.instanceColor=new T.InstancedBufferAttribute(new Float32Array(3*n),3);let sx=0,sy=0;
      L.forEach((i,j)=>{cp(atr,i,ta,j,4);cp(mat,i,m.instanceMatrix.array,j,16);cp(col,i,m.instanceColor.array,j,3);sx+=D.x[i];sy+=D.y[i];});m.castShadow=true;m.customDepthMaterial=fd;
      // (speed) a bounding sphere round the whole block, so blocks outside the view or the shadow area are not drawn at all (three.js tests it in both passes)
      {const cx=sx/n,cy=sy/n;let r=0,z0=1e9,z1=-1e9;L.forEach(i=>{r=Math.max(r,Math.hypot(D.x[i]-cx,D.y[i]-cy));const z=mat[i*16+14];z0=Math.min(z0,z);z1=Math.max(z1,z);});m.geometry.boundingSphere=new T.Sphere(new T.Vector3(cx,cy,(z0+z1)/2+10),Math.hypot(r+12,(z1-z0)/2+16));m.frustumCulled=true;}
      sc.add(m);treeCells.push({x:sx/n,y:sy/n,m:[m]});}
    const K=[220,340,480,560][QLV]||340,RM=230,nta=new T.InstancedBufferAttribute(new Float32Array(4*K),4).setUsage(T.DynamicDrawUsage),nm=new T.InstancedMesh(mkG(trGeo(true,lq),nta),trMat(true,lq,1),K);
    nm.instanceMatrix.setUsage(T.DynamicDrawUsage);nm.instanceColor=new T.InstancedBufferAttribute(new Float32Array(3*K),3).setUsage(T.DynamicDrawUsage);nm.count=0;nm.castShadow=true;nm.customDepthMaterial=trDepth(true);nm.frustumCulled=false;sc.add(nm);
    const hist=new Uint16Array(48);let lx=1e9,ly=1e9,lt=0;TRN.value.set(0,0,0,14);
    treeTick=()=>{const tv=TRW.value;tv.x=performance.now()/1000%3600;tv.y=J3&&J3.wx==='snow'?1:0;tv.z=WC.dist>=1400?1:0;
      {const tr=Math.max(1500,WC.dist*2.4);for(const c of treeCells)c.m[0].visible=Math.hypot(c.x-WC.x,c.y-WC.y)<tr+650;}
      if(WC.dist>420){if(TRN.value.z){TRN.value.z=0;nm.count=0;lx=1e9;}return;}
      // re-pick the near trees when the camera has moved 6 m (or 1 m after 1.5 s): the radius R holds at most K trees, all of them go to the near mesh
      const cx=cam.position.x,cy=cam.position.y,mv=Math.hypot(cx-lx,cy-ly),now=performance.now();if(mv<6&&!(mv>1&&now-lt>1500))return;lx=cx;ly=cy;lt=now;hist.fill(0);
      for(let i=0;i<N;i++){const dx=D.x[i]-cx,dy=D.y[i]-cy,d2=dx*dx+dy*dy;if(d2<RM*RM)hist[Math.min(47,Math.floor(Math.sqrt(d2)/RM*48))]++;}
      let R=RM,ac=0;for(let b=0;b<48;b++){if(ac+hist[b]>K){R=b*RM/48;break;}ac+=hist[b];}const R2=R*R,ia=nm.instanceMatrix.array,ic=nm.instanceColor.array,it=nta.array;let c=0;
      for(let i=0;i<N&&c<K;i++){const dx=D.x[i]-cx,dy=D.y[i]-cy;if(dx*dx+dy*dy<R2){cp(mat,i,ia,c,16);cp(col,i,ic,c,3);cp(atr,i,it,c,4);c++;}}
      nm.count=c;nm.instanceMatrix.needsUpdate=true;nm.instanceColor.needsUpdate=true;nta.needsUpdate=true;TRN.value.set(cx,cy,R,14);};}
  let L3=null;const hid={};try{if(typeof landmarks3==='function'){L3=landmarks3(T,LK,LM,{eve,night,buildings:buildings(),ht:HT});(L3.hide||[]).forEach(i=>{hid[i]=1;});L3.group.traverse(o=>{const m=o.isMesh&&o.material;if(m&&m.isMeshStandardMaterial&&m.vertexColors&&!m.map&&!m.transparent&&!m.userData.lbk)lmBlocks(m);});L3.group.children.forEach(ch=>{ch.position.z+=HT(ch.position.x,ch.position.y);});
    // every mesh with the landmark stone shader carries its own model height (lmz, see lmBlocks)
    L3.group.traverse(o=>{if(o.isMesh&&o.material.userData.lbk&&!o.geometry.attributes.lmz){const P=o.geometry.attributes.position,z=new Float32Array(P.count);for(let i=0;i<P.count;i++)z[i]=P.getZ(i);o.geometry.setAttribute('lmz',new T.BufferAttribute(z,1));}});
    // (draw calls) landmark clusters: models within 300 m of a cluster's first model (the Republic Square buildings) share materials, so their parts are baked into one mesh per material and shadow setting: 16 draws there become 3. Models, materials and looks stay the same.
    try{const L=L3.group;L.updateMatrixWorld(true);const Li=L.matrixWorld.clone().invert(),G=L.children.filter(g=>g.isGroup&&g.children.length&&g.children.every(c=>c.isMesh&&!c.children.length&&!c.geometry.index)),cl=[];
      G.forEach(g=>{const c=cl.find(c=>Math.hypot(c[0].position.x-g.position.x,c[0].position.y-g.position.y)<300);if(c)c.push(g);else cl.push([g]);});
      cl.forEach(c=>{if(c.length<2)return;const B=new Map();c.forEach(g=>g.children.forEach(m=>{const k=m.material.uuid+(m.castShadow?'S':'')+(m.receiveShadow?'R':'')+Object.keys(m.geometry.attributes).sort().join();if(!B.has(k))B.set(k,[]);B.get(k).push(m);}));
        B.forEach(ms=>{if(ms.length<2)return;const ks=Object.keys(ms[0].geometry.attributes);let n=0;ms.forEach(m=>{n+=m.geometry.attributes.position.count;});const g=new T.BufferGeometry(),A={},mt=new T.Matrix4(),nm=new T.Matrix3(),v=new T.Vector3();ks.forEach(k=>{A[k]=new Float32Array(n*ms[0].geometry.attributes[k].itemSize);});let o=0;
          ms.forEach(m=>{const sg=m.geometry,c0=sg.attributes.position.count;mt.multiplyMatrices(Li,m.matrixWorld);nm.getNormalMatrix(mt);ks.forEach(k=>{const a=sg.attributes[k],it=a.itemSize;for(let i=0;i<c0;i++){if(k==='position'||k==='normal'){v.fromBufferAttribute(a,i);if(k==='position')v.applyMatrix4(mt);else v.applyMatrix3(nm).normalize();A[k][(o+i)*3]=v.x;A[k][(o+i)*3+1]=v.y;A[k][(o+i)*3+2]=v.z;}else for(let q=0;q<it;q++)A[k][(o+i)*it+q]=a.array[i*it+q];}});o+=c0;m.parent.remove(m);sg.dispose();});
          ks.forEach(k=>g.setAttribute(k,new T.BufferAttribute(A[k],ms[0].geometry.attributes[k].itemSize)));g.computeBoundingSphere();const mm=new T.Mesh(g,ms[0].material);mm.castShadow=ms[0].castShadow;mm.receiveShadow=ms[0].receiveShadow;mm.name='landmark cluster';L.add(mm);});});}catch(e){console.warn('landmark merge failed',e);}
    sc.add(L3.group);}}catch(e){L3=null;console.warn('landmark models failed',e);}
  if(L3){const pz=[];for(let k=0;k<24;k++){const a=k/24*6.2832,b=(k+1)/24*6.2832;const E=t=>[15342+Math.cos(t)*125*.741+Math.sin(t)*84*.672,-9597-Math.cos(t)*125*.672+Math.sin(t)*84*.741];triT(pz,[15342,-9597],E(a),E(b),-.15,0);}const pm=new T.Mesh(geoOf(pz),M.lot);pm.receiveShadow=true;sc.add(pm);}
  if(!L3)lmk3d().forEach(o=>{const s=new T.Shape();o.p.forEach((q,k)=>{k?s.lineTo(q[0],q[1]):s.moveTo(q[0],q[1]);});const g=new T.ExtrudeGeometry(s,{depth:o.h,bevelEnabled:false}).translate(0,0,o.p[0][2]),m=new T.Mesh(g,new T.MeshStandardMaterial({color:new T.Color(o.c[0]/255,o.c[1]/255,o.c[2]/255),roughness:.8}));m.castShadow=true;sc.add(m);disp.push(g);});
  // floating markers: numbered pins over the six crossroads (tap one to fly there) and name tags over the famous buildings
  const tagK=Math.min(1,Math.max(.5,innerWidth/innerHeight*1.15)),tag=txt0=>{const txt=txt0.replace(/\s*\(.*?\)/g,'').split(' · ')[0],w=Math.min(512,40+txt.length*15),h=52,tx=ctex(w,h,g=>{g.clearRect(0,0,w,h);g.fillStyle='rgba(21,17,26,.82)';g.beginPath();const r=14;g.moveTo(r,2);g.arcTo(w-2,2,w-2,h-2,r);g.arcTo(w-2,h-2,2,h-2,r);g.arcTo(2,h-2,2,2,r);g.arcTo(2,2,w-2,2,r);g.fill();g.fillStyle='#ffecc8';g.font='600 26px system-ui,sans-serif';g.textAlign='center';g.textBaseline='middle';g.fillText(txt,w/2,h/2+1);});
    tx.wrapS=tx.wrapT=T.ClampToEdgeWrapping;const sp=new T.Sprite(new T.SpriteMaterial({map:tx,sizeAttenuation:false,depthTest:false,fog:false,transparent:true}));sp.scale.set(.03*tagK*w/h,.03*tagK,1);sp.userData.hw=.03*tagK*w/h;sp.renderOrder=9;return sp;};
  // a traffic-light pin over every signalised crossroad, coloured and sized by the hours lost there in this rush (red = the worst tenth)
  const pinM=['#ff4d5e','#ffab3d','#ffe08a'].map(col=>{const tx=ctex(96,96,g=>{g.clearRect(0,0,96,96);g.fillStyle='#15111a';g.beginPath();g.arc(48,48,46,0,7);g.fill();g.fillStyle=col;g.beginPath();g.arc(48,48,38,0,7);g.fill();g.fillStyle='#15111a';g.fillRect(37,18,22,60);[['#ff3040',30],['#ffc530',48],['#35e080',66]].forEach(q=>{g.fillStyle=q[0];g.beginPath();g.arc(48,q[1],6.5,0,7);g.fill();});});tx.wrapS=tx.wrapT=T.ClampToEdgeWrapping;return new T.SpriteMaterial({map:tx,sizeAttenuation:false,depthTest:false,fog:false,transparent:true});});
  const lostOf=j=>(j.lost&&j.lost[per])||0,rank=JX.map((j,i)=>i).sort((a,b)=>lostOf(JX[b])-lostOf(JX[a])),sev=[];rank.forEach((i,r)=>{sev[i]=r<Math.max(6,JX.length*.1)?0:r<JX.length*.4?1:2;});
  const pins=JX.map((j,i)=>{const sp=new T.Sprite(pinM[sev[i]]);sp.scale.set([.06,.046,.036][sev[i]],[.06,.046,.036][sev[i]],1);sp.renderOrder=8-sev[i];sp.position.set(j.c[0],-j.c[1],40+HT(j.c[0],-j.c[1]));sc.add(sp);return sp;}),tags=new T.Group();sc.add(tags);
  (L3&&L3.labels?L3.labels:LKN.map(l=>({n:l.n,x:l.c[0],y:-l.c[1],z:l.z}))).forEach(l=>{const sp=tag(l.n);sp.position.set(l.x,l.y,l.z+HT(l.x,l.y));tags.add(sp);});if(BUSX)BUSX.m.forEach(q=>{const sp=tag('\u24C2 '+q[2]);sp.position.set(q[0],-q[1],26+HT(q[0],-q[1]));tags.add(sp);});
  // city view: name tags over the parks of the real places research (names and positions from OpenStreetMap; see scripts/city_places.js)
  if(window.CITYON&&window.CITYPARKS)CITYPARKS.forEach(q=>{const sp=tag('\u2663 '+q[0]);sp.position.set(q[1],-q[2],22+HT(q[1],-q[2]));tags.add(sp);});
  // city view: the real places of the research. Each one found in OpenStreetMap gets a name tag; the ones with a building outline get that building drawn in its own colour (malls amber, business centres blue, landmarks pink, housing green). Rides of Victory Park and Yerevan Park are small models at their OpenStreetMap positions.
  if(window.CITYON&&window.CITYPLACES){try{
    const GC={m:0xffb23d,o:0x4aa3ff,l:0xff6fa8,h:0x58c878},GS={m:'🛍 ',o:'🏢 ',l:'★ ',h:'🏠 '},BB=buildings(),mats={};
    const mat=c=>mats[c]||(mats[c]=new T.MeshStandardMaterial({color:c,roughness:.55,emissive:c,emissiveIntensity:night?.55:.18,polygonOffset:true,polygonOffsetFactor:-2,polygonOffsetUnits:-2}));
    // Buildings keep their normal look; a real design is added per building only when its shape is known (REAL table below). Facts found 7 Dec: Elite Plaza about 85 m, glass and steel (Wikipedia, Skyscraper Center); Kamar 9 floors, glass and metal beside old tuff; Aram 64 Tower 1 16 floors 57 m, residential. No category colours.
    const REAL={};/* no overlay yet: the flat overlay looked worse than the normal building (Elite Plaza is already a glass tower) */
    CITYPLACES.forEach(q=>{const nm=q[0],x=q[1],y=-q[2],fi=q[3],gk=q[4],rl=REAL[nm];let top=q[5]||0;
      if(rl&&fi>=0&&BB[fi]){const b=BB[fi],P=b.p;let cx=0,cy=0,z0=1e9;P.forEach(v=>{cx+=v[0];cy+=v[1];z0=Math.min(z0,HT(v[0],v[1]));});cx/=P.length;cy/=P.length;
        let rr=0;P.forEach(v=>{rr+=Math.hypot(v[0]-cx,v[1]-cy);});rr=Math.max(3,rr/P.length);const k=1+.35/rr,sh=new T.Shape();
        P.forEach((v,j)=>{const u=cx+(v[0]-cx)*k,w=cy+(v[1]-cy)*k;j?sh.lineTo(u,w):sh.moveTo(u,w);});
        const hh=rl.h,g=new T.ExtrudeGeometry(sh,{depth:hh+.4,bevelEnabled:false});g.translate(0,0,z0-.3);
        const m=new T.Mesh(g,new T.MeshStandardMaterial({color:rl.c,roughness:.25,metalness:.35,polygonOffset:true,polygonOffsetFactor:-2,polygonOffsetUnits:-2}));m.castShadow=true;m.receiveShadow=true;sc.add(m);top=hh;}
      const sp=tag((GS[gk]||'')+nm);sp.position.set(x,y,(top||10)+14+HT(x,y));tags.add(sp);});
  }catch(e){console.warn('city places failed',e);}}
  if(window.CITYON&&window.CITYRIDES){try{
    const rm=(c,r)=>new T.MeshStandardMaterial({color:c,roughness:r==null?.6:r,flatShading:true}),K={red:rm(0xe0405a),blue:rm(0x3f7fe0),yel:rm(0xf4c542),grn:rm(0x4fbf6a),wht:rm(0xeeeeee),gry:rm(0x8a8f99,.8),pur:rm(0xa05ad8)};
    const add=(g,m,x,y,z,rx,ry,rz)=>{const o=new T.Mesh(g,m);o.position.set(x,y,z);if(rx)o.rotation.x=rx;if(ry)o.rotation.y=ry;if(rz)o.rotation.z=rz;o.castShadow=true;return o;};
    const mk={
      big_wheel:()=>{const g=new T.Group(),r=17;g.add(add(new T.TorusGeometry(r,.6,6,28),K.wht,0,0,r+3,Math.PI/2));g.add(add(new T.TorusGeometry(r*.55,.35,6,20),K.blue,0,0,r+3,Math.PI/2));for(let i=0;i<16;i++){const a=i/16*6.2832;g.add(add(new T.BoxGeometry(2,2,2.4),i%2?K.red:K.yel,Math.cos(a)*r,0,r+3+Math.sin(a)*r));}
        [-1,1].forEach(s=>g.add(add(new T.BoxGeometry(1,1,r+6),K.gry,s*3,0,(r+6)/2,0,0,0)));g.rotation.z=0;return g;},
      roller_coaster:()=>{const g=new T.Group();for(let i=0;i<14;i++){const t=i/13,x=(t-.5)*70,z=5+Math.sin(t*9.4)*7+t*3;g.add(add(new T.BoxGeometry(6,2.2,1.2),K.red,x,Math.sin(t*6)*12,z));g.add(add(new T.BoxGeometry(.8,.8,z),K.gry,x,Math.sin(t*6)*12,z/2));}return g;},
      carousel:()=>{const g=new T.Group();g.add(add(new T.CylinderGeometry(6,6,.8,16),K.wht,0,0,.4,Math.PI/2));g.add(add(new T.CylinderGeometry(.6,.6,7,8),K.gry,0,0,4,Math.PI/2));g.add(add(new T.ConeGeometry(7.5,3.5,16),K.red,0,0,9,Math.PI/2));return g;},
      swing_carousel:()=>{const g=new T.Group();g.add(add(new T.CylinderGeometry(.7,.7,16,8),K.gry,0,0,8,Math.PI/2));g.add(add(new T.CylinderGeometry(7,7,.6,16),K.blue,0,0,16,Math.PI/2));return g;},
      pirate_ship:()=>{const g=new T.Group();g.add(add(new T.BoxGeometry(14,4,2.6),K.red,0,0,6));[-1,1].forEach(s=>g.add(add(new T.BoxGeometry(1,1,12),K.gry,0,s*3,6)));return g;},
      drop_tower:()=>{const g=new T.Group();g.add(add(new T.BoxGeometry(2,2,34),K.gry,0,0,17));g.add(add(new T.BoxGeometry(5,5,1.6),K.yel,0,0,22));return g;},
      bumper_car:()=>{const g=new T.Group();g.add(add(new T.BoxGeometry(18,12,.8),K.pur,0,0,.4));for(let i=0;i<5;i++)g.add(add(new T.BoxGeometry(2.4,1.8,1.4),i%2?K.red:K.yel,(i-2)*3,(i%3-1)*3,1.5));return g;},
      amusement_ride:()=>{const g=new T.Group();g.add(add(new T.CylinderGeometry(.6,.6,10,8),K.gry,0,0,5,Math.PI/2));g.add(add(new T.BoxGeometry(14,1.4,1.4),K.grn,0,0,10));return g;},
      playground:()=>{const g=new T.Group();g.add(add(new T.BoxGeometry(8,8,.3),K.yel,0,0,.15));g.add(add(new T.BoxGeometry(2.4,2.4,3.4),K.red,-2,0,1.7));g.add(add(new T.BoxGeometry(5,1.2,.8),K.blue,2,0,2));return g;}};
    const NAMED={big_wheel:1,roller_coaster:1,drop_tower:1,pirate_ship:1};
    CITYRIDES.forEach((q,i)=>{const f=mk[q[1]]||mk.amusement_ride,g=f(),x=q[3],y=-q[4];g.position.set(x,y,HT(x,y));g.rotation.z=(i*2.399)%6.2832;sc.add(g);
      if(q[2]&&NAMED[q[1]]){const sp=tag('🎡 '+q[2]);sp.position.set(x,y,40+HT(x,y));tags.add(sp);}});
  }catch(e){console.warn('city rides failed',e);}}
  // jam heat: streets where the city model is slow glow red to amber (speed as a share of the free-flow speed, for the rule in force)
  let heat=null,heatKey='';const heatM=new T.MeshBasicMaterial({vertexColors:true,transparent:true,opacity:.62,depthWrite:false,side:ds3()});
  function ds3(){return T.DoubleSide;}
  function jamHeat(){const key=scn()+':'+t+':'+per;if(key===heatKey)return;heatKey=key;if(heat){sc.remove(heat);heat.geometry.dispose();heat=null;}const pos=[],col=[],sp=S(scn()).speeds;
    roads.forEach(r=>{const v=digit(sp,r.k,t);if(v<0||v>5)return;const n0=pos.length;ribbon(pos,r.p,r.w*.92,.075,9);const f=v/5,R=1,G=.16+.5*f,B=.2-.1*f;for(let i=n0;i<pos.length;i+=3)col.push(R,G,B);});
    if(!pos.length)return;const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(pos,3));g.setAttribute('color',new T.Float32BufferAttribute(col,3));heat=new T.Mesh(g,heatM);heat.frustumCulled=false;heat.visible=!window.LIFEON;/* the traffic-model jam ribbon is not shown in the life game (it tinted main roads yellow) */heat.renderOrder=1;sc.add(heat);}
  const mt=new T.MeshBasicMaterial({color:eve?'#7d6f9c':'#8f9fbd',fog:false}),snw=new T.MeshBasicMaterial({color:eve?'#f3c9a8':'#ffffff',fog:false}),ararat=new T.Group();
  /* glight: Ararat as a shaded jagged mountain (2 draw calls for both peaks) */ararat.add(glArarat(mt,snw));sc.add(ararat);
  /* glight: painted sky dome for Low (hidden once the photo sky is up) */const glSky=glSkyMesh();sc.add(glSky);
  const clouds=new T.Group();if(!night){const cm=new T.MeshBasicMaterial({color:eve?'#ffd9c2':'#ffffff',fog:false}),cg=new T.SphereGeometry(1,10,8);let s2=3;const rnd=()=>{s2=(s2*1103515245+12345)&0x7fffffff;return s2/0x7fffffff;};for(let c=0;c<10;c++){const g=new T.Group();for(let k=0;k<5;k++){const m=new T.Mesh(cg,cm),r=30+rnd()*34;m.scale.set(r*1.5,r,r*.6);m.position.set(k*38-76+rnd()*14,rnd()*26,rnd()*10);g.add(m);}g.position.set((rnd()-.5)*3600,(rnd()-.5)*3600,330+rnd()*160);clouds.add(g);}}sc.add(clouds);
  // time of day in place, no rebuild: the city keeps its day materials; the hour (lightHr) blends day / dusk / night values (dusk and night lights a little lower, Ke / Kn, because the materials keep their day colours) for sun, sky light,
  // sky dome and background, fog colour, exposure, lit windows, street lamps, clouds and Ararat. litK gives how far into dusk (e), night (n) and lamp time (L).
  const DN=(()=>{const C=c=>new T.Color(c),c3=a=>a.map(C),Ke=.9,Kn=.7,HS=c3(['#a0c4fa','#b0a0e0','#6f83c9']),HG=c3(['#c99a7c','#6e4636','#2a2433']),SC=c3(['#ffd39c','#ff9248','#9db4ff']),TOP=c3(['#3b8ae0','#4b3f8f','#0a0f2e']),HOR=c3(['#d3e3ec','#ffb37a','#2a3170']),GND=c3(['#403c34','#2c231e','#090a10']),
      SB=[C(0).setRGB(9,8,6.5),C(0).setRGB(7,4.4,2.2),C(0).setRGB(1,1.1,1.5)],MK=c3(['#f7f4ee','#c9c4bd']),MT=c3(['#8f9fbd','#7d6f9c']),SN=c3(['#ffffff','#f3c9a8']),CL=c3(['#ffffff','#ffd9c2','#2a2f4a']),LH=c3(['#c9c9cf','#ffe2b0']),LW=c3(['#3d4d63','#ffd9a0']),
      emM=Object.values(M).filter(m=>m&&m.emissiveMap&&m.userData.ei),lm=L3&&L3.mats,cloudM=clouds.children.length?clouds.children[0].children[0].material:null,tc=C(0),tc2=C(0),bgT=sc.userData.bgT=sc.background,bgG=bgT.image.getContext('2d'),
      mix=(a,e,n,o)=>{o.copy(a[0]).lerp(a[1],e);if(a[2])o.lerp(a[2],n);return o;},mx=(d,v,nn,e,n)=>(d*(1-e)+v*e)*(1-n)+nn*n,SKN=['kloofendal_43d_clear_puresky','rosendal_park_sunset_puresky'];
    let cur=-1,last=-99,envT=-1e9,envK='',envW='',filt='',bgK='',FOGA=c3(['#d3e3ec','#ffb37a','#2a3170']),dk=null;const D={lamp:false};
    // the environment light (reflections and soft sky light) is drawn from a tiny sky scene; generator and target are kept for the whole visit and redrawn in place
    if(!ENVX){const es=new T.Scene(),gs=new T.Mesh(new T.SphereGeometry(60,32,16),new T.MeshBasicMaterial({side:T.BackSide,toneMapped:false})),gnd=new T.Mesh(new T.CircleGeometry(59,24),new T.MeshBasicMaterial({toneMapped:false})),sb=new T.Mesh(new T.SphereGeometry(5,12,8),new T.MeshBasicMaterial({toneMapped:false})),tg=new T.Group();
      gs.rotation.x=Math.PI/2;gnd.position.z=-1.5;es.add(gs);es.add(gnd);es.add(sb);es.add(tg);ENVX={es,gs,gnd,sb,tg,ts:null,pm:new T.PMREMGenerator(R3),rt:null,su:{m2:{value:null},mk:{value:0},du:{value:0}}};}
    const X=ENVX;X.gs.material.map=sc.background;X.gs.material.needsUpdate=true;
    // sky dome material: the clear-day and the sunset sky pictures blended by mk (du turns the sunset picture so its sun lines up with the day one)
    const skyM=(tx,k)=>{const m=new T.MeshBasicMaterial({map:tx,color:new T.Color(k,k,k),side:T.BackSide,fog:false,depthWrite:false,transparent:true});m.onBeforeCompile=sh=>{Object.assign(sh.uniforms,X.su);sh.fragmentShader=sh.fragmentShader.replace('#include <map_pars_fragment>','#include <map_pars_fragment>\nuniform sampler2D m2;uniform float mk,du;').replace('#include <map_fragment>','vec4 sampledDiffuseColor=mix(texture2D(map,'+UVM+'),texture2D(m2,'+UVM+'+vec2(du,0.)),mk);diffuseColor*=sampledDiffuseColor;');};m.customProgramCacheKey=()=>'sky2';return m;};
    const envGo=()=>{envK=envW;envT=performance.now();try{if(X.rt){X.pm._setSize(256);X.pm._sceneToCubeUV(X.es,.1,100,X.rt);X.pm._blur(X.rt,0,0,.03);X.pm._applyPMREM(X.rt);X.pm._cleanup(X.rt);}else X.rt=X.pm.fromScene(X.es,.03);}catch(e){if(X.rt)X.rt.dispose();X.rt=X.pm.fromScene(X.es,.03);}R3.setRenderTarget(null);sc.environment=X.rt.texture;};
    const skyIn=()=>{if(dome||QLV<1)return;const tD=skyTex(SKN[0]),tE=skyTex(SKN[1]);if(!tD||!tE)return;const sD=SKYM[SKN[0]],sE=SKYM[SKN[1]];X.su.m2.value=tE;X.su.du.value=(sE.az-sD.az)/(2*Math.PI);
      const dg=new T.Group(),dm2=new T.Mesh(new T.SphereGeometry(8200,32,16),skyM(tD,.9));dm2.rotation.x=Math.PI/2;dm2.renderOrder=-20;dm2.frustumCulled=false;dg.add(dm2);sc.add(dg);dome=dg;dk=dm2.material;
      if(!X.ts){X.ts=new T.Mesh(new T.SphereGeometry(59.5,32,16),skyM(tD,.45));X.ts.material.toneMapped=false;X.ts.rotation.x=Math.PI/2;X.tg.add(X.ts);}X.ts.material.map=tD;
      FOGA=[C(0).setRGB(sD.hz[0]*.45,sD.hz[1]*.45,sD.hz[2]*.45),C(0).setRGB(sE.hz[0]*.32,sE.hz[1]*.32,sE.hz[2]*.32),C('#2a3170')];last=-99;envK='';};
    const apply=h=>{last=h;const k=litK(h),e=k.e,n=k.n,L=k.L;sunAt(h);
      mix(HS,e,n,hemi.color);mix(HG,e,n,hemi.groundColor);hemi.intensity=mx(GLT.hemi,.30*Ke,.24*Kn,e,n)/* glnight: darker night sky light (was .34) so lamp pools, shops and windows carry the night */;mix(SC,e,n,sun.color);sun.intensity=mx(GLT.sun,1.45*Ke,.42*Kn,e,n)/* glnight: moonlight .42 (was .55) */;R3.toneMappingExposure=mx(GLT.ex,1.08,1.3,e,n);
      {const bk=Math.round(e*64)+','+Math.round(n*64);if(bk!==bgK){bgK=bk;const gr=bgG.createLinearGradient(0,0,0,256);gr.addColorStop(0,'#'+mix(TOP,e,n,tc).getHexString());gr.addColorStop(.6,'#'+mix(HOR,e,n,tc).getHexString());gr.addColorStop(1,'#'+tc.getHexString());bgG.fillStyle=gr;bgG.fillRect(0,0,4,256);bgT.needsUpdate=true;}}
      mix(FOGA,e,n,sc.fog.color);if(filt!=='-'){filt='-';cv.style.filter='';}
      // glight: shared light values for the Low sky, Ararat and the haze
      GLS.sd.value.set(sd[0],sd[1],sd[2]);{const c=sun.color,l=Math.max(c.r,c.g,c.b)||1;GLS.sc.value.setRGB(c.r/l,c.g/l,c.b/l);GLS.sk.value=Math.min(1,l*sun.intensity);}mix(TOP,e,n,GLS.top.value);GLS.hor.value.copy(sc.fog.color);GLS.n.value=n;glSky.visible=!dome||n>.02;/* glnight: the painted sky with stars also shows behind the fading photo sky at night (Medium and up) */
      // Low: the painted sky dome covers the whole screen, so the gradient background picture (a full-screen pass of its own) is not drawn; it is still kept for the reflection light (X.gs) and comes back under the photo sky. The weather (life_w.js) still sets a plain grey sky over this.
      sc.background=dome?bgT:null;
      for(const m of emM)m.emissiveIntensity=m.userData.ei*L;D.lamp=L>.01;D.L=L;if(lampC.hm){mix(LH,L,0,lampC.hm.color);lampC.cm.opacity=GLNF.on?0:L*(.3+.25*n);}
      // glnight: lamp level and the late-night share (game rule: lit windows and shops thin out from 21:30, fewest at 00:30-05:00, back by 06:30)
      {const hh=((h%24)+24)%24,s5=(a,b,x)=>{const q=Math.max(0,Math.min(1,(x-a)/(b-a)));return q*q*(3-2*q);};GLNU.glLP.value.x=L;GLNU.glLP.value.y=hh>=12?s5(21.5,24.5,hh):1-s5(5,6.5,hh);}
      if(M.mark)mix(MK,e,0,M.mark.color);mix(MT,e,0,mt.color);mix(SN,e,0,snw.color);/* glight: Ararat fades into the night sky */mt.color.multiplyScalar(1-.8*n);snw.color.multiplyScalar(1-.78*n);if(cloudM)mix(CL,e,n,cloudM.color);clouds.visible=n<.97;
      if(lm){mix(LW,L,0,lm.win.color);lm.win.roughness=.35+.45*L;lm.win.emissiveIntensity=.95*L;lm.glow.emissiveIntensity=.6+.6*L;}
      const az=Math.atan2(sd[1],sd[0]);if(dome){X.su.mk.value=e;dk.color.setScalar(mx(.9,.64,.64,e,0));dk.opacity=1-n;dome.visible=n<.995;dome.rotation.z=az-(SKYM[SKN[0]].az+Math.PI);}
      // environment scene: sky (picture or gradient), dark ground and, without a sky picture or at night, a bright ball for the sun or moon; darker at dusk and night because the day colours stay on the materials
      const kd=mx(1,Ke,Kn,e,n);X.gs.material.color.setScalar(.42*kd*GLT.env);mix(GND,e,n,X.gnd.material.color).multiplyScalar(kd);X.tg.visible=!!dome;if(X.ts){X.ts.material.color.setScalar(mx(.45,.32,.32,e,n)*kd);X.ts.material.opacity=1-n;X.tg.rotation.z=dome?dome.rotation.z:0;}
      mix(SB,e,n,X.sb.material.color).multiplyScalar(kd*(dome?n:1));X.sb.visible=!dome||n>.02;X.sb.scale.setScalar(mx(1,1,.6,e,n));X.sb.position.set(sd[0]*52,sd[1]*52,sd[2]*52);
      envW=Math.round(e*10)+','+Math.round(n*10)+','+Math.round(az/(Math.PI/12))+','+!!dome;tod=n>.5?'night':e>.5?'dusk':'day';if(J3&&J3.scene===sc)J3.tod=tod;D.st={h,e,n,L,dome:!!dome,env:envW};
      // hook for layers drawn on top of the hour's light (weather in life_w.js): called after every light change
      if(J3&&J3.scene===sc&&J3.onLight)try{J3.onLight();}catch(er){}};
    // the light follows the clock; a jump (a nap, a ride, a room) is eased over about a second instead of snapping
    D.tick=dt=>{const th=lightHr();if(cur<0)cur=th;const d=((th-cur)%24+36)%24-12;cur=Math.abs(d)>.02?(cur+d*Math.min(1,dt/600)+24)%24:th;if(Math.abs(((cur-last)%24+36)%24-12)>.004)apply(cur);if(envW!==envK&&performance.now()-envT>1500)envGo();};
    D.snap=h=>{cur=h;apply(h);envGo();};D.skyIn=()=>{skyIn();if(dome)D.snap(cur);};
    skyIn();cur=lightHr();apply(cur);envGo();return D;})();
  // building tiles, streamed around the camera
  const B=buildings();
  // buildings tagged as under construction in OpenStreetMap (4 Dec 2026): drawn part-built, with a turning tower crane on the larger ones. How far each one has got is not in the data: the height shown is generated.
  if(CONS&&!CONS.map){CONS.map={};CONS.b.forEach(e=>{let i=e.i;if(i<0){const P=[];for(let k=0;k<e.p.length;k+=2)P.push([e.p[k],-e.p[k+1]]);i=B.length;B.push({h:e.lv?e.lv*3:15,p:P,c:[200,196,188]});W=null;}CONS.map[i]={tg:e.lv?e.lv*3:Math.max(12,B[i].h),a:e.a,pr:.3+((i*7919)%1000)/1000*.55};});}
  const CM=CONS?CONS.map:{},cranes=[];for(const k in CM){const c=CM[k];if(c.a<400)continue;const b=B[k],q=b.p[0],mx=b.p.reduce((a,v)=>a+v[0],0)/b.p.length,my=b.p.reduce((a,v)=>a+v[1],0)/b.p.length,d=Math.hypot(q[0]-mx,q[1]-my)||1,x=q[0]+(q[0]-mx)/d*4,y=q[1]+(q[1]-my)/d*4;cranes.push({x,y,z:HT(x,y),h:Math.max(24,c.tg+10),ph:(k*37%628)/100,dir:k%2?1:-1});}
  if(CONS)CONS.s.forEach((o,si)=>{let x=0,y=0,n=o.p.length/2;for(let k=0;k<o.p.length;k+=2){x+=o.p[k];y-=o.p[k+1];}x/=n;y/=n;if(n>=4&&si%2===0)cranes.push({x,y,z:HT(x,y),h:34,ph:si,dir:si%4?1:-1});});
  let craneJ=null;if(cranes.length){const n=cranes.length,mast=new T.InstancedMesh(new T.BoxGeometry(1.1,1.1,1).translate(0,0,.5),M.crane,n);craneJ=new T.InstancedMesh(new T.BoxGeometry(34,.8,.9).translate(9,0,0),M.crane,n);cranes.forEach((c,i)=>{dm.position.set(c.x,c.y,c.z);dm.rotation.set(0,0,0);dm.scale.set(1,1,c.h);dm.updateMatrix();mast.setMatrixAt(i,dm.matrix);});dm.scale.set(1,1,1);mast.castShadow=true;craneJ.castShadow=true;[mast,craneJ].forEach(m=>{m.frustumCulled=false;sc.add(m);});}
  let cclock=0;const craneTick=dt=>{if(!craneJ)return;cclock+=dt/1000;cranes.forEach((c,i)=>{dm.position.set(c.x,c.y,c.z+c.h-1.5);dm.rotation.set(0,0,c.ph+cclock*.22*c.dir);dm.scale.set(1,1,1);dm.updateMatrix();craneJ.setMatrixAt(i,dm.matrix);});craneJ.instanceMatrix.needsUpdate=true;};
  const hullOf=P=>{const pts=P.slice().sort((u,v)=>u[0]-v[0]||u[1]-v[1]),cr=(o,a,b)=>(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0]),lo=[],up=[];pts.forEach(q=>{while(lo.length>1&&cr(lo[lo.length-2],lo[lo.length-1],q)<=0)lo.pop();lo.push(q);});pts.slice().reverse().forEach(q=>{while(up.length>1&&cr(up[up.length-2],up[up.length-1],q)<=0)up.pop();up.push(q);});return lo.slice(0,-1).concat(up.slice(0,-1));};
  const inPoly=(x,y,P)=>{let c=false;for(let i=0,j=P.length-1;i<P.length;j=i++){const a=P[i],b=P[j];if((a[1]>y)!==(b[1]>y)&&x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0])c=!c;}return c;};
  const ico=(g=>(g.index?g.toNonIndexed():g).attributes.position.array)(new T.OctahedronGeometry(1,0)),boxP=new T.BoxGeometry(1,1,1).toNonIndexed().attributes.position.array;
  if(W&&!W.rs)W=null;if(!W){W={idx:{},rs:new Set()};const mark=p=>{for(let i=0;i+1<p.length;i++){const a=p[i],b=p[i+1],l=Math.hypot(b[0]-a[0],b[1]-a[1]),n=Math.max(1,Math.ceil(l/6));for(let k=0;k<=n;k++)W.rs.add(Math.round((a[0]+(b[0]-a[0])*k/n)/10)*100003+Math.round((a[1]+(b[1]-a[1])*k/n)/10));}};/* (build speed) number keys, not strings */roads.forEach(r=>mark(r.p));minor.forEach(mark);
    W.road=(x,y)=>{const i=Math.round(x/10),j=Math.round(y/10);for(let a=-1;a<=1;a++)for(let c=-1;c<=1;c++)if(W.rs.has((i+a)*100003+j+c))return true;return false;};B.forEach((b,i)=>{const k=Math.floor(b.p[0][0]/TS)+','+Math.floor(b.p[0][1]/TS);(W.idx[k]||(W.idx[k]=[])).push(i);});}
  const tiles={};
  // (draw calls, dc2) small per-tile parts are drawn as ONE mesh per material for all tiles instead of one per tile: paved lots, bare lots, courtyard trees, corrugated roofs and the less common wall kinds.
  // Same materials, same vertices, so the picture does not change; in the street view at Republic Square on Medium this is about 30 draws fewer in the main pass and about 18 fewer in the shadow pass.
  // A tile keeps these parts as plain geometries in userData.mb (never drawn, never uploaded); tileMerge joins them whenever a tile was added or dropped (TMD), at most every 400 ms while tiles are still arriving,
  // and only the materials that tile has (TMK), so a new tile does not re-upload the rest.
  // The big parts (stone walls wA, plain parts pl, roofs rB, shop floors, balconies, the soft ground shadow ao) stay one mesh per tile, so tiles outside the view are still skipped.
  const TMS={lot:1,dirt:1,tree:1,r4:1,w3:1,w6:1,ws:1,wc:1,net:1},TMM={},tmDrop=t=>{for(const m in t.userData.mb||{}){TMK[m]=1;TMD=1;}};let TMD=0,TMT=0,TMK={};
  function tileMerge(){const t0=performance.now(),K=TMK;TMD=0;TMT=t0;TMK={};for(const m in K){const gs=[];for(const k in tiles){const b=tiles[k].userData.mb;if(b&&b[m])gs.push(b[m]);}let ms=TMM[m];if(!gs.length){if(ms)ms.visible=false;continue;}
      let n=0;const at={};gs.forEach(g=>{n+=g.attributes.position.count;for(const a in g.attributes)if(!at[a])at[a]=g.attributes[a];});const ng=new T.BufferGeometry();
      for(const a in at){const sz=at[a].itemSize,A=new at[a].array.constructor(n*sz);if(a==='color')A.fill(1);let o=0;gs.forEach(g=>{const t=g.attributes[a];if(t)A.set(t.array,o);o+=g.attributes.position.count*sz;});ng.setAttribute(a,new T.BufferAttribute(A,sz,at[a].normalized));}
      lean(ng);if(!ms){ms=TMM[m]=new T.Mesh(ng,M[m]);ms.castShadow=m!=='lot'&&m!=='dirt';ms.receiveShadow=true;sc.add(ms);if(GLNF.on)glNL(M[m]);}else{ms.geometry.dispose();ms.geometry=ng;}ms.visible=true;}
    /* (benchmark aid) time of the last joins in ms */(W.tmm||(W.tmm=[])).push(performance.now()-t0);if(W.tmm.length>64)W.tmm.shift();}
  const MG={w0:'wA',w1:'wA',w2:'wA',w4:'wA',w5:'wA',r0:'rB',r1:'rB',r2:'rB',r3:'rB',r5:'pl',cor:'pl',box:'pl',door:'pl',slab:'pl'};
  // (draw calls) on Low the corrugated roofs (r4) have no photo texture, so they are the same plain material as the other roofs and join the merged roof mesh rB (colour per vertex)
  if(QLV===0)MG.r4='rB';
  // roof edge detail, generated from the footprint (no data): corner point moved d metres out (d<0: in) along the mitre, capped at sharp corners
  const offC=(Q,i,d)=>{const n=Q.length,a=Q[(i+n-1)%n],b=Q[i],c=Q[(i+1)%n],l1=Math.hypot(b[0]-a[0],b[1]-a[1])||1,l2=Math.hypot(c[0]-b[0],c[1]-b[1])||1,n1x=(b[1]-a[1])/l1,n1y=-(b[0]-a[0])/l1,n2x=(c[1]-b[1])/l2,n2y=-(c[0]-b[0])/l2;let mx=n1x+n2x,my=n1y+n2y;const k=1/Math.max(.05,1+n1x*n2x+n1y*n2y);mx*=k;my*=k;const ml=Math.hypot(mx,my);if(ml>2.5){mx*=2.5/ml;my*=2.5/ml;}return [b[0]+mx*d,b[1]+my*d];};
  // a cornice slab band under the roof (h>=9), a parapet with a cap round flat roofs, a thin band over the shop floor of stone buildings. Game rule sizes: parapet 0.55 m (low), 0.8 m, 0.9 m (h>=26); 0.25 m thick; cornice 0.4 m out.
  // Parts go into the existing merged buckets: 'cor' (merged into 'pl', stone trim colour) and 'pl' itself with the building's wall colour per vertex, so draw calls do not change.
  const PCOL={},trimC=new T.Color();
  // stone colour of a building (linear, for vertex colours): its wall type's colour, a little lighter or darker and warmer or cooler per building (game look, tuned by eye); plaster, glass and panel buildings get a matching pale stone for their shop piers
  const FTC={w3:'#e2d3b8',w6:'#bdb9b2',w7:'#c2bbb0',ws:'#f0c9a4',wc:'#c4c0b8'},ftc=new T.Color(),FTN=(wm,sd)=>{ftc.set(/^w[0-57]$/.test(wm)&&!FTC[wm]?WCL[+wm[1]]:FTC[wm]||'#cfc4b2').convertSRGBToLinear();const l=1+(((sd*7919)%1)-.5)*.14,w=((sd*104729)%1)-.5;return [ftc.r*l*(1+w*.08),ftc.g*l,ftc.b*l*(1-w*.1)];};
  function roofTrim(acc,put,pts0,bi,h,zb,base,wm,ar){const Q=[];for(const q of pts0){const p=Q[Q.length-1];if(!p||Math.hypot(q[0]-p[0],q[1]-p[1])>.3)Q.push(q);}if(Q.length>2&&Math.hypot(Q[0][0]-Q[Q.length-1][0],Q[0][1]-Q[Q.length-1][1])<=.3)Q.pop();const n=Q.length;if(n<3)return;
    const A2=Math.abs(ar)/2,C=put('cor'),Z=z=>z+zb,V=(A,x,y,z)=>{A.p.push(x,y,z);A.u.push(0,0);},
      vq=(A,p,q,z0,z1)=>{V(A,p[0],p[1],z0);V(A,q[0],q[1],z0);V(A,q[0],q[1],z1);V(A,p[0],p[1],z0);V(A,q[0],q[1],z1);V(A,p[0],p[1],z1);},
      hq=(A,p,q,r,s,z)=>{V(A,p[0],p[1],z);V(A,q[0],q[1],z);V(A,r[0],r[1],z);V(A,p[0],p[1],z);V(A,r[0],r[1],z);V(A,s[0],s[1],z);};
    let mx=0,my=0;for(const q of pts0){mx+=q[0];my+=q[1];}mx/=pts0.length;my/=pts0.length;
    const pitched=!LMI[bi]&&h<9&&pts0.length<=8&&Math.abs(ar)<900&&inPoly(mx,my,pts0),stone=/^w[0-5]$/.test(wm);
    // cornice: front and underside of a 0.45 m slab band sticking 0.4 m out at the top floor (the material is two-sided, so from above the underside reads as the ledge)
    if(h>=9){const O=[];for(let i=0;i<n;i++)O.push(offC(Q,i,.4));const z0=Z(h-.45),z1=Z(h);for(let i=0;i<n;i++){const j=(i+1)%n;vq(C,O[i],O[j],z0,z1);hq(C,O[i],Q[i],Q[j],O[j],z0);}}
    // band over the shop floor of stone buildings: front and underside, 0.15 m out
    if(base&&stone){const O=[];for(let i=0;i<n;i++)O.push(offC(Q,i,.15));const z0=Z(base-.05),z1=Z(base+.25);for(let i=0;i<n;i++){const j=(i+1)%n;vq(C,O[i],O[j],z0,z1);hq(C,O[i],Q[i],Q[j],O[j],z0);}}
    // parapet on flat roofs (not on pitched house roofs, not on tiny sheds): a face in the wall colour and a cap 5 cm proud of it; no separate inner face (the two-sided outer face shows from inside)
    if(pitched||h<5||A2<40||LMI[bi])return;const P=h>=26?.9:h>=9?.8:.55,I=[];for(let i=0;i<n;i++)I.push(offC(Q,i,-.25));
    let cl=PCOL[wm];if(!cl){trimC.set(wm==='w6'?'#9aa1a6':/^w\d$/.test(wm)?WCL[+wm[1]]:'#cfc4b2').convertSRGBToLinear();cl=PCOL[wm]=[trimC.r,trimC.g,trimC.b];}
    const L=acc.pl||(acc.pl={p:[],u:[],k:[]}),n0=L.p.length/3,E=[];for(let i=0;i<n;i++){const j=(i+1)%n;vq(L,Q[i],Q[j],Z(h),Z(h+P-.12));E.push(offC(Q,i,.05));}for(let v=n0;v<L.p.length/3;v++)L.k.push(cl[0],cl[1],cl[2]);
    for(let i=0;i<n;i++){const j=(i+1)%n;vq(C,E[i],E[j],Z(h+P-.12),Z(h+P));hq(C,E[i],E[j],I[j],I[i],Z(h+P));}}
  function buildTile(k){const list=W.idx[k]||[],acc={},grp=new T.Group(),put=m=>acc[m]||(acc[m]={p:[],u:[]});
    for(const bi of list){if(hid[bi])continue;const b=B[bi],n=b.p.length,cn=CM[bi],h=cn?Math.max(4,cn.tg*cn.pr):b.h;let ar=0;for(let i=0;i<n;i++){const a=b.p[i],c=b.p[(i+1)%n];ar+=a[0]*c[1]-c[0]*a[1];}let zb=0;if(DEM){zb=1e9;for(const q of b.p)zb=Math.min(zb,HT(q[0],q[1]));}const pts=ar<0?b.p.slice().reverse():b.p,wm=cn?'wc':LMI[bi]?'ws':'w'+(h>52?6:h>26&&Math.hypot(b.p[0][0]-15420,b.p[0][1]+9250)>1500?(bi%3?7:bi%6):bi%6),base=(h>=9&&!LMI[bi]&&!cn)?3.5:0;let d=0;
      // per building: seed, stone colour (merged walls and shop piers), and where the picture starts (whole window columns and floors), so neighbours do not repeat the same windows
      const sd=((bi*2654435761)>>>0)/4294967296,tn=FTN(wm,sd),uo=Math.floor(sd*4)*3.5,vo=Math.floor(sd*16)%4*3.2,so=Math.floor(sd*64)%4*7;
      for(let i=0;i<n;i++){const a=pts[i],c=pts[(i+1)%n],l=Math.hypot(c[0]-a[0],c[1]-a[1]);if(l<.05)continue;
        const seg=(m,z0,z1,vs)=>{const A=put(m),sp=m==='shop',US=sp?28:14,o=sp?so:uo,ov=vs===12.8?vo:0,u0=(d+o)/US,u1=(d+l+o)/US,v0=(z0+ov)/vs,v1=(z1+ov)/vs;A.p.push(a[0],a[1],z0+zb,c[0],c[1],z0+zb,c[0],c[1],z1+zb,a[0],a[1],z0+zb,c[0],c[1],z1+zb,a[0],a[1],z1+zb);A.u.push(u0,v0,u1,v0,u1,v1,u0,v0,u1,v1,u0,v1);const f=A.f||(A.f=[]);f.push(z0,h,sd,z0,h,sd,z1,h,sd,z0,h,sd,z1,h,sd,z1,h,sd);if(sp||/^w[0-5]$/.test(m)){const K=A.k||(A.k=[]);for(let q=0;q<6;q++)K.push(tn[0],tn[1],tn[2]);}};
        if(base){seg('shop',0,base,3.5);seg(wm,base,h,12.8);/* glnight: shop front for the light map */(grp.userData.shp||(grp.userData.shp=[])).push(a[0],a[1],c[0],c[1],zb);}else if(cn&&h>9){seg('wc',0,h-6,12.8);seg('net',h-6,h+1.2,6);}else seg(wm,0,h,12.8);if(!cn&&h>=5){const O=put('ao'),ox=(c[1]-a[1])/l,oy=-(c[0]-a[0])/l,z0=zb+LZ+.2,g=2.8,k=h>=9?.34:.24,V=(x,y,z,al)=>{O.p.push(x,y,z);(O.c||(O.c=[])).push(.08,.05,.1,al);};
          V(a[0],a[1],z0,k);V(c[0],c[1],z0,k);V(c[0]+ox*g,c[1]+oy*g,z0,0);V(a[0],a[1],z0,k);V(c[0]+ox*g,c[1]+oy*g,z0,0);V(a[0]+ox*g,a[1]+oy*g,z0,0);
          const e=.06,wh=Math.min(3.2,h*.4);V(a[0]+ox*e,a[1]+oy*e,z0,k);V(c[0]+ox*e,c[1]+oy*e,z0,k);V(c[0]+ox*e,c[1]+oy*e,z0+wh,0);V(a[0]+ox*e,a[1]+oy*e,z0,k);V(c[0]+ox*e,c[1]+oy*e,z0+wh,0);V(a[0]+ox*e,a[1]+oy*e,z0+wh,0);for(let q=0;q<12;q++)O.u.push(0,0);}
        d+=l;}
      if(!cn)roofTrim(acc,put,pts,bi,h,zb,base,wm,ar);
      if(QLV>0&&!cn&&!LMI[bi]&&h>=5){const F=(A,x0,y0,ux,uy,ox,oy,v,uv)=>{for(const i of [0,1,2,0,2,3]){const q=v[i];A.p.push(x0+ux*q[0]+ox*q[1],y0+uy*q[0]+oy*q[1],q[2]);A.u.push(uv?uv[i][0]:0,uv?uv[i][1]:0);}},
          BX=(m,x0,y0,ux,uy,ox,oy,s0,s1,o0,o1,z0,z1,tex)=>{const A=put(m),v0=(z0-zb)/3.2,v1=(z1-zb)/3.2,U=u=>(tex-1+u)/4;F(A,x0,y0,ux,uy,ox,oy,[[s0,o1,z0],[s1,o1,z0],[s1,o1,z1],[s0,o1,z1]],tex&&[[U(0),v0],[U(1),v0],[U(1),v1],[U(0),v1]]);F(A,x0,y0,ux,uy,ox,oy,[[s0,o0,z0],[s0,o1,z0],[s0,o1,z1],[s0,o0,z1]],tex&&[[U(0),v0],[U(.28),v0],[U(.28),v1],[U(0),v1]]);F(A,x0,y0,ux,uy,ox,oy,[[s1,o1,z0],[s1,o0,z0],[s1,o0,z1],[s1,o1,z1]],tex&&[[U(.72),v0],[U(1),v0],[U(1),v1],[U(.72),v1]]);F(A,x0,y0,ux,uy,ox,oy,[[s0,o0,z1],[s0,o1,z1],[s1,o1,z1],[s1,o0,z1]],null);};
        const apt=h>=11&&h<=58&&Math.abs(ar)/2>=160,glz=bi%3!==0;let nst=0,lw=null,ll=0,dd=0,mx=0,my=0;for(const q of pts){mx+=q[0];my+=q[1];}mx/=n;my/=n;
        for(let i=0;i<n;i++){const a=pts[i],c=pts[(i+1)%n],l=Math.hypot(c[0]-a[0],c[1]-a[1]);if(l<.05)continue;const ux=(c[0]-a[0])/l,uy=(c[1]-a[1])/l,ox=uy,oy=-ux;if(l>ll){ll=l;lw=[a,ux,uy,ox,oy];}
          // a stack of balconies on every second window column of the longer walls of apartment blocks; about two in three are glazed in, as in Yerevan
          if(apt&&l>=10.5){const z0=zb+(base||3.2),z1=zb+Math.floor((h-1)/3.2)*3.2;for(let s=Math.ceil(dd/3.5)*3.5-dd,k=Math.ceil(dd/3.5);s+3.5<=l-.6&&nst<(QLV>1?30:14);s+=3.5,k++){if(s<.6||(k+bi)%2)continue;const lit=((bi*7+k*13)%5<2);/* tex = 1 + quarter of the balcony picture (M.blA): open, glazed, open lit, glazed lit */BX('blA',a[0],a[1],ux,uy,ox,oy,s+.2,s+3.3,0,.95,z0,z1,1+(glz?1:0)+(lit?2:0));nst++;}}
          dd+=l;}
        // entrances with a canopy along the longest wall
        if(lw&&h>=9&&ll>=14){const ne=Math.min(5,Math.max(1,Math.round(ll/22)));for(let k=0;k<ne;k++){const s=(k+.5)*ll/ne;BX('cor',lw[0][0],lw[0][1],lw[1],lw[2],lw[3],lw[4],s-1.4,s+1.4,0,1.7,zb+2.75,zb+2.93,0);F(put('door'),lw[0][0],lw[0][1],lw[1],lw[2],lw[3],lw[4],[[s-.75,.07,zb+LZ],[s+.75,.07,zb+LZ],[s+.75,.07,zb+2.3],[s-.75,.07,zb+2.3]],null);}}
        // roof: stair heads and vents on flat roofs, a mast on towers, a chimney on houses (a roof box is kept only if it clears the parapet by 0.4 m on every side)
        if(lw){const hip=h<9&&n<=8&&Math.abs(ar)<900,RB=(dx,dy,sx,sy,sz)=>{const x=mx+lw[1]*dx+lw[3]*dy,y=my+lw[2]*dx+lw[4]*dy,ex=sx/2+.4,ey=sy/2+.4;if(inPoly(x,y,pts)&&(hip||[[1,1],[1,-1],[-1,1],[-1,-1]].every(e=>inPoly(x+lw[1]*e[0]*ex+lw[3]*e[1]*ey,y+lw[2]*e[0]*ex+lw[4]*e[1]*ey,pts))))BX('box',x,y,lw[1],lw[2],lw[3],lw[4],-sx/2,sx/2,-sy/2,sy/2,zb+h,zb+h+sz,0);};
          if(hip){if(Math.abs(ar)/2>60)RB(ll*.16,0,.7,.7,2.4);}else if(h>=9){const m=Math.min(4,Math.round(ll/24));for(let j=0;j<m;j++){const o=(j-(m-1)/2)*ll/(m+.5);if(Math.abs(o)>3)RB(o,0,3.2,2.6,2.3);}for(let j=0;j<3;j++){const q=(bi*13+j*29)%17/17-.5;RB(q*ll*.7,((bi+j*5)%7/7-.5)*5,1,1,.9);}if(h>52)RB(0,0,.5,.5,9);}}}
      if(!cn&&!LMI[bi]&&h<9&&n<=8&&Math.abs(ar)<900){let cx=0,cy=0;for(const q of pts){cx+=q[0];cy+=q[1];}cx/=n;cy/=n;if(inPoly(cx,cy,pts)){const R=put('r'+[0,4,0,5,4,0,3,4][bi%8]),rh=Math.min(3.2,1.2+Math.sqrt(Math.abs(ar)/2)*.16);for(let i=0;i<n;i++){const a=pts[i],c=pts[(i+1)%n];R.p.push(a[0]+(a[0]-cx)*.06,a[1]+(a[1]-cy)*.06,h+zb-.15,c[0]+(c[0]-cx)*.06,c[1]+(c[1]-cy)*.06,h+zb-.15,cx,cy,h+zb+rh);R.u.push(0,0,0,0,0,0);}continue;}}
      try{const R=put(cn?'slab':'r'+[1,2,1,2,1][bi%5]),tri=T.ShapeUtils.triangulateShape(pts.map(q=>new T.Vector2(q[0],q[1])),[]);for(const t of tri)for(let q=0;q<3;q++){const v=pts[t[q]];R.p.push(v[0],v[1],h+zb);R.u.push(0,0);}}catch(e){}
      // toy-city dressing (generated, not mapped): a paved lot round each building, a rooftop box on taller blocks, courtyard trees
      {const H=hullOf(pts);if(H.length>=3){const cx=H.reduce((a,q)=>a+q[0],0)/H.length,cy=H.reduce((a,q)=>a+q[1],0)/H.length,L=put(cn?'dirt':'lot'),E=H.map(q=>{const d=Math.hypot(q[0]-cx,q[1]-cy)||1;return [q[0]+(q[0]-cx)/d*4.5,q[1]+(q[1]-cy)/d*4.5];}),zl=zb+.12;
          for(let i=0;i<E.length;i++){const a=E[i],c=E[(i+1)%E.length];L.p.push(cx,cy,zl,a[0],a[1],zl,c[0],c[1],zl);L.u.push(0,0,0,0,0,0);}
          if(h>=14&&h<60&&!LMI[bi]&&!cn&&inPoly(cx,cy,pts)&&[[1,1],[1,-1],[-1,1],[-1,-1]].every(e=>inPoly(cx+e[0]*(2.15+bi%3/2),cy+e[1]*(1.9+bi%2/2),pts))){const X=put('box'),sx=3.5+bi%3,sy=3+bi%2,sz=2.2;for(let i=0;i<boxP.length;i+=3){X.p.push(cx+boxP[i]*sx,cy+boxP[i+1]*sy,h+zb+sz/2+boxP[i+2]*sz);X.u.push(0,0);}}
          let sd=bi*7919+11;const rnd=()=>{sd=(sd*1103515245+12345)&0x7fffffff;return sd/0x7fffffff;},nt=H.length>=4&&bi%3!==0&&!cn?1:0;
          for(let k=0;k<nt;k++){const q=H[Math.floor(rnd()*H.length)],d=Math.hypot(q[0]-cx,q[1]-cy)||1,r=9+rnd()*7,x=q[0]+(q[0]-cx)/d*r,y=q[1]+(q[1]-cy)/d*r;if(W.road(x,y)||(TRD&&TRD.rg.on(x,y)))continue;const Tm=put('tree'),s=2.3+rnd()*1.4,z0=HT(x,y)+s*1.25;for(let i=0;i<ico.length;i+=3){Tm.p.push(x+ico[i]*s,y+ico[i+1]*s,z0+ico[i+2]*s*1.2);Tm.u.push(0,0);}}}}}
    // fewer draw calls: stone walls, flat roofs and small plain parts share one mesh each, colour per vertex
    for(const m of Object.keys(acc)){const t=MG[m];if(!t)continue;const A=acc[m],D=acc[t]||(acc[t]={p:[],u:[],k:[]}),col=m[0]==='w'?new T.Color(WCL[+m[1]]).convertSRGBToLinear():M[m].color,nv=A.p.length/3;for(let i=0;i<A.p.length;i++)D.p.push(A.p[i]);for(let i=0;i<A.u.length;i++)D.u.push(A.u[i]);if(A.k)for(let i=0;i<A.k.length;i++)D.k.push(A.k[i]);else for(let i=0;i<nv;i++)D.k.push(col.r,col.g,col.b);if(A.f){const f=D.f||(D.f=[]);for(let i=0;i<A.f.length;i++)f.push(A.f[i]);}delete acc[m];}
    for(const m in acc){const g=geoOf(acc[m].p,acc[m].u);if(acc[m].k)g.setAttribute('color',new T.Float32BufferAttribute(acc[m].k,3));if(acc[m].c)g.setAttribute('color',new T.Float32BufferAttribute(acc[m].c,4));if(acc[m].f)g.setAttribute('fh',new T.Float32BufferAttribute(acc[m].f,3));if(TMS[m]){(grp.userData.mb||(grp.userData.mb={}))[m]=g;TMK[m]=1;TMD=1;continue;}const ms=new T.Mesh(g,M[m]);if(m==='ao'){ms.renderOrder=2;}else{ms.castShadow=m!=='lot'&&m!=='dirt';ms.receiveShadow=true;}grp.add(ms);}
    sc.add(grp);GLNF.dirty=1;return grp;}
  // (speed fix) a tile is built only if it would be kept (20 m inside the drop distance): on phones a corner tile of the square, beyond R+220 m, was built and dropped again in the same frame, every frame (a tile build per frame and all its garbage)
  // (fastload, 7 Dec) while the title waits for the city (J3.burst, set by the loader's settle step in life.js) several tiles are built per frame, nearest first, for up to 80 ms (the bar animates on the compositor meanwhile): the same tiles, sooner
  function stream(){const tb=performance.now();let any=false;for(let n=0;n<64;n++){const r=stream1();any=any||r;if(!r||!J3||!J3.burst||performance.now()-tb>80)break;}if(TMD&&(!any||performance.now()-TMT>400))tileMerge();}
  function stream1(){const R=Math.min(QP().R,Math.max(650,WC.dist*1.25)),i0=Math.floor((WC.x-R)/TS),i1=Math.floor((WC.x+R)/TS),j0=Math.floor((WC.y-R)/TS),j1=Math.floor((WC.y+R)/TS);let best=null,bd=1e9;
    for(let i=i0;i<=i1;i++)for(let j=j0;j<=j1;j++){const k=i+','+j;if(tiles[k]||!W.idx[k])continue;const d=Math.hypot((i+.5)*TS-WC.x,(j+.5)*TS-WC.y);if(d<bd&&d<=R+(PHONE?200:680)){bd=d;best=k;}}
    // (benchmark aid) build time of the last 64 tiles in ms, read by the draw-call tests
    if(best){const t0=performance.now();tiles[best]=buildTile(best);(W.tms||(W.tms=[])).push(performance.now()-t0);if(W.tms.length>64)W.tms.shift();}
    for(const k in tiles){const q=k.split(','),d=Math.hypot((+q[0]+.5)*TS-WC.x,(+q[1]+.5)*TS-WC.y);if(d>R+(PHONE?220:700)){tiles[k].children.forEach(m=>m.geometry.dispose());tmDrop(tiles[k]);sc.remove(tiles[k]);delete tiles[k];}}return !!best;}
  // the crossroad being played: real lanes, markings, signals, lamps, bus stops, people
  let jg=null,jI=-2,lamps=[],tick3=null;
  function junction(){if(jI===jxI)return;if(jg){sc.remove(jg);jg.traverse(o=>{if(o.geometry)o.geometry.dispose();});jg=null;}jI=jxI;lamps=[];tick3=null;if(jxI<0||!G)return;
    const j=JX[jxI],g=new T.Group(),all=G.inn.concat(G.out),lp2=[],mk=[];let s3=jxI*31+7;const rnd=()=>{s3=(s3*1103515245+12345)&0x7fffffff;return s3/0x7fffffff;};g.position.set(j.c[0],-j.c[1],0);TOX=j.c[0];TOY=-j.c[1];
    const pv2=[];all.forEach(P=>{ribbon(pv2,P.p,17,-.15,8);ribbon(lp2,P.p,3.7,.15,8);});const bx=jgeo.box[0].p,bc=bx.reduce((a,q)=>[a[0]+q[0]/bx.length,a[1]+q[1]/bx.length],[0,0]);for(let i=0;i<bx.length;i++){const a=bx[i],b=bx[(i+1)%bx.length];lp2.push(bc[0],bc[1],.15+LVZ(bc[0],bc[1]),a[0],a[1],.15+LVZ(a[0],a[1]),b[0],b[1],.15+LVZ(b[0],b[1]));}
    all.forEach(P=>{for(let d=6;d<P.L-8;d+=9){const e=JXS.along(P,d);[-1.78,1.78].forEach(o=>quad(mk,e[0]-Math.sin(e[2])*o,e[1]+Math.cos(e[2])*o,e[2],3,.22,.18));}});
    G.inn.forEach(P=>{const e=JXS.along(P,P.L),ux=Math.cos(e[2]),uy=Math.sin(e[2]);quad(mk,e[0]-ux*.3,e[1]-uy*.3,e[2],.45,3.5,.18);for(let k=-1;k<=1;k++)quad(mk,e[0]+ux*3.4-uy*k*1.1,e[1]+uy*3.4+ux*k*1.1,e[2],3.2,.5,.18);});
    [[pv2,M.pave],[lp2,M.asp],[mk,M.mark]].forEach(a=>{const m=new T.Mesh(geoOf(a[0]),a[1]);m.receiveShadow=true;g.add(m);});
    jgeo.posts.forEach(po=>{const x=(po.p[0][0]+po.p[2][0])/2,y=(po.p[0][1]+po.p[2][1])/2,post=new T.Mesh(new T.CylinderGeometry(.14,.14,6.4,8),M.dark);post.rotation.x=Math.PI/2;post.position.set(x,y,3.2+hz(x,y));post.castShadow=true;g.add(post);
      const head=new T.Mesh(new T.BoxGeometry(.7,.7,2),M.dark);head.position.set(x,y,6.6+hz(x,y));g.add(head);const L={a:po.a,m:{},c:{}};
      [['r','#ff3040',7.25],['y','#ffc530',6.6],['g','#35e080',5.95]].forEach(q=>{const mm=new T.MeshBasicMaterial({color:q[1]}),s2=new T.Mesh(new T.SphereGeometry(.42,10,8),mm);s2.position.set(x,y,q[2]+hz(x,y));g.add(s2);L.m[q[0]]=mm;L.c[q[0]]=new T.Color(q[1]);});lamps.push(L);});
    const edge=all.filter(P=>{const m=JXS.along(P,P.L/2),tx=m[0]+Math.sin(m[2])*3.5,ty=m[1]-Math.cos(m[2])*3.5;return !all.some(Q=>{if(Q===P)return false;for(let d=0;d<=Q.L;d+=5){const e=JXS.along(Q,d);if(Math.hypot(e[0]-tx,e[1]-ty)<2.6)return true;}return false;});});
    const lp=[];
    if(lp.length){const n=lp.length,pole=new T.InstancedMesh(new T.CylinderGeometry(.09,.13,8,6).rotateX(Math.PI/2).translate(0,0,4),M.dark,n),hd=new T.InstancedMesh(new T.BoxGeometry(.5,1.7,.18).translate(0,.95,8),new T.MeshBasicMaterial({color:eve?'#ffe2b0':'#c9c9cf'}),n),pool=eve?new T.InstancedMesh(new T.CircleGeometry(11,20).translate(0,2.2,.16),new T.MeshBasicMaterial({color:'#ffb45e',transparent:true,opacity:.14,blending:T.AdditiveBlending,depthWrite:false}),n):null;
      lp.forEach((q,i)=>{dm.position.set(q[0],q[1],hz(q[0],q[1]));dm.rotation.set(0,0,q[2]);dm.scale.set(1,1,1);dm.updateMatrix();pole.setMatrixAt(i,dm.matrix);hd.setMatrixAt(i,dm.matrix);if(pool)pool.setMatrixAt(i,dm.matrix);});[pole,hd,pool].forEach(m=>{if(m){m.frustumCulled=false;g.add(m);}});}
    const cx=j.c[0],cy=-j.c[1];
    const ppl=[];edge.forEach(P=>{for(let k=0;k<4;k++)ppl.push({P,d:rnd()*P.L,v:(rnd()<.5?-1:1)*(1+rnd()*.6),o:4.3+rnd()*3});});
    if(ppl.length){const pn=ppl.length,pb=new T.InstancedMesh(new T.CylinderGeometry(.2,.25,1.25,6).rotateX(Math.PI/2).translate(0,0,.72),new T.MeshStandardMaterial({roughness:1}),pn),ph=new T.InstancedMesh(new T.SphereGeometry(.17,8,6).translate(0,0,1.55),new T.MeshStandardMaterial({color:'#e2b596',roughness:1}),pn),pc=new T.Color();
      ppl.forEach((a,i)=>{pc.setHSL(rnd(),.5,.35+rnd()*.3);pb.setColorAt(i,pc);});[pb,ph].forEach(m=>{m.frustumCulled=false;g.add(m);});
      tick3=dt=>{const k=simPaused?0:dt/1000*simSpeed;ppl.forEach((a,i)=>{a.d+=a.v*k;if(a.d<0||a.d>a.P.L){a.v=-a.v;a.d=Math.max(0,Math.min(a.P.L,a.d));}const e=JXS.along(a.P,a.d);{const px=e[0]+Math.sin(e[2])*a.o,py=e[1]-Math.cos(e[2])*a.o;dm.position.set(px,py,HT(px+cx,py+cy)+LZ);}dm.rotation.set(0,0,0);dm.scale.set(1.6,1.6,1.6);dm.updateMatrix();pb.setMatrixAt(i,dm.matrix);ph.setMatrixAt(i,dm.matrix);});dm.scale.set(1,1,1);pb.instanceMatrix.needsUpdate=true;ph.instanceMatrix.needsUpdate=true;};}
    TOX=0;TOY=0;sc.add(g);jg=g;}
  // car model: shaped body, glass band, wheels, lights
  // Car set (track "bcars"): Yerevan street cars modelled in Blender by script (scripts/assets_bcars.py -> cars_k.js, const BCARS): sedan, hatchback, SUV, older boxy sedan,
  // marshrutka-style minibus, taxi, city bus, trolleybus; generic shapes, no brands. One instanced mesh per model and LOD (LOD1 beyond 120 m on High, 30 m on Low), one material:
  // per-vertex colour, paint mask (tinted by the instance colour), kind (paint, glass, matte, metal) and a night glow (head/tail lights, taxi sign, bus windows) that follows DN's lamp level.
  const N=2400,BN=48,LDQ=[30,60,120,160],CU={uL:{value:0},uT:{value:0}},BCM=new T.MeshStandardMaterial({vertexColors:true,roughness:.32,metalness:.35});BCM.customProgramCacheKey=()=>'bcar';
  BCM.onBeforeCompile=sh=>{sh.uniforms.uL=CU.uL;sh.uniforms.uT=CU.uT;sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nattribute vec3 bk;varying float vK;varying vec3 vEm;uniform float uL,uT;').replace('#include <color_vertex>','vColor=vec3(1.);\n#ifdef USE_COLOR\nvColor*=color;\n#endif\nfloat gS=0.;\n#ifdef USE_INSTANCING_COLOR\ngS=floor(instanceColor.x*.5);vColor.xyz*=mix(vec3(1.),instanceColor.xyz-vec3(gS*2.,0.,0.),bk.x/255.);\n#endif\nvK=bk.y;float be=bk.z/255.;vEm=(be<.4?vec3(1.,.75,.42)*be*.3:color*be)*uL*4.;'
    // vlights: car light state (see cput): brake makes the tail lamps glow hot red (subtle by day), reverse turns the inner half of the tail lamps white (own car, a sedan: lamp centre at |y| .66),
    // an indicator blinks the head and tail lamp of that side amber at 1.5 Hz
    +'if(gS>.5&&be>.74){float gB=mod(gS,2.),gR=mod(floor(gS*.5),2.),gI=floor(gS*.25),gD=position.y>0.?mod(gI,2.):floor(gI*.5);if(be<.9){vEm+=vec3(1.,.1,.05)*gB*(.55+1.2*uL);if(abs(position.y)<.66)vEm+=vec3(1.,.97,.9)*gR*(.9+1.6*uL);}vEm+=vec3(1.,.4,.02)*gD*step(.5,fract(uT*1.5))*(.8+.9*uL);}');
    sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying float vK;varying vec3 vEm;').replace('#include <metalnessmap_fragment>','#include <metalnessmap_fragment>\nif(vK>.5){if(vK<1.5){roughnessFactor=.06;metalnessFactor=.25;}else if(vK<2.5){roughnessFactor=.8;metalnessFactor=0.;}else{roughnessFactor=.25;metalnessFactor=.9;}}').replace('#include <emissivemap_fragment>','#include <emissivemap_fragment>\ntotalEmissiveRadiance+=vEm;');};
  const BCS={},CML=[];if(typeof BCARS!=='undefined'){const b64=s=>{const b=atob(s),u=new Uint8Array(b.length);for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);return u;};
    BCARS.forEach(k=>{const q=new Int16Array(b64(k.p).buffer),c=b64(k.c),nv=q.length/3,P=new Float32Array(nv*3),C=new Float32Array(nv*3);for(let i=0;i<nv*3;i++){P[i]=q[i]/1000;C[i]=Math.pow(c[i]/255,2.2);}
      const g=new T.BufferGeometry();g.setAttribute('position',new T.BufferAttribute(P,3));g.setAttribute('normal',new T.BufferAttribute(new Int8Array(b64(k.q).buffer),3,true));g.setAttribute('color',new T.BufferAttribute(C,3));g.setAttribute('bk',new T.BufferAttribute(b64(k.k),3));g.setIndex(new T.BufferAttribute(new Uint16Array(b64(k.i).buffer),1));g.computeBoundingSphere();
      const big=k.n==='bus'||k.n==='trolley',cap=big?BN:k.n==='taxi'?(k.l?300:80):(k.l?N:600),m=new T.InstancedMesh(g,BCM,cap);m.cap=cap;m.kn=0;m.count=0;m.visible=false;m.castShadow=!k.l||big||QLV>=1;m.frustumCulled=false;m.setColorAt(0,new T.Color(1,1,1));sc.add(m);CML.push(m);(BCS[k.n]||(BCS[k.n]=[]))[k.l]=m;});}
  // body colours: mostly white, silver, grey and black with some colours; older cars and minibuses have their own palettes (look, not counted data)
  const KCC=['#f2f2f0','#f2f2f0','#e8e8e6','#ecebe6','#c9ccd1','#b9bcc2','#a7abb2','#8a8e96','#5b5f68','#2b2d33','#1c1d21','#1c1d21','#7c1d22','#b3262c','#1f3f73','#2f5d9c','#5a6b4a','#7a5a3c','#d8cfae'].map(c=>new T.Color(c)),
    OCC=['#ecebe3','#d8cfae','#c9ccd1','#7c1d22','#5e2a2c','#2f5d9c','#6f8a96','#3c5a40','#a39a7a','#1c1d21','#e6e2d6','#a8452c','#8f9aa0'].map(c=>new T.Color(c)),VCC=['#f2f2f0','#f2f2f0','#ecebe6','#f0d24a','#e6bd2e','#c9ccd1'].map(c=>new T.Color(c)),
    BCOL=[new T.Color('#b7352d'),new T.Color('#2f6fb0')],CMOD=['sedan','sedan','sedan','sedan','sedan','sedan','hatch','hatch','hatch','hatch','hatch','suv','suv','suv','suv','old','old','old','old','van'];
  // one car into its model's instance list (lod 0 near, 1 far)
  // vlights: st = light state bits (1 brake, 2 reverse, 4 indicator left, 8 right), added to the instance colour's red as 2*st (colours stay within 0..1, the car shader takes it back out)
  const cput=(nm,lod,mx,col,st)=>{const ms=BCS[nm];if(!ms)return false;const m=ms[lod]||ms[0];if(m.kn>=m.cap)return false;m.setMatrixAt(m.kn,mx);if(col){m.setColorAt(m.kn,col);if(st)m.instanceColor.array[m.kn*3]+=2*st;}m.kn++;return true;};
  let fclock=0,fnear=[],fkey='',parkL=[],walkL=[];
  const AG=[];let AGE=null;
  // purposeful crowds (track "crowds"): pedestrian agents near the player, and the ones standing on the carriageway this frame (the car agents stop for them)
  const PA=[],PX=[];let PZ=null;
  // junction nodes for the traffic agents: road ends within 14 m of each other (chained) are grouped lazily (only near the player or where an agent arrives).
  // Game rules, not data: a node where 3+ main-street ends (class 0-1) meet gets a two-phase signal (25 s green, 3 s amber, 1 s all-red per phase, phases split by approach axis; no signal where all streets run along one axis); other nodes are first-come yield.
  let JNT=0,JNC='';
  const jnOf=(r,e)=>{if(r.jx&&r.jx[e])return r.jx[e];if(!AGE)return null;const q0=e?r.p[r.p.length-1]:r.p[0],mem=[[r,e]],P=[q0];r.jx=r.jx||[null,null];r.jx[e]=1;
      for(let m=0;m<P.length&&mem.length<24;m++){const q=P[m],cx=Math.floor(q[0]/40),cy=Math.floor(q[1]/40);for(let i=-1;i<=1;i++)for(let j=-1;j<=1;j++)for(const c of (AGE[(cx+i)+','+(cy+j)]||[])){if(c[0].jx&&c[0].jx[c[1]])continue;const p=c[1]?c[0].p[c[0].p.length-1]:c[0].p[0];if(Math.hypot(p[0]-q[0],p[1]-q[1])>14||mem.length>=24)continue;c[0].jx=c[0].jx||[null,null];c[0].jx[c[1]]=1;mem.push(c);P.push(p);}}
      let sx=0,sy=0,mw=0,nm=0;P.forEach(p=>{sx+=p[0];sy+=p[1];});sx/=P.length;sy/=P.length;mem.forEach(c=>{mw=Math.max(mw,c[0].w||6);if(c[0].c<=1)nm++;});
      const n={x:sx,y:sy,R:Math.max(5.5,Math.min(13,mw/2+3)),sig:nm>=3,off:((Math.floor(sx)*73856093^Math.floor(sy)*19349663)>>>0)%58,E:[]};let ref=null;
      mem.forEach((c,i)=>{const rr=c[0],p=rr.p,k=p.length-1,h=c[1]?Math.atan2(p[k][1]-p[k-1][1],p[k][0]-p[k-1][0]):Math.atan2(p[0][1]-p[1][1],p[0][0]-p[1][0]);if(ref===null&&rr.c<=1)ref=h;const de=Math.hypot(P[i][0]-sx,P[i][1]-sy),en={n,r:rr,e:c[1],h,ph:0,sd:Math.max(1,n.R-de)};n.E.push(en);rr.jx[c[1]]=en;});
      if(ref===null)ref=n.E[0].h;let r1=ref,ms=0;n.E.forEach(en=>{const v=Math.abs(Math.sin(en.h-ref));if(v>ms){ms=v;r1=en.h;}});if(ms<.34)n.sig=false;n.E.forEach(en=>{en.ph=Math.abs(Math.sin(en.h-ref))<=Math.abs(Math.sin(en.h-r1))?0:1;});return r.jx[e];};
  // signal state for an approach: 'g', 'y' or 'r' (cycle 58 s: phase 0 green 0-25, amber 25-28, all-red 28-29; phase 1 green 29-54, amber 54-57, all-red 57-58)
  const jnSig=en=>{const t=(JNT+en.n.off)%58,u=en.ph?t-29:t;return u>=0&&u<25?'g':u>=25&&u<28?'y':'r';};
  // small signal heads at signal junctions near the player: dark pole+housing and one lit lamp per approach (2 instanced draw calls, no shadows)
  const SGN=64;
  const sgG=(()=>{const a=new T.CylinderGeometry(.07,.07,3,6).rotateX(Math.PI/2).translate(0,0,1.5).toNonIndexed(),b=new T.BoxGeometry(.32,.42,1.05).translate(0,0,3.3).toNonIndexed(),pos=[];[a,b].forEach(g=>{const s=g.attributes.position.array;for(let i=0;i<s.length;i++)pos.push(s[i]);});return geoOf(pos);})();
  const sgP=new T.InstancedMesh(sgG,new T.MeshStandardMaterial({color:'#24272c',roughness:.7}),SGN),sgL=new T.InstancedMesh(new T.BoxGeometry(.06,.26,.26).translate(-.19,0,0),new T.MeshBasicMaterial({color:'#ffffff'}),SGN);
  const SGC={g:new T.Color('#3dff6a'),y:new T.Color('#ffb21f'),r:new T.Color('#ff2a2a')};sgL.setColorAt(0,SGC.r);[sgP,sgL].forEach(m=>{m.frustumCulled=false;m.count=0;sc.add(m);});
  const PN=640,pB=new T.InstancedMesh(new T.CylinderGeometry(.2,.25,1.25,6).rotateX(Math.PI/2).translate(0,0,.72),new T.MeshStandardMaterial({roughness:1}),PN),pH=new T.InstancedMesh(new T.SphereGeometry(.17,8,6).translate(0,0,1.55),new T.MeshStandardMaterial({color:'#e2b596',roughness:1}),PN);
  {const pc=new T.Color();let s5=91;const rnd=()=>{s5=(s5*1103515245+12345)&0x7fffffff;return s5/0x7fffffff;};for(let i=0;i<PN;i++){pc.setHSL(rnd(),.45,.3+rnd()*.3);pB.setColorAt(i,pc);}[pB,pH].forEach(m=>{m.frustumCulled=false;m.count=0;sc.add(m);});}
  // realistic crowd (chars.js, Blender-made): vertex-animated men and women near the player, very low figures for far walkers; all quality levels since 7 Dec (pB/pH stay as the fallback when chars data is missing)
  let PCR=null; // made on first use (Medium quality and up)
  const cam=new T.PerspectiveCamera(40,1,3,12000);cam.up.set(0,0,1);
  // camera: drag to move, pinch or wheel to zoom, twist with two fingers (or right-drag) to turn
  const ptr=new Map();let pinch=0,twist=0;const zclamp=d=>Math.max(55,Math.min(2600,d));
  let tap=null;const dn=e=>{tap=ptr.size?null:[e.clientX,e.clientY,performance.now()];ptr.set(e.pointerId,[e.clientX,e.clientY,e.button]);try{cv.setPointerCapture(e.pointerId);}catch(x){}},up=e=>{ptr.delete(e.pointerId);pinch=0;twist=0;if(tap&&e.type==='pointerup'&&Math.hypot(e.clientX-tap[0],e.clientY-tap[1])<9&&performance.now()-tap[2]<600){const r=cv.getBoundingClientRect(),v=new T.Vector3();let bi=-1,bd=34;
      if(!window.LIFEON)pins.forEach((sp,i)=>{if(i===jxI||!sp.visible)return;v.copy(sp.position).project(cam);if(v.z>1)return;const d=Math.hypot((v.x+1)/2*r.width+r.left-e.clientX,(1-v.y)/2*r.height+r.top-e.clientY);if(d<bd){bd=d;bi=i;}});if(bi>=0)openJx(bi);}tap=null;},
    mv=e=>{const p=ptr.get(e.pointerId);if(!p)return;const dx=e.clientX-p[0],dy=e.clientY-p[1];
      if(ptr.size===1){if(p[2]===2||e.shiftKey){WC.az-=dx*.006;WC.el=Math.max(.3,Math.min(1.35,WC.el+dy*.005));WC.elUser=true;}else{const k=WC.dist*.0019,fx=-Math.cos(WC.az),fy=-Math.sin(WC.az),rx=-Math.sin(WC.az),ry=Math.cos(WC.az);WC.x+=(-rx*dx+fx*dy)*k;WC.y+=(-ry*dx+fy*dy)*k;}}
      p[0]=e.clientX;p[1]=e.clientY;
      if(ptr.size===2){const v=[...ptr.values()],d=Math.hypot(v[0][0]-v[1][0],v[0][1]-v[1][1]),a=Math.atan2(v[1][1]-v[0][1],v[1][0]-v[0][0]);if(pinch){WC.dist=zclamp(WC.dist*pinch/d);let da=a-twist;if(da>Math.PI)da-=2*Math.PI;if(da<-Math.PI)da+=2*Math.PI;WC.az-=da;}pinch=d;twist=a;}},
    wh=e=>{e.preventDefault();WC.dist=Math.max(55,WC.dist*(1+Math.sign(e.deltaY)*.1));},cm=e=>e.preventDefault();
  cv.addEventListener('pointerdown',dn);cv.addEventListener('pointermove',mv);cv.addEventListener('pointerup',up);cv.addEventListener('pointercancel',up);cv.addEventListener('wheel',wh,{passive:false});cv.addEventListener('contextmenu',cm);
  const keys=new Set(),typing=()=>{const a=document.activeElement;return a&&/^(INPUT|TEXTAREA|SELECT)$/.test(a.tagName);},kd=e=>{if(mode!=='jx'||typing()||e.metaKey||e.ctrlKey||e.altKey)return;const k=e.key.length===1?e.key.toLowerCase():e.key;if(k===' '){if(!e.repeat&&!(document.activeElement&&document.activeElement.tagName==='BUTTON')){e.preventDefault();$('jxPause').click();}return;}if(['w','a','s','d','q','e','ArrowUp','ArrowDown','ArrowLeft','ArrowRight','+','=','-','_'].includes(k)){keys.add(k);if(k.startsWith('Arrow'))e.preventDefault();}},ku=e=>{keys.delete(e.key.length===1?e.key.toLowerCase():e.key);},kb=()=>keys.clear();
  window.addEventListener('keydown',kd);window.addEventListener('keyup',ku);window.addEventListener('blur',kb);
  // distance culling: a static mesh whose nearest point is past the fog is not drawn at all (camera layer 0 is switched off for it);
  // small street details (kerbs, paint, shelters, paths) stop at 650 m. The street camera looks along the ground, so this removes most draw calls.
  // (7 Dec, smoothness) reused scratch points and constant tables for the per-frame loops below, so they make no new arrays each frame
  // scratch arrays reused every frame: read them at once, never store POQ/PVQ/AL* (copy with .slice() if kept)
  const AL1=[0,0,0],AL2=[0,0,0],AL3=[0,0,0],PVQ=[0,0,0,0],POQ=[0,0,0],LNS=[3,3,2,1],V0S=[13,11.5,9.5,6.5],BR10=[1,0];
  let CULL=null,cullT=0,cullN=0;const cv3=new T.Vector3(),lodS=new Set(lodM);
  const cullTick=dt=>{cullT+=dt;if(cullT<200&&CULL&&sc.children.length===cullN)return;cullT=0;if(!CULL||sc.children.length!==cullN){cullN=sc.children.length;CULL=[];sc.traverse(o=>{if(o.isMesh&&!o.isInstancedMesh&&o.frustumCulled&&o.geometry&&!o.userData.nocull)CULL.push(o);});}
    const cp=cam.position,far=sc.fog.far+120;for(const o of CULL){const g=o.geometry;if(!g.boundingSphere)g.computeBoundingSphere();const bs=g.boundingSphere;if(!bs)continue;cv3.copy(bs.center).applyMatrix4(o.matrixWorld);const d=cv3.distanceTo(cp)-bs.radius*o.matrixWorld.getMaxScaleOnAxis();o.layers.mask=d>(lodS.has(o)?(WC.dist>250?0:650):far)?2:1;}};
  // glnight: night light map, halos and headlight beams (see glnMake); every lit material joins the light map now, before the first frame compiles them
  let GLX=null;try{GLX=glnMake(sc,{M,lamps:SG.R0.lamp,lampC,tiles,road:(x,y)=>W.road(x,y),rsq:!!L3});lampC.cm.opacity=0;glnScan(sc);}catch(e){GLX=null;GLNF.on=false;console.warn('night lights failed',e);}
  let lw=0,lh=0,fly=null;
  LVM=null;J3={props:PRT,M,tod,gln:GLX,sun:h=>DN.snap(h),skyIn:()=>DN.skyIn(),light:()=>DN.st,scene:sc,cam,cv,ntiles:()=>Object.keys(tiles).length,/* tiles in reach of the camera that stream() has still to build (the loader's settle step) */pend:()=>{const R=Math.min(QP().R,Math.max(650,WC.dist*1.25)),i0=Math.floor((WC.x-R)/TS),i1=Math.floor((WC.x+R)/TS),j0=Math.floor((WC.y-R)/TS),j1=Math.floor((WC.y+R)/TS);let c=0;for(let i=i0;i<=i1;i++)for(let j=j0;j<=j1;j++){const k=i+','+j;if(tiles[k]||!W.idx[k])continue;if(Math.hypot((i+.5)*TS-WC.x,(j+.5)*TS-WC.y)<=R+(PHONE?200:680))c++;}return c+(TMD?1:0)/* dc2: the merged small parts of the last tiles are still to be joined */;},/* far buildings that arrive after a tile was built (loader, ld_more.js): drop those tiles, stream() builds them again with the buildings */retile:ks=>ks.forEach(k=>{const t=tiles[k];if(t){t.children.forEach(m=>m.geometry.dispose());tmDrop(t);sc.remove(t);delete tiles[k];}}),ob:null,agents:()=>AG.length,ags:()=>AG,carAt(x,y){for(const a of AG){const dx=x-a.x,dy=y-a.y,c=Math.cos(a.h),s=Math.sin(a.h);if(Math.abs(dx*c+dy*s)<2.7&&Math.abs(-dx*s+dy*c)<1.35)return true;}return false;},fly(x,y,d){fly={x,y,d,t:0,x0:WC.x,y0:WC.y,d0:WC.dist};},
    draw(dt){cullTick(dt);DN.tick(dt);if(keys.size){const sec=Math.min(.1,dt/1000),v=WC.dist*.9*sec,fx=-Math.cos(WC.az),fy=-Math.sin(WC.az),rx=-Math.sin(WC.az),ry=Math.cos(WC.az),K=k=>keys.has(k);let mf=0,mr=0;if(K('w')||K('ArrowUp'))mf+=1;if(K('s')||K('ArrowDown'))mf-=1;if(K('d')||K('ArrowRight'))mr+=1;if(K('a')||K('ArrowLeft'))mr-=1;
        if(mf||mr){WC.x+=(fx*mf-rx*mr)*v;WC.y+=(fy*mf-ry*mr)*v;fly=null;}if(K('q'))WC.az+=1.2*sec;if(K('e'))WC.az-=1.2*sec;if(K('+')||K('='))WC.dist=Math.max(55,WC.dist*(1-1.1*sec));if(K('-')||K('_'))WC.dist=WC.dist*(1+1.1*sec);}
      {const q=W.q||(W.q={t:0,n:0,warm:6000});if(q.warm>0)q.warm-=dt;else{q.t+=dt;q.n++;if(q.t>4000){const avg=q.t/q.n;q.t=0;q.n=0;if(avg>42&&QLV>0&&(!QLOCK||avg>66)){QLV--;lw=-1;const sh=QP().sh;sun.castShadow=sh>0;if(sh){sun.shadow.mapSize.set(sh,sh);if(sun.shadow.map){sun.shadow.map.dispose();sun.shadow.map=null;}}q.warm=3000;}}}}
      // dynamic resolution: when frames run slower than ~52 fps the drawing size steps down (never below one pixel per screen point), and creeps back when there is room
      {const D=W.dres||(W.dres={s:1,t:0,n:0,ok:0});D.t+=dt;D.n++;if(D.t>1000){const av=D.t/D.n;D.t=0;D.n=0;if(av>19.2&&D.s>.5){D.s=Math.max(.5,D.s-.1);D.ok=0;lw=-1;}else if(av<17.6&&D.s<1){if(++D.ok>=4){D.s=Math.min(1,D.s+.05);D.ok=0;lw=-1;}}else D.ok=0;}}
      const w=cv.clientWidth,h=cv.clientHeight;if(w!==lw||h!==lh){lw=w;lh=h;{const b=Math.min(QP().pr,window.devicePixelRatio||1);R3.setPixelRatio(Math.max(Math.min(1,b),b*W.dres.s));}R3.setSize(w,h,false);cam.aspect=w/Math.max(1,h);cam.updateProjectionMatrix();}
      if(fly){fly.t=Math.min(1,fly.t+dt/1400);const u=fly.t,e=u<.5?4*u*u*u:1-Math.pow(-2*u+2,3)/2;WC.x=fly.x0+(fly.x-fly.x0)*e;WC.y=fly.y0+(fly.y-fly.y0)*e;WC.dist=fly.d0+(fly.d-fly.d0)*e;if(u>=1)fly=null;}
      if(!WC.elUser)WC.el=Math.max(.55,.92-Math.max(0,WC.dist-120)/480*.32);{const sp=W.alt||(W.alt=document.querySelector('#jxBar .sp'));if(sp&&DEM){const a=Math.round((gzNow()+DEM.base)/5)*5;if(a!==W.altV){W.altV=a;sp.textContent='\u25B2 '+a.toLocaleString('en-US')+' m';}}}
      // street view on a bridge: the camera follows the player's deck height (J3.pz from the life game), not the canyon floor below
      const gz=(J3.pz!=null&&WC.dist<40&&Math.hypot(WC.x-J3.pzx,WC.y-J3.pzy)<15)?J3.pz:HT(WC.x,WC.y);cam.position.set(WC.x+Math.cos(WC.el)*Math.cos(WC.az)*WC.dist,WC.y+Math.cos(WC.el)*Math.sin(WC.az)*WC.dist,gz+Math.sin(WC.el)*WC.dist);cam.lookAt(WC.x,WC.y,gz+2);
      // near fade: the player's position in camera space, only while the street camera is close (life game street view)
      {const ob=J3.ob&&performance.now()-J3.ob.t<600?J3.ob:null;if(ob&&window.LIFEON&&WC.dist<20){cam.updateMatrixWorld();NFv.set(ob.x,ob.y,(J3.pz!=null?J3.pz:HT(ob.x,ob.y))+(ob.len>2?.9:1.1)).applyMatrix4(cam.matrixWorldInverse);NF.value.set(NFv.x,NFv.y,NFv.z,1);}else NF.value.w=0;}
      {const fk=J3.fogK||1;sc.fog.near=(WC.dist*1.05+380)*fk;sc.fog.far=(WC.dist*3.2+2200)*fk;}ground.position.set(WC.x,WC.y,DEM?-40:-.05);ararat.position.set(WC.x,WC.y,0);if(dome)dome.position.set(WC.x,WC.y,0);clouds.position.set(WC.x*.5,WC.y*.5,0);
      // shadow area (speed): in street view (camera within 40 m of the player) a smaller square, 200 m half-size, pushed 90 m ahead along the view, so fewer things are drawn into it
      // and it stays as sharp; otherwise centred on the view as before. The centre snaps to whole shadow-map pixels (in the light's frame) so shadow edges do not crawl as the camera moves or turns.
      const svS=WC.dist<40,sr=svS?200:Math.max(260,Math.min(900,WC.dist*.9)),shc=sun.shadow.camera;if(shc.right!==sr){shc.left=-sr;shc.right=sr;shc.top=sr;shc.bottom=-sr;shc.near=50;shc.far=2600;shc.updateProjectionMatrix();}
      {let cx=WC.x,cy=WC.y,cz=gz;if(svS){cx-=Math.cos(WC.az)*90;cy-=Math.sin(WC.az)*90;}const sl=Math.hypot(sd[0],sd[1],sd[2])||1,zx=sd[0]/sl,zy=sd[1]/sl,zz=sd[2]/sl,xl=Math.hypot(zz,zx);
        if(xl>1e-4){const xx=zz/xl,xz=-zx/xl,yx=zy*xz,yy=zz*xx-zx*xz,yz=-zy*xx,tx=2*sr/(sun.shadow.mapSize.x||1024),a=cx*xx+cz*xz,b=cx*yx+cy*yy+cz*yz,da=a-Math.floor(a/tx)*tx,db=b-Math.floor(b/tx)*tx;cx-=xx*da+yx*db;cy-=yy*db;cz-=xz*da+yz*db;}
        sun.position.set(cx+sd[0]*1200,cy+sd[1]*1200,cz+sd[2]*1200);sun.target.position.set(cx,cy,cz);sun.target.updateMatrixWorld();}
      stream();junction();{const lv=WC.dist<1500;if(lv!==lodV){lodV=lv;lodM.forEach(m=>{m.visible=lv;});}lampC.forEach(c=>{const v=lv&&Math.abs(c.x-WC.x)<1500&&Math.abs(c.y-WC.y)<1500;const pv=v&&DN.lamp&&!GLNF.on;if(c.m[0].visible!==v||c.m[2].visible!==pv)c.m.forEach((m,i)=>{m.visible=i<2?v:pv;});});}if(PRT)PRT.tick(WC);if(tick3)tick3(dt);craneTick(dt);treeTick();jamHeat();{const pr=Math.max(700,WC.dist*1.7);pins.forEach((sp,i)=>{sp.visible=!window.LIFEON&&i!==jxI&&(sev[i]===0||WC.dist<1500)&&Math.abs(sp.position.x-WC.x)<pr&&Math.abs(sp.position.y-WC.y)<pr;});}tags.visible=WC.dist<1700;if(tags.visible&&(W.dc=((W.dc||0)+1)%6)===0){const bx=[],tv=W.tv||(W.tv=new T.Vector3());tags.children.forEach(sp=>{tv.copy(sp.position).project(cam);const hw=sp.userData.hw*1.374/cam.aspect+.02,hh=.03*1.374+.02;let ok=tv.z<1&&Math.abs(tv.x)<1.1&&Math.abs(tv.y)<1.1;if(ok)for(const b of bx)if(Math.abs(b[0]-tv.x)<b[2]+hw&&Math.abs(b[1]-tv.y)<b[3]+hh){ok=false;break;}sp.visible=ok;if(ok)bx.push([tv.x,tv.y,hw,hh]);});}
      let n=0,nb=0,jx0=1e9,jy0=1e9;for(const m of CML)m.kn=0;if(GLX)GLX.cn=0;CU.uL.value=DN.L||0;CU.uT.value=performance.now()/1000%600;const cpx=cam.position.x,cpy=cam.position.y,LD2=Math.pow(LDQ[QLV]||120,2);
      // a car: colour key col picks model and colour (2627 = the taxi ride, 3 with a height = the own car, always near detail); far detail (LOD1) beyond 30/60/120/160 m on Low/Medium/High/Ultra
      const put=(x,y,hd,col,pz,o,st)=>{if(n>=N)return;dm.position.set(x,y,pz!==undefined?pz:(Math.hypot(x-jx0,y-jy0)<260?.16:.07)+RL(x,y,-Math.sin(hd),Math.cos(hd),12)+LZ);dm.rotation.set(0,0,hd);dm.scale.set(1.1,1.15,1.15);dm.updateMatrix();
        const h=(col*2654435761)>>>0,own=o===1,nm=col===2627?'taxi':own?'sedan':(h>>>8)%23===0?'taxi':CMOD[(h>>>4)%CMOD.length],far=!(own||col===2627)&&(x-cpx)*(x-cpx)+(y-cpy)*(y-cpy)>LD2;
        if(cput(nm,far?1:0,dm.matrix,(nm==='old'?OCC:nm==='van'?VCC:KCC)[(h>>>13)%(nm==='old'?OCC:nm==='van'?VCC:KCC).length],st)){n++;/* glnight: lights of moving cars (not parked ones) */if(GLX&&(pz===undefined||own))GLX.car(x,y,dm.position.z,hd,nm==='van'?1:0,st|(own?16:0));}};
      if(SIM&&jxI>=0){const j=JX[jxI];jx0=j.c[0];jy0=-j.c[1];const ps=c=>{const q=JXS.place(G,c);put(jx0+q[0],jy0+q[1],q[2],c.col,undefined,0,c.v<1.5?1:0);};SIM.arms.forEach(a=>a.lanes.forEach(l=>l.cars.forEach(ps)));SIM.out.forEach(ps);
        lamps.forEach(L=>{const s=SIM.arms[L.a].sig;['r','y','g'].forEach(k=>{L.m[k].color.copy(L.c[k]).multiplyScalar(k===s?1:.12);});});}
      // cars on the other streets follow the city model's flows and speeds
      fclock+=dt/1000*3;const FR=Math.min(800,WC.dist*1.1+150),key=Math.round(WC.x/150)+':'+Math.round(WC.y/150)+':'+Math.round(FR/100);
      if(key!==fkey){fkey=key;fnear=roads.filter(r=>r.L>25&&r.p.some(q=>Math.abs(q[0]-WC.x)<FR&&Math.abs(q[1]-WC.y)<FR));fnear.forEach(r=>{if(!r.cum){const c=[0];for(let i=1;i<r.p.length;i++)c.push(c[i-1]+Math.hypot(r.p[i][0]-r.p[i-1][0],r.p[i][1]-r.p[i-1][1]));r.cum={p:r.p,c:c,L:c[c.length-1]};}});
        // parked cars half on the pavement of the smaller streets, and people walking the pavements (both generated; counts are not data)
        parkL=[];walkL=[];const PR=Math.min(330,FR);fnear.forEach(r=>{const L=r.cum.L,hs=(a,b)=>((r.k*73856093)^(a*19349663)^(b*83492791))>>>0;
          if(r.c>=2&&L>45)for(let d=12,i=0;d<L-12;d+=6.3,i++){if(hs(i,1)%100>=48)continue;const e=JXS.along(r.cum,d),o=r.w/2+.75,x=e[0]+Math.sin(e[2])*o,y=e[1]-Math.cos(e[2])*o;if(Math.abs(x-WC.x)>PR||Math.abs(y-WC.y)>PR)continue;parkL.push([x,y,e[2],7+hs(i,2)%9973,RL(e[0],e[1],-Math.sin(e[2]),Math.cos(e[2]),12)+LZ-.19]);}
          if(L>30){const np=Math.max(1,Math.round(L/(r.c<3?16:26)));for(let i=0;i<np;i++){const h=hs(i,3);walkL.push({c:r.cum,L,o:r.w/2+1.9+(h>>>3)%20/10,d0:h%1000/1000*L,v:(h%7<3?-1:1)*(1+(h>>>5)%10/16)});}}});}

      // traffic agents near the player (Stage 1): each car keeps its own speed, follows the car ahead, stops for the player and turns onto a joining street at the end of its street.
      // Speeds by street class and the following rule (IDM) are game rules, not measured. Junction signals and yield rules for agents: see the junction rule below.
      const AGon=window.LIFEON&&WC.dist<400&&jxI<0,OB=J3.ob&&performance.now()-J3.ob.t<600?J3.ob:null,acx=OB?OB.x:WC.x,acy=OB?OB.y:WC.y,AR=PHONE?170:230;
      if(J3.drv&&window.LIFEON)put(J3.drv.x,J3.drv.y,J3.drv.h,3,J3.drv.z,1,J3.drvS|0);/* vlights: J3.drvS = the own car's light state from the life game (brake, reverse) */
      // the life game's taxi ride (J3.taxi={x,y,h}); colour key 2627 picks the yellow taxi model (or yellow in the simple car set)
      if(J3.taxi&&window.LIFEON)put(J3.taxi.x,J3.taxi.y,J3.taxi.h,2627);
      if(!AGon){AG.length=0;sgP.count=sgL.count=0;JNC='';}else (function agStep(){
        if(!AGE){AGE={};for(const r of roads){if(!r.p||r.p.length<2)continue;if(!r.cum){const c=[0];for(let i=1;i<r.p.length;i++)c.push(c[i-1]+Math.hypot(r.p[i][0]-r.p[i-1][0],r.p[i][1]-r.p[i-1][1]));r.cum={p:r.p,c:c,L:c[c.length-1]};}if(r.cum.L<12)continue;[0,1].forEach(e=>{const q=e?r.p[r.p.length-1]:r.p[0],k=Math.floor(q[0]/40)+','+Math.floor(q[1]/40);(AGE[k]||(AGE[k]=[])).push([r,e]);});}}
        const sec=Math.min(.1,dt/1000),lnOf=r=>{const ln=LNS[r.c]||1,hw=Math.max(1.4,(r.w||6)/2-1.1);return ln>=3?[Math.min(1.6,hw),Math.min(4.2,hw)]:[Math.min(ln>=2?1.55:1.3,hw)];},
          pose=a=>{if(a.lk)return JXS.alongT(a.lk,a.d,POQ);const L=a.r.cum.L,e=JXS.alongT(a.r.cum,a.dir>0?a.d:L-a.d,POQ),h=e[2]+(a.dir>0?0:Math.PI);e[0]+=Math.sin(h)*a.o;e[1]-=Math.cos(h)*a.o;e[2]=h;return e;},
          v0=r=>V0S[r.c]||6.5,
          // next street at the end of the current one (picked early when the car nears a junction, so the junction rule knows its turn)
          nxOf=a=>{const P=a.r.p,k=P.length-1,end=a.dir>0?P[k]:P[0],hh=a.dir>0?Math.atan2(P[k][1]-P[k-1][1],P[k][0]-P[k-1][0]):Math.atan2(P[0][1]-P[1][1],P[0][0]-P[1][0]),cx=Math.floor(end[0]/40),cy=Math.floor(end[1]/40),cand=[];
            for(let i=-1;i<=1;i++)for(let j=-1;j<=1;j++)for(const c of (AGE[(cx+i)+','+(cy+j)]||[])){if(c[0]===a.r)continue;const q=c[1]?c[0].p[c[0].p.length-1]:c[0].p[0];if(Math.hypot(q[0]-end[0],q[1]-end[1])>28)continue;const nd=c[1]?-1:1,b={r:c[0],dir:nd,o:lnOf(c[0])[0],d:0},qq=pose(b).slice(),turn=Math.cos(qq[2]-hh);if(turn<-.2)continue;cand.push([b,qq,turn]);}
            if(!cand.length)return null;cand.sort((u,w)=>w[2]-u[2]);const p=cand[Math.random()<.55?0:Math.floor(Math.random()*cand.length)];p.f=a.r;p.dir=a.dir;return p;},
          // two claims on one junction fit together only from the same approach, or (at signals) from opposite approaches when neither turns left (game rule)
          jcp=(a,d,sg)=>{const c=Math.cos(a.jh-d.jh),lt=u=>Math.sin(u.jx-u.jh)>.5;return c>.87||(sg&&c<-.87&&!lt(a)&&!lt(d));};
        // drop far cars, top up to the target count on nearby streets
        for(let i=AG.length-1;i>=0;i--){const a=AG[i];if(Math.hypot(a.x-acx,a.y-acy)>AR+40)AG.splice(i,1);}
        const AN=J3.agN||(PHONE?16:28);/* J3.agN: test hook (more agents, e.g. to film a queue) */let tries=0;while(AG.length<AN&&fnear.length&&tries++<12){const r=fnear[Math.floor(Math.random()*fnear.length)];if(!r.cum||r.cum.L<20)continue;const dir=Math.random()<.5?1:-1,os=lnOf(r),a={r,dir,o:os[Math.floor(Math.random()*os.length)],d:Math.random()*r.cum.L,v:0,col:(Math.random()*1e6)|0,lk:null,x:0,y:0,h:0,jn:null,js:'',jq:null,jg:0,nx:null,jh:0,jx:0,wt:0,wc:0,jt:0,dead:0,bt:0,ls:0}; /* all fields up front: one object shape for every car keeps the per-frame code fast and garbage-free */const q=pose(a),dd=Math.hypot(q[0]-acx,q[1]-acy);if(dd>AR||dd<(AG.inited?120:25))continue;if(AG.some(b=>Math.hypot(b.x-q[0],b.y-q[1])<9))continue;a.x=q[0];a.y=q[1];a.h=q[2];a.v=v0(r)*.6;AG.push(a);}
        AG.inited=true;
        // one look() for all cars (it reads the current car la and its heading), not a new function per car each frame
        let la=null,ch=0,sh=0,gap=60,lv=0;const look=(x,y,len,v)=>{const a=la,dx=x-a.x,dy=y-a.y,f=dx*ch+dy*sh,l=-dx*sh+dy*ch;if(f>0&&f<gap+len&&Math.abs(l)<1.7){const g=f-len;if(g<gap){gap=g;lv=v;}}};
        for(const a of AG){la=a;ch=Math.cos(a.h);sh=Math.sin(a.h);gap=60;lv=a.v;
          for(const b of AG){if(b===a)continue;if(Math.cos(b.h-a.h)<.5)continue;look(b.x,b.y,4.6,b.v);}
          if(OB)look(OB.x,OB.y,OB.len||1.2,OB.v||0);
          for(const p of PX)if((p.x-a.x)*ch+(p.y-a.y)*sh>2)look(p.x,p.y,2.6,0); // crowds: stop for pedestrians on the carriageway
          // junction rule (game rule): a car claims the junction when it reaches its braking distance and may do so only on green (or a yield junction) with no crossing car inside;
          // otherwise the stop line is an obstacle. A car that holds a claim but stands still before its stop line (queued) gives the claim back. Amber: go only if it cannot stop at 4 m/s2. A car blocked >20 s (not by a red light) goes anyway once the junction box itself is empty, or after 40 s.
          if(a.jn){const n=a.jn,dx=a.x-n.x,dy=a.y-n.y;if(Math.hypot(dx,dy)>n.R+4&&dx*ch+dy*sh>0||Math.hypot(dx,dy)>70)a.jn=null;else a.js='in';}
          // safety net for any crossing car whose body is already in this car's lane ahead (any part of it in front of this car's middle) (e.g. two junctions close together, or after a yield timeout): brake for it.
          // If each is in the other's lane, the one that would not touch the other goes first (then the earlier one in the list). Gridlock breakers (game rule): after 8 s stuck a car
          // ignores stopped cars it would not touch; after 20 s stuck it ignores this rule for 6 s.
          {const LA=8+a.v*a.v/5,wc=a.wc||0;let cb=false;if(wc<20)for(const b of AG){if(b===a)continue;const sn=Math.abs(Math.sin(b.h-a.h));if(sn<.5)continue;const cs=Math.abs(Math.cos(b.h-a.h)),ex=b.x-a.x,ey=b.y-a.y,f=ex*ch+ey*sh,l=-ex*sh+ey*ch,wt=1.1+2.3*sn+.95*cs,wl=wt+.6,ef=2.3*cs+.95*sn;if(f+ef<.3||f>LA||Math.abs(l)>wl)continue;
              const cb2=Math.cos(b.h),sb2=Math.sin(b.h),f2=-ex*cb2-ey*sb2,l2=ex*sb2-ey*cb2,Tab=Math.abs(l)<wt,Gba=f2+ef>=.3&&f2<LA&&Math.abs(l2)<wl,Tba=Gba&&Math.abs(l2)<wt,lo=AG.indexOf(a)<AG.indexOf(b);if(Gba&&(Tab?Tba&&lo:Tba||lo)||wc>8&&b.v<.3&&!Tab)continue;const g=f-ef-2.8;if(g<gap){gap=Math.max(0,g);lv=0;cb=true;}}a.wc=wc>=20?(wc+sec>26?0:wc+sec):cb&&a.v<.5?wc+sec:0;}
          if(!a.lk){const Lr=a.r.cum.L-a.d,en=Lr<70?jnOf(a.r,a.dir>0?1:0):null;if(en&&en.n&&en.n===a.jn&&a.v<.3&&Lr-en.sd-2.3>3.5)a.jn=null;if(en&&en.n&&en.n!==a.jn){const n=en.n,g=Lr-en.sd-2.3,st=n.sig?jnSig(en):'f',cd=a.v*a.v/4.8+3;let blk=false;a.jq=n;a.jg=g;if(!a.nx||a.nx.f!==a.r||a.nx.dir!==a.dir)a.nx=nxOf(a);a.jh=en.h;a.jx=a.nx?a.nx[1][2]:en.h;
            for(const b of AG)if(b!==a&&b.jn===n&&!jcp(a,b,n.sig)){blk=true;break;}
            const ok=!blk&&(st==='g'||st==='f'||(st==='y'&&g<a.v*a.v/8));if(!ok&&st!=='r'&&a.v<.5&&g<6)a.wt=(a.wt||0)+sec;else if(ok)a.wt=0;
            if(g<-.5||(ok&&g<cd)||(st!=='r'&&(a.wt>40||a.wt>20&&!AG.some(b=>b!==a&&b.jn===n&&Math.hypot(b.x-n.x,b.y-n.y)<n.R)))){a.jn=n;a.jt=JNT+AG.indexOf(a)*1e-4;a.wt=0;a.js='in';}else{a.js=st==='f'?(blk?'wait':'yield'):(blk&&st==='g'?'wait':st.toUpperCase());if(!ok&&g<gap){gap=Math.max(0,g);lv=0;}}}else if(!a.jn)a.js='free';}
          const V0=a.lk?7:v0(a.r),s0=2.2,Tt=1.2,am=1.6,bc=2.4,ss=s0+Math.max(0,a.v*Tt+a.v*(a.v-lv)/(2*Math.sqrt(am*bc))),g=Math.max(.1,gap),acc=am*(1-Math.pow(a.v/V0,4)-Math.pow(ss/g,2));
          a.v=Math.max(0,Math.min(V0*1.05,a.v+Math.max(-9,acc)*sec));if(gap<.6)a.v=0;a.d+=a.v*sec;
          const Lc=a.lk?a.lk.L:a.r.cum.L;
          if(a.d>=Lc){if(a.lk){a.d-=Lc;a.lk=null;}else{
              const pick=a.nx&&a.nx.f===a.r&&a.nx.dir===a.dir?a.nx:nxOf(a);a.nx=null;if(!pick){a.dead=1;continue;}const b=pick[0],B=pick[1],dl=Math.hypot(B[0]-a.x,B[1]-a.y),C=[a.x+ch*dl*.5,a.y+sh*dl*.5],pts=[];
              for(let k=0;k<=6;k++){const t=k/6,u=1-t;pts.push([u*u*a.x+2*u*t*C[0]+t*t*B[0],u*u*a.y+2*u*t*C[1]+t*t*B[1]]);}
              const cc=[0];for(let k=1;k<pts.length;k++)cc.push(cc[k-1]+Math.hypot(pts[k][0]-pts[k-1][0],pts[k][1]-pts[k-1][1]));
              a.r=b.r;a.dir=b.dir;a.o=b.o;a.d=0;a.lk=cc[6]>.5?{p:pts,c:cc,L:cc[6]}:null;}}
          const q=pose(a);a.x=q[0];a.y=q[1];a.h=q[2];
          // vlights (look, game rule): brake lights while slowing harder than 1.2 m/s2 or standing (queue, red light), held 0.6 s so they do not flicker;
          // indicator on the turning side from 45 m before the junction until the turn is done (heading change over ~37°, was ~20°: street bends no longer set half the cars blinking; npol)
          a.bt=acc<-1.2||a.v<.4?.6:Math.max(0,a.bt-sec);let ls=a.bt>0?1:0;if(a.lk)ls|=a.ls&12;else if(a.nx&&a.nx.f===a.r&&a.nx.dir===a.dir&&a.r.cum.L-a.d<45){const ts=Math.sin(a.nx[1][2]-a.h);ls|=ts>.6?4:ts<-.6?8:0;}a.ls=ls;}
        for(let i=AG.length-1;i>=0;i--)if(AG[i].dead)AG.splice(i,1);
        for(const a of AG)put(a.x,a.y,a.h,a.col,undefined,0,a.ls);
        // signal heads: the list of signal approaches near the player is rebuilt when the player moves 80 m; lamps change colour every frame
        JNT+=sec;J3.jt=JNT;{const ck=Math.round(acx/80)+','+Math.round(acy/80);if(ck!==JNC){JNC=ck;const L=[],cx=Math.floor(acx/40),cy=Math.floor(acy/40);for(let i=-4;i<=4;i++)for(let j=-4;j<=4;j++)for(const c of (AGE[(cx+i)+','+(cy+j)]||[])){const en=jnOf(c[0],c[1]);if(!en||!en.n||!en.n.sig||L.length>=SGN||L.includes(en)||Math.hypot(en.n.x-acx,en.n.y-acy)>170)continue;
            if(!en.hp){const r=en.r,Lr=r.cum.L,e=JXS.along(r.cum,en.e?Math.max(0,Lr-en.sd):Math.min(Lr,en.sd)),o=(r.w||6)/2+.9,x=e[0]+Math.sin(en.h)*o,y=e[1]-Math.cos(en.h)*o;en.hp=[x,y,RL(x,y,-Math.sin(en.h),Math.cos(en.h),12)+LZ];}L.push(en);}
          J3.jl=L;L.forEach((en,i)=>{dm.position.set(en.hp[0],en.hp[1],en.hp[2]);dm.rotation.set(0,0,en.h);dm.scale.set(1,1,1);dm.updateMatrix();sgP.setMatrixAt(i,dm.matrix);});sgP.count=L.length;sgP.instanceMatrix.needsUpdate=true;}
          const L=J3.jl||[];L.forEach((en,i)=>{const s=jnSig(en);dm.position.set(en.hp[0],en.hp[1],en.hp[2]+(s==='r'?3.62:s==='y'?3.3:2.98));dm.rotation.set(0,0,en.h);dm.scale.set(1,1,1);dm.updateMatrix();sgL.setMatrixAt(i,dm.matrix);sgL.setColorAt(i,SGC[s]);});sgL.count=L.length;sgL.instanceMatrix.needsUpdate=true;if(sgL.instanceColor)sgL.instanceColor.needsUpdate=true;}})();
      const agIn=(x,y)=>AGon&&(x-acx)*(x-acx)+(y-acy)*(y-acy)<AR*AR;
      // (7 Dec, smoothness) the street cars, the crowd and the agent steps each run in their own small function so the JS engine fully optimises them (far less garbage per frame)
      (function carStep(){const i0=scn();for(const r of fnear){const dg=digit(S(i0).speeds,r.k,t);if(dg<0)continue;const v=Math.max(1,(dg+.5)/10*D.ff[r.k]/3.6),f=flowOf(i0,r.k)*profAt(hr);if(f<40)continue;const lanes=LNS[r.c],L=r.cum.L,sp=Math.max(7.5/lanes,Math.min(400,v*3600/f)),NN=Math.min(70,Math.floor(L/sp)),
          // vlights (look, not data): street cars show brake lights in slow traffic (under 3 m/s) and, while the street's pretend light is red (half of each 20 s (fclock runs 3x)), within 30 m of its end
          slo=v<3,red=((fclock/30+r.k*.37)|0)%2===0;
        // buses on the main streets, in the kerb lane (generated: one about every 420 m, not real routes or timetables)
        let bd0=-1,bn=0,bg=0;const br=BUSX?BUSR[r.k]:(r.c<2?BR10:null);if(br){const gap=Math.max(160,Math.min(900,1500/(br[0]+br[1])));bn=Math.floor(L/gap+(r.k*2654435761>>>0)%1000/1000);if(bn>0){bg=L/bn;bd0=((fclock*v*.85+r.k*13)%bg+bg)%bg;for(let j=0;j<bn&&nb<BN;j++){const e=JXS.alongT(r.cum,bd0+j*bg,AL1),off=(lanes-1)/2*3.1,x=e[0]+Math.sin(e[2])*off,y=e[1]-Math.cos(e[2])*off;if(Math.abs(x-WC.x)>FR||Math.abs(y-WC.y)>FR||Math.hypot(x-jx0,y-jy0)<235)continue;dm.position.set(x,y,.07+RL(x,y,-Math.sin(e[2]),Math.cos(e[2]),12)+LZ);const trl=((j*7+r.k)%(br[0]+br[1]))<br[1],mini=!trl&&(j*5+r.k)%8!==0,far=(x-cpx)*(x-cpx)+(y-cpy)*(y-cpy)>LD2;dm.rotation.set(0,0,e[2]);if(mini)dm.scale.set(1.1,1.15,1.15);else dm.scale.set(1,1,1);dm.updateMatrix();dm.scale.set(1,1,1);
          const bst=slo||red&&L-bd0-j*bg<30?1:0;if(mini)cput('van',far?1:0,dm.matrix,VCC[(j*3+r.k)%VCC.length],bst);else cput(trl?'trolley':'bus',far?1:0,dm.matrix,trl?BCOL[1]:BCOL[0],bst);nb++;
          /* vlights: buses, trolleybuses and minibuses get halos and beams too (lamp positions of their own models) */if(GLX)GLX.car(x,y,dm.position.z,e[2],mini?1:2,bst);}}}
        for(let i=0;i<NN&&n<N;i++){const d=((i*sp+fclock*v+(r.k*37%100)/100*sp)%L+L)%L;if(bn>0&&(i+r.k)%lanes===lanes-1){const q=((d-bd0)%bg+bg)%bg;if(q<10||q>bg-10)continue;}const e=JXS.alongT(r.cum,d,AL1),off=(((i+r.k)%lanes)-(lanes-1)/2)*3.1,x=e[0]+Math.sin(e[2])*off,y=e[1]-Math.cos(e[2])*off;
          if(Math.abs(x-WC.x)>FR||Math.abs(y-WC.y)>FR||Math.hypot(x-jx0,y-jy0)<235||agIn(x,y))continue;put(x,y,e[2],i*7+r.k,undefined,0,slo||red&&L-d<30?1:0);}}
      for(const cn of conns){if(Math.abs(cn.x-WC.x)>FR||Math.abs(cn.y-WC.y)>FR||Math.hypot(cn.x-jx0,cn.y-jy0)<235)continue;const r=cn.r,dg=digit(S(i0).speeds,r.k,t);if(dg<0)continue;const v=Math.max(1,(dg+.5)/10*D.ff[r.k]/3.6),f=flowOf(i0,r.k)*profAt(hr);if(f<40)continue;const P=Math.max(12,Math.min(400,v*3600/f)*2),L=cn.cum.L,ph=(r.k*53%100)/100*P;
        for(let i=0;i*P<L+P&&n<N;i++){const d=((fclock*v+ph)%P+P)%P+i*P;if(d>L)break;const e=JXS.alongT(cn.cum,d,AL1);if(agIn(e[0],e[1]))continue;put(e[0],e[1],e[2],i*5+r.k,undefined,0,v<3?1:0);}}
      for(const q of parkL)put(q[0],q[1],q[2],q[3],q[4]);})();
      // ---- purposeful crowds (Stage 2, track "crowds") ----
      // People near the player each walk somewhere: a place from the life game's map, a bus stop, a shop window, a zebra crossing or the end of the pavement.
      // They keep clear of each other and the player (slow down and side-step), wait at the kerb until the car agents leave a gap, cross at zebra crossings
      // (or straight over at the junction end where there is none); some stand chatting in pairs, look in shop windows or sit on bus-shelter benches.
      // Game rules, not measured: walking speed 1.1–1.5 m/s, 24 people within 120 m (14 within 80 m on phones), all waiting and stopping times.
      // Near the player the figures are drawn life-size (1.05, about 1.8 m); the far walkers keep their larger 1.5 scale so they read from above.
      const pOB=J3.ob&&performance.now()-J3.ob.t<600?J3.ob:null,pcx=pOB?pOB.x:WC.x,pcy=pOB?pOB.y:WC.y,PRA=PHONE?80:120,PON=window.LIFEON&&WC.dist<400&&jxI<0;PX.length=0;
      if(!PZ){PZ={cx:1e9,cy:1e9,lx:1e9,ly:1e9,np:[],ns:[],col:[],poi:[]};const pc=new T.Color();for(let i=0;i<24;i++)PZ.col.push(pc.setHSL(i*.618%1,.5,.3+(i*7%10)/30).clone());try{const el=document.getElementById('poi');if(el)PZ.poi=JSON.parse(el.textContent).map(o=>[o[1],-o[2]]);}catch(x){}J3.peds=PA;}
      J3.pedM=[pB,pH,PCR];const pCR=QLV>=0&&typeof CHR!=='undefined'&&!CHR.off&&!!(PCR||((PCR=CHR.crowd(64,PN))&&PCR.meshes.forEach(m=>sc.add(m)),PCR));if(pCR){PCR.begin();PCR.win=CHR.winter();}
      const pedDraw=()=>{let pn=0;for(const p of PA){if(pn>=PN)break;const wk=p.st==='walk'||p.st==='go';dm.rotation.order='ZYX';
          // realistic crowd: the walk is in the vertex animation (phase from the distance walked), so no bob or lean here; chatting pairs sway a little
          if(pCR){dm.position.set(p.x,p.y,p.z);dm.rotation.set(p.ch?Math.sin(p.ph*.6)*.03:0,0,p.h);dm.scale.setScalar(1.05);dm.updateMatrix();PCR.add(dm.matrix,p.lk||(p.lk=PCR.look(PCR.seq=(PCR.seq||0)+1)),p.ph/6.2832,p.sit?2:wk?0:1);pn++;continue;}dm.position.set(p.x,p.y,p.z+(wk?Math.abs(Math.sin(p.ph))*.05:0));
          dm.rotation.set(wk?Math.sin(p.ph)*.05:p.ch?Math.sin(p.ph*.6)*.035:0,wk?.05*p.cv/1.3:0,p.h);dm.scale.set(1.05,1.05,p.sit?.75:1.05);dm.updateMatrix();pB.setMatrixAt(pn,dm.matrix);pH.setMatrixAt(pn,dm.matrix);pB.setColorAt(pn,PZ.col[p.col]);pn++;}
        dm.rotation.order='XYZ';dm.rotation.set(0,0,0);dm.scale.set(1,1,1);if(pn&&pB.instanceColor)pB.instanceColor.needsUpdate=true;return pn;};
      if(!PON){PA.length=0;PA.inited=false;}else (function crowdStep(){const sec=Math.min(.1,dt/1000),PNA=PHONE?14:24,R=Math.random,
          cumOk=r=>{if(!r.cum&&r.p&&r.p.length>1){const c=[0];for(let i=1;i<r.p.length;i++)c.push(c[i-1]+Math.hypot(r.p[i][0]-r.p[i-1][0],r.p[i][1]-r.p[i-1][1]));r.cum={p:r.p,c:c,L:c[c.length-1]};}return !!r.cum;},
          hasL=r=>!(r.tw>=0)&&!r.pr, // a left pavement only on single streets (a twin carriageway has the other direction there)
          pv=(r,d,o,Q)=>{const e=JXS.alongT(r.cum,Math.max(0,Math.min(r.cum.L,d)),AL2),s=Math.sin(e[2]),c=Math.cos(e[2]),x=e[0]+s*o,y=e[1]-c*o,h=e[2],z=RL(e[0],e[1],-s,c,12)+LZ-.2;if(!Q)return [x,y,h,z];Q[0]=x;Q[1]=y;Q[2]=h;Q[3]=z;return Q;},
          oOf=p=>p.sd*(p.r.w/2+p.o0+p.lat),
          proj=(r,x,y)=>{const P=r.cum.p,C=r.cum.c;let bd=1e9,bt=0,bo=0;for(let i=0;i+1<P.length;i++){const ax=P[i][0],ay=P[i][1],l=C[i+1]-C[i];if(l<.01)continue;const ux=(P[i+1][0]-ax)/l,uy=(P[i+1][1]-ay)/l,t=Math.max(0,Math.min(l,(x-ax)*ux+(y-ay)*uy)),qx=x-ax-ux*t,qy=y-ay-uy*t,dd=qx*qx+qy*qy;if(dd<bd){bd=dd;bt=C[i]+t;bo=qx*uy-qy*ux;}}return [bt,bo,Math.sqrt(bd)];},
          // choose where to go next along this pavement
          pick=p=>{const r=p.r,L=r.cum.L,w2=r.w/2,u=R();p.st='walk';p.gk='end';p.gd=p.dir>0?L-((r.zb||0)&2?3.5:1.5):((r.zb||0)&1?3.5:1.5);let best=null,bd=1e9;
            if(u<.4){for(const q of PZ.np){const j=proj(r,q[0],q[1]);if(j[2]>w2+28||(j[1]>0?1:-1)!==p.sd)continue;const a=(j[0]-p.d)*p.dir;if(a>6&&a<bd&&j[0]>2&&j[0]<L-2){bd=a;best=j;}}if(best){p.gk='poi';p.gd=best[0];}}
            else if(u<.6){for(const q of PZ.ns){const j=proj(r,q[0],q[1]);if(j[2]>w2+6||(j[1]>0?1:-1)!==p.sd)continue;const a=(j[0]-p.d)*p.dir;if(a>4&&a<bd){bd=a;best=q;p.gd=j[0];}}if(best){p.gk='stop';p.bs=best;}}
            else if(u<.78){const g=p.d+p.dir*(8+R()*35);if(g>3&&g<L-3){p.gk='shop';p.gd=g;}}},
          goTo=(p,x,y,road,cb)=>{p.tx=x;p.ty=y;p.rd=road;p.cb=cb;p.st=road?'kerb':'go';p.T=road?.8+R()*1.5:0;p.wt=0;},
          idle=(p,T,after,face)=>{p.st='idle';p.T=T;p.after=after;if(face){const e=JXS.along(p.r.cum,p.d);p.h=e[2]+p.sd*(-Math.PI/2);}},
          // at the end of the pavement: turn onto a joining street (walking straight over the road there when it is more than a corner away)
          link=p=>{const r=p.r,end=p.dir>0?r.p[r.p.length-1]:r.p[0],cand=[];if(AGE){const cx=Math.floor(end[0]/40),cy=Math.floor(end[1]/40);for(let i=-1;i<=1;i++)for(let j=-1;j<=1;j++)for(const c of (AGE[(cx+i)+','+(cy+j)]||[])){const r2=c[0];if(r2===r||(r.tw>=0&&roads[r.tw]===r2)||r2.c>3||!r2.cum||r2.cum.L<30)continue;const q=c[1]?r2.p[r2.p.length-1]:r2.p[0];if(Math.hypot(q[0]-end[0],q[1]-end[1])>28)continue;
                const d2=c[1]?r2.cum.L-2:2;for(const sd of hasL(r2)?[1,-1]:[1]){const o0=1.2+R()*1.4,Q=pv(r2,d2,sd*(r2.w/2+o0));cand.push([r2,d2,c[1]?-1:1,sd,o0,Q,Math.hypot(Q[0]-p.x,Q[1]-p.y)]);}}}
            if(!cand.length){p.dir=-p.dir;pick(p);return;}cand.sort((a,b)=>a[6]-b[6]);while(cand.length>1&&cand[cand.length-1][6]>30)cand.pop();const k=cand[R()<.6?0:Math.floor(R()*cand.length)],Q=k[5];
            goTo(p,Q[0],Q[1],k[6]>7,()=>{p.r=k[0];p.d=k[1];p.dir=k[2];p.sd=k[3];p.o0=k[4];p.lat=0;p.z=Q[3];pick(p);});},
          endAt=p=>{const r=p.r,e=p.dir>0?1:0;
            // a zebra here: cross this street on it, then carry on round the corner
            if(!p.xd&&((r.zb||0)>>e&1)&&R()<.6){let r2=r,d2=p.d,sd2=-p.sd;if(!hasL(r)){r2=r.tw>=0&&roads[r.tw]&&cumOk(roads[r.tw])?roads[r.tw]:null;if(r2){d2=proj(r2,p.x,p.y)[0];sd2=1;}}
              if(r2){const Q=pv(r2,d2,sd2*(r2.w/2+p.o0));goTo(p,Q[0],Q[1],true,()=>{if(r2!==r)p.dir=d2<r2.cum.L/2?-1:1;p.r=r2;p.d=d2;p.sd=sd2;p.lat=0;p.z=Q[3];p.xd=1;endAt(p);});return;}}
            p.xd=0;link(p);},
          arrive=p=>{const k=p.gk;if(k==='poi')idle(p,1.5+R()*2.5,'gone',1);else if(k==='shop')idle(p,4+R()*9,'walk',1);
            else if(k==='stop'){const b=p.bs;if(b[3]){const bx=b[0]+Math.sin(b[2])*.45,by=b[1]-Math.cos(b[2])*.45;goTo(p,bx,by,false,()=>{idle(p,10+R()*25,'back');p.sit=1;p.h=b[2]+Math.PI/2;});}else{idle(p,8+R()*14,'walk');p.h=JXS.along(p.r.cum,p.d)[2]+p.sd*Math.PI/2;}}
            else endAt(p);},
          mk=(r,d,sd,dir)=>({r,d,sd,dir,o0:1.2+R()*1.4,lat:0,lt:0,v:1.1+R()*.4,cv:0,st:'walk',x:0,y:0,z:0,h:0,ph:R()*6,col:Math.floor(R()*24),T:0,xd:0,sit:0,ch:0,gk:'',gd:0,bs:null,tx:0,ty:0,rd:false,cb:null,wt:0,after:'',e2:undefined,dead:0,lk:null}), // all fields up front (one object shape: faster, less garbage)
          place=p=>{const Q=pv(p.r,p.d,oOf(p),PVQ);p.x=Q[0];p.y=Q[1];p.z=Q[3];p.e2=Q[2];p.h=Q[2]+(p.dir<0?Math.PI:0);return Q;},
          nudge=(p,x,y)=>{if(p.st==='walk'&&p.e2!==undefined){const c=Math.cos(p.e2),s=Math.sin(p.e2);p.d+=x*c+y*s;p.lat+=p.sd*(x*s-y*c);}p.x+=x;p.y+=y;};
        // after a jump (taxi, teleport) start the crowd afresh around the new spot
        if(Math.hypot(pcx-PZ.lx,pcy-PZ.ly)>40){PA.length=0;PA.inited=false;}PZ.lx=pcx;PZ.ly=pcy;
        // the nearby places and stops, refreshed when the player has moved 25 m
        if(Math.hypot(pcx-PZ.cx,pcy-PZ.cy)>25){PZ.cx=pcx;PZ.cy=pcy;const lim=PRA+60;PZ.np=PZ.poi.filter(q=>Math.abs(q[0]-pcx)<lim&&Math.abs(q[1]-pcy)<lim);PZ.ns=(roadStatics.bst||[]).concat(roadStatics.bnc||[]).filter(q=>Math.abs(q[0]-pcx)<lim&&Math.abs(q[1]-pcy)<lim);}
        // leave when far away or gone inside; new people appear out of the player's way (or step out of a nearby door)
        for(let i=PA.length-1;i>=0;i--){const p=PA[i];if(p.dead||Math.hypot(p.x-pcx,p.y-pcy)>PRA+15)PA.splice(i,1);}
        const pfar=fnear.filter?fnear:[];for(let tries=0,made=0;PA.length<PNA&&pfar.length&&tries<14&&made<4;tries++){const u=R();
          if(u<.3&&PZ.np.length){const q=PZ.np[Math.floor(R()*PZ.np.length)];if(Math.hypot(q[0]-pcx,q[1]-pcy)>PRA-5||Math.hypot(q[0]-pcx,q[1]-pcy)<15)continue;let bj=null,br=null,bs=40;for(const r of pfar){if(r.c>3||!r.cum||r.cum.L<30)continue;if(!r.p.some(a=>Math.abs(a[0]-q[0])<160&&Math.abs(a[1]-q[1])<160))continue;const j=proj(r,q[0],q[1]),ex=j[2]-r.w/2;if(ex>0&&ex<bs&&(j[1]>0||hasL(r))){bs=ex;bj=j;br=r;}}
            if(!br)continue;const p=mk(br,Math.max(2,Math.min(br.cum.L-2,bj[0])),bj[1]>0?1:-1,R()<.5?1:-1),Q=pv(br,p.d,oOf(p));p.x=q[0];p.y=q[1];p.z=Q[3];p.h=Math.atan2(Q[1]-q[1],Q[0]-q[0]);goTo(p,Q[0],Q[1],false,()=>{p.z=Q[3];pick(p);});PA.push(p);made++;continue;}
          const r=pfar[Math.floor(R()*pfar.length)];if(r.c>3||!r.cum||r.cum.L<30)continue;const sd=hasL(r)&&R()<.5?-1:1,p=mk(r,2+R()*(r.cum.L-4),sd,R()<.5?1:-1),Q=place(p),dd=Math.hypot(Q[0]-pcx,Q[1]-pcy);
          if(dd>PRA||dd<(PA.inited?PRA*.55:6))continue;if(PA.some(b=>Math.abs(b.x-p.x)<1.6&&Math.abs(b.y-p.y)<1.6))continue;
          if(u>.88&&PA.length<=PNA-2){const p2=mk(r,p.d+1.1,sd,-p.dir);p2.o0=p.o0;place(p2);p.h=Math.atan2(p2.y-p.y,p2.x-p.x);p2.h=p.h+Math.PI;const T=15+R()*30;[p,p2].forEach(z=>{z.ch=1;z.d=Math.max(2,Math.min(r.cum.L-2,z.d));idle(z,T*(.8+R()*.4),'walk');});PA.push(p,p2);made+=2;continue;}
          pick(p);PA.push(p);made++;}
        if(PA.length>=PNA)PA.inited=true;
        const pl=pOB?(PZ.pl||(PZ.pl={x:0,y:0,cv:0,h:0,st:'pl'})):null;if(pl){pl.x=pOB.x;pl.y=pOB.y;}
        // one see() for all people (it reads the current person cp and the walking state below), not a new function per person each frame
        let cp=null,wk=false,hw=0,ch=0,sh=0,ox=0,oy=0,vd=0,side=0;
        const see=q=>{const p=cp,dx=q.x-p.x,dy=q.y-p.y;if(dx>3||dx<-3||dy>3||dy<-3)return;const f=dx*ch+dy*sh,l=-dx*sh+dy*ch;if(!wk&&q!==pl){if(f>0&&f<1.2&&Math.abs(l)<.6){const k=(l>0?-1:1)*.8*sec;p.x+=-sh*k;p.y+=ch*k;}return;}if(f>-.2&&f<2.6&&Math.abs(l)<.8){const qv=q.cv>0&&Math.cos(q.h-hw)>.7?q.cv:0;vd=Math.min(vd,Math.max(qv,(f-.7)/1.4*p.v));if(wk&&!side){side=1;const ol=p.lat+dx*ox+dy*oy,lo=-p.o0+.55,hi=3.3-p.o0,a=ol-.9,b=ol+.9,ia=a>=lo&&a<=hi,ib=b>=lo&&b<=hi;p.lt=ia&&ib?(Math.abs(a-p.lat)<Math.abs(b-p.lat)?a:b):ia?a:ib?b:(Math.abs(a-p.lat)<Math.abs(b-p.lat)?Math.max(lo,a):Math.min(hi,b));}}if(f*f+l*l<.49){if(wk)p.lat-=((dx*ox+dy*oy)>0?1:-1)*.8*sec;else if(q===pl){const dd=Math.sqrt(f*f+l*l)+.01;p.x-=dx/dd*(.7-dd);p.y-=dy/dd*(.7-dd);}}};
        for(const p of PA){cp=p;
          if(p.st==='idle'){p.ph+=sec*3;p.cv=0;if(pl){const dx=p.x-pl.x,dy=p.y-pl.y,dd=Math.hypot(dx,dy);if(dd<.75&&dd>.01){p.x+=dx/dd*(.75-dd);p.y+=dy/dd*(.75-dd);}}
            if((p.T-=sec)<=0){p.ch=0;const a=p.after;if(a==='gone')p.dead=1;else if(a==='back'){p.sit=0;const Q=pv(p.r,p.d,oOf(p));goTo(p,Q[0],Q[1],false,()=>pick(p));}else pick(p);}continue;}
          if(p.st==='kerb'){p.cv=0;if(pl){const dx=p.x-pl.x,dy=p.y-pl.y,dd=Math.hypot(dx,dy);if(dd<.75&&dd>.01){p.x+=dx/dd*(.75-dd);p.y+=dy/dd*(.75-dd);}}p.T-=sec;p.wt+=sec;p.h=Math.atan2(p.ty-p.y,p.tx-p.x);if(p.T>0)continue;
            // wait at the kerb until no car agent will reach the crossing in the next ~4 s (game rule); after 12 s step out anyway (the cars stop for people on the road)
            const mx=(p.x+p.tx)/2,my=(p.y+p.ty)/2,hl=Math.hypot(p.tx-p.x,p.ty-p.y)/2+1.5;let safe=true;for(const a of AG){if(a.v<1)continue;const dx=mx-a.x,dy=my-a.y,ca=Math.cos(a.h),sa=Math.sin(a.h),f=dx*ca+dy*sa;if(f>-2.5&&f<Math.max(10,a.v*4)&&Math.abs(-dx*sa+dy*ca)<hl){safe=false;break;}}
            if(safe||p.wt>12)p.st='go';else continue;}
          wk=p.st==='walk';let P0;if(wk){P0=JXS.alongT(p.r.cum,Math.max(0,Math.min(p.r.cum.L,p.d)),AL3);hw=P0[2]+(p.dir<0?Math.PI:0);}else hw=Math.atan2(p.ty-p.y,p.tx-p.x);
          ch=Math.cos(hw);sh=Math.sin(hw);ox=wk?p.sd*Math.sin(P0[2]):0;oy=wk?-p.sd*Math.cos(P0[2]):0;vd=p.v;side=0;
          for(const q of PA)if(q!==p)see(q);if(pl)see(pl);
          // on the road: do not walk into a moving car (a stopped one is waiting for us, so walk on)
          if(p.st==='go'&&p.rd){const nx=p.x+ch*.6,ny=p.y+sh*.6;for(const a of AG){if(a.v<.3)continue;const dx=nx-a.x,dy=ny-a.y,ca=Math.cos(a.h),sa=Math.sin(a.h);if(Math.abs(dx*ca+dy*sa)<2.45&&Math.abs(-dx*sa+dy*ca)<1.05){vd=0;break;}}}
          vd=Math.max(0,vd);
          p.cv+=Math.max(-4*sec,Math.min(2*sec,vd-p.cv));p.ph+=p.cv*sec*4.3;
          if(wk){// side-step: move across the pavement away from whoever is in the way, then drift back to the usual line
            const lo=-p.o0+.55,hi=3.3-p.o0;if(!side)p.lt-=p.lt*Math.min(1,sec*.4);
            p.lat+=Math.max(-1.1*sec,Math.min(1.1*sec,p.lt-p.lat));p.lat=Math.max(lo,Math.min(hi,p.lat));p.d+=p.dir*p.cv*sec;place(p);if((p.gd-p.d)*p.dir<=0){p.d=Math.max(0,Math.min(p.r.cum.L,p.d));arrive(p);}}
          else{const dx=p.tx-p.x,dy=p.ty-p.y,dd=Math.hypot(dx,dy),st=p.cv*sec;p.h=hw;if(dd<=st+.05){p.x=p.tx;p.y=p.ty;p.rd=false;const cb=p.cb;p.cb=null;if(cb)cb();}else{p.x+=dx/dd*st;p.y+=dy/dd*st;p.z=RL(p.x,p.y,0,1,12)+LZ-(p.rd?.05:.2);}}
          if(p.st==='go'&&p.rd)PX.push(p);}
        // keep bodies about 0.7 m apart (pairs chatting stand where they are)
        for(let i=0;i<PA.length;i++){const p=PA[i];for(let j=i+1;j<PA.length;j++){const q=PA[j];if(p.ch&&q.ch)continue;const dx=q.x-p.x,dy=q.y-p.y;if(dx>.7||dx<-.7||dy>.7||dy<-.7)continue;const dd=Math.hypot(dx,dy)||.01;if(dd>=.7)continue;const k=(.7-dd)/2/dd;nudge(p,-dx*k,-dy*k);nudge(q,dx*k,dy*k);}}})();
      (function walkStep(){let pn=pedDraw();if(WC.dist<620){const tt=fclock/3*1.6;for(const a of walkL){if(pn>=PN)break;const d=((a.d0+tt*a.v)%a.L+a.L)%a.L,e=JXS.alongT(a.c,d,AL1),x=e[0]+Math.sin(e[2])*a.o,y=e[1]-Math.cos(e[2])*a.o;if(Math.abs(x-WC.x)>330||Math.abs(y-WC.y)>330)continue;if(PON&&(x-pcx)*(x-pcx)+(y-pcy)*(y-pcy)<PRA*PRA)continue;dm.position.set(x,y,RL(e[0],e[1],-Math.sin(e[2]),Math.cos(e[2]),12)+LZ-.2);dm.rotation.set(0,0,pCR?e[2]+(a.v<0?Math.PI:0):0);dm.scale.set(1.5,1.5,1.5);dm.updateMatrix();if(pCR)PCR.far(dm.matrix,a.lk||(a.lk=PCR.look(PCR.seq=(PCR.seq||0)+1)));else{pB.setMatrixAt(pn,dm.matrix);pH.setMatrixAt(pn,dm.matrix);}pn++;}dm.rotation.set(0,0,0);dm.scale.set(1,1,1);}if(PCR){if(pCR){PCR.end();pn=0;}else PCR.meshes.forEach(m=>{m.count=0;m.visible=false;});}pB.count=pH.count=pn;pB.visible=pH.visible=pn>0;pB.instanceMatrix.needsUpdate=pH.instanceMatrix.needsUpdate=true;})();
      for(const m of CML){m.count=m.kn;m.visible=m.kn>0;if(m.kn){m.instanceMatrix.updateRange.count=m.kn*16;m.instanceMatrix.needsUpdate=true;m.instanceColor.updateRange.count=m.kn*3;m.instanceColor.needsUpdate=true;}}
      if(GLX)try{GLX.tick(dt,cam,DN.L||0,WC);}catch(e){console.warn('night lights stopped',e);GLX.dispose();GLX=null;}
      // phones: the shadow map is redrawn every third frame (the city is static; moving things lag by at most two frames); at night (faint moon shadows) every sixth
      if(PHONE){R3.shadowMap.autoUpdate=false;W.shf=(W.shf||0)+1;{let dz=(((WC.az-(W.shAz==null?WC.az:W.shAz))%6.2832)+6.2832)%6.2832;dz=Math.min(dz,6.2832-dz);if(dz>.5||W.shf%(DN.st&&DN.st.n>.9?6:3)===0){R3.shadowMap.needsUpdate=true;W.shAz=WC.az;}}}
      if(QP().ao&&window.N8AOPass&&!AOX.dead){try{const pr=R3.getPixelRatio(),Wp=Math.max(2,Math.floor(lw*pr)),Hp=Math.max(2,Math.floor(lh*pr));
          if(!AOX.pass||AOX.w!==Wp||AOX.h!==Hp){if(AOX.rt)AOX.rt.dispose();if(!AOX.pass){AOX.pass=new N8AOPass(sc,cam,Wp,Hp);AOX.pass.beautyRenderTarget.texture.type=T.HalfFloatType;const c=AOX.pass.configuration;c.aoRadius=7;c.distanceFalloff=1;c.intensity=2.6;c.halfRes=true;AOX.pass.autosetGamma=false;c.gammaCorrection=false;c.aoSamples=12;c.denoiseSamples=6;c.denoiseRadius=10;AOX.pass.renderToScreen=false;
              AOX.fm=new T.ShaderMaterial({uniforms:{t:{value:null},px:{value:new T.Vector2()},ex:{value:1}},depthTest:false,depthWrite:false,toneMapped:false,vertexShader:'varying vec2 v;void main(){v=uv;gl_Position=vec4(position.xy,0.,1.);}',
                fragmentShader:'uniform sampler2D t;uniform vec2 px;uniform float ex;varying vec2 v;'+GLG+'vec3 F(vec3 x){vec3 a=x*(x+.0245786)-.000090537,b=x*(.983729*x+.4329510)+.238081;return a/b;}vec3 TM(vec2 u){vec3 c=texture2D(t,u).rgb*ex/.6;c=mat3(.59719,.07600,.02840,.35458,.90834,.13383,.04823,.01566,.83777)*c;c=F(c);c=mat3(1.60475,-.10208,-.00327,-.53108,1.10813,-.07276,-.07367,-.00605,1.07602)*c;c=clamp(c,0.,1.);return mix(c*12.92,1.055*pow(c,vec3(1./2.4))-.055,step(.0031308,c));}float L(vec3 c){return dot(c,vec3(.299,.587,.114));}'
                  +'void main(){vec3 m=TM(v),nw=TM(v+vec2(-1.,1.)*px),ne=TM(v+px),sw=TM(v-px),se=TM(v+vec2(1.,-1.)*px);float lm=L(m),a=L(nw),b=L(ne),c=L(sw),d=L(se),mn=min(lm,min(min(a,b),min(c,d))),mx=max(lm,max(max(a,b),max(c,d)));vec2 dir=vec2(-((a+b)-(c+d)),(a+c)-(b+d));float rd=max((a+b+c+d)*.03125,.0078125),k=1./(min(abs(dir.x),abs(dir.y))+rd);dir=clamp(dir*k,-8.,8.)*px;vec3 A=.5*(TM(v+dir*(1./3.-.5))+TM(v+dir*(2./3.-.5))),B=A*.5+.25*(TM(v-dir*.5)+TM(v+dir*.5));float lb=L(B);gl_FragColor=vec4(glGrade((lb<mn||lb>mx)?A:B,ex),1.);}'});
              AOX.fs=new T.Scene();const fq=new T.Mesh(new T.PlaneGeometry(2,2),AOX.fm);fq.frustumCulled=false;AOX.fs.add(fq);AOX.fc=new T.OrthographicCamera(-1,1,1,-1,0,1);}
            AOX.pass.setSize(Wp,Hp);AOX.rt=new T.WebGLRenderTarget(Wp,Hp,{type:T.HalfFloatType,depthBuffer:false});AOX.w=Wp;AOX.h=Hp;}
          if(R3.toneMapping!==T.NoToneMapping)R3.toneMapping=T.NoToneMapping;AOX.pass.scene=sc;AOX.pass.camera=cam;AOX.pass.render(R3,AOX.rt,null,dt/1000,false);R3.setRenderTarget(null);AOX.fm.uniforms.t.value=AOX.rt.texture;AOX.fm.uniforms.px.value.set(1/Wp,1/Hp);AOX.fm.uniforms.ex.value=R3.toneMappingExposure;R3.render(AOX.fs,AOX.fc);}
        catch(e){AOX.dead=true;console.warn('ambient occlusion switched off: '+e.message);R3.setRenderTarget(null);R3.toneMapping=T.ACESFilmicToneMapping;R3.render(sc,cam);}}
      else{if(R3.toneMapping!==T.ACESFilmicToneMapping)R3.toneMapping=T.ACESFilmicToneMapping;R3.render(sc,cam);}J3.dc=R3.info.render.calls;J3.tri=R3.info.render.triangles;
      worldTick();},
    dispose(){try{sc.traverse(o=>{if(o.userData&&o.userData.vat)o.userData.vat.dispose();});}catch(e){}if(GLX){GLX.dispose();GLX=null;}window.removeEventListener('keydown',kd);window.removeEventListener('keyup',ku);window.removeEventListener('blur',kb);cv.removeEventListener('pointerdown',dn);cv.removeEventListener('pointermove',mv);cv.removeEventListener('pointerup',up);cv.removeEventListener('pointercancel',up);cv.removeEventListener('wheel',wh);cv.removeEventListener('contextmenu',cm);const seen=new Set(),dz=o=>{if(o&&o.dispose&&!seen.has(o)){seen.add(o);o.dispose();}}/* weather can set the sky to a plain colour, which has no dispose */;sc.traverse(o=>{if(o.geometry&&!o.geometry.userData.keep)dz(o.geometry);const ms=o.material?(Array.isArray(o.material)?o.material:[o.material]):[];ms.forEach(m=>{dz(m.map);dz(m.emissiveMap);dz(m.normalMap);dz(m.roughnessMap);dz(m.metalnessMap);dz(m);});});for(const k in M){dz(M[k].map);dz(M[k].emissiveMap);dz(M[k].normalMap);dz(M[k].roughnessMap);dz(M[k].metalnessMap);dz(M[k]);}dz(sc.background);dz(sc.userData.bgT);}};}
function stopJ3(){document.body.classList.remove('jx3','w3');if(J3){J3.dispose();J3=null;}}
// ---- moving between the map, the 3D city and a crossroad without buttons ----
function enterWorld(x,y,d,flyTo){if(!T){return false;}mode='jx';if(!J3){WC.x=x;WC.y=y;WC.dist=d;WC.elUser=false;startJ3();if(!J3){mode='city';return false;}}if(flyTo)J3.fly(x,y,d);document.body.classList.add('w3');setTimeout(()=>{if(mode==='jx')document.body.classList.add('jx3');},250);return true;}
function leaveJunction(){if(jxI<0)return;jxI=-1;SIM=null;dayRun=false;document.body.classList.remove('jx');renderPanel();}
function exitWorld(){if(window.CITYON||window.LIFEON)return;leaveJunction();const x=WC.x,y=WC.y;stopJ3();mode='city';touched=true;cam=null;if(deckgl)setView({target:[x,y,SLAB],zoom:fitZoom()+1.6,rotationX:45});render();}
let jxWant=-1;
const gzNow=()=>HT(WC.x,WC.y);
function worldTick(){{const jb=$('jxBack'),tx=jxI>=0?'\u2190 City':'\u2190 Map';if(jb&&jb.textContent!==tx)jb.textContent=tx;}if(WC.dist>3200){if(window.LIFEON||window.CITYON)WC.dist=3200;else{exitWorld();return;}}let bi=-1,bd=1e9;for(let i=0;i<JX.length;i++){const j=JX[i],d=Math.hypot(j.c[0]-WC.x,-j.c[1]-WC.y);if(d<bd){bd=d;bi=i;}}
  if(jxWant>=0){const j=JX[jxWant],d=Math.hypot(j.c[0]-WC.x,-j.c[1]-WC.y);if(d<240){bi=jxWant;bd=d;if(d<30)jxWant=-1;}else if(jxI<0){bi=-1;bd=1e9;}}
  if(jxI<0&&bd<240&&WC.dist<560&&!(window.LIFEON&&jxWant<0)){jxI=bi;resetSim();document.body.classList.add('jx');renderJx();}
  else if(jxI>=0){const j=JX[jxI],d=Math.hypot(j.c[0]-WC.x,-j.c[1]-WC.y);if(d>430||WC.dist>900)leaveJunction();}}
const resetSim0=resetSim;resetSim=function(){if(jxI<0)return;resetSim0();};const renderJx0=renderJx;renderJx=function(){if(jxI<0)return;renderJx0();};
openJx=function(i){if(i<0)return;const j=JX[i];jxWant=i;if(jxI>=0&&jxI!==i)leaveJunction();if(!enterWorld(j.c[0],-j.c[1],230,true)){return;}};
closeJx=function(){/* city view: the back button only leaves the crossroad; the flat map behind exitWorld() no longer exists */if(window.CITYON||window.LIFEON){if(jxI>=0){if(WC.dist<1100)J3.fly(WC.x,WC.y,1100);leaveJunction();}return;}if(jxI>=0&&WC.dist<560){J3.fly(WC.x,WC.y,1100);leaveJunction();}else exitWorld();};
$('jxBack').onclick=()=>closeJx();
let bootW=false;const frameW=frame;frame=function(ts){if(!bootW&&mode==='city'&&T&&(window.LIFEON||window.CITYON||(deckgl&&introP>=1))){bootW=true;enterWorld(15300,-9600,900,false);}else if(mode==='city'&&deckgl&&introP>=1&&!cam&&view.zoom>fitZoom()+2.45&&T){enterWorld(view.target[0],view.target[1],650,false);}frameW(ts);};

// level data (door points, 12 areas in unlock order, home points per tier) — from main/level/, made by scripts/life_data.py
const LXD={"doors":[[5,15426,-9954],[9,15454,-9362],[18,15794,-8306],[49,15694,-9114],[53,16014,-13446],[57,14938,-12042],[71,16086,-7322],[73,22722,-8506],[74,11490,-13738],[101,17878,-16466],[110,16038,-8998],[154,14554,-9970],[183,13490,-13006],[203,16054,-8390],[207,14118,-12078],[212,15482,-10582],[239,18826,-7066],[275,12534,-14734],[283,14858,-6050],[290,13242,-9430],[299,16158,-8866],[328,15146,-8838],[354,8410,-8034],[358,14218,-11950],[359,13242,-9430],[378,10650,-10078],[402,9314,-9338],[423,15718,-10718],[433,15554,-9026],[447,10070,-9454],[460,11066,-6642],[461,14034,-9658],[466,11086,-6358],[474,15618,-9090],[499,14634,-9514],[530,12610,-12762],[544,12818,-12430],[603,16558,-15130],[667,16490,-8714],[695,14466,-9470],[719,15954,-8342],[746,13258,-9314],[774,15314,-8670],[832,11606,-6206],[840,13814,-6946],[844,15318,-9502],[851,9354,-10834],[856,15354,-8562],[860,22810,-8506],[881,16494,-10802],[953,10982,-6418],[966,14702,-7014],[969,14198,-9194],[970,14202,-9170],[987,19906,-9866],[1002,15538,-8258],[1014,13326,-9442],[1017,14526,-9310],[1021,14834,-9430],[1051,15142,-9870],[1065,15662,-9326],[1124,19698,-8558],[1137,15102,-9902],[1144,11142,-5594],[1147,16626,-15198],[1180,15402,-10310],[1194,5742,-12386],[1209,15390,-9070],[1234,14850,-8922],[1235,14990,-9058],[1285,13726,-4318],[1356,19878,-7426],[1373,17202,-6094],[1396,14234,-11994],[1399,14778,-11254],[1415,14318,-4906],[1420,17994,-6894],[1483,13214,-9286],[1490,14718,-6930],[1497,14082,-12058],[1498,14714,-6882],[1500,13170,-9294],[1501,14686,-6982],[1502,14594,-9438],[1511,12694,-7718],[1582,22570,-8430],[1586,15314,-8566],[1594,21170,-7106],[1648,10810,-11830],[1652,13222,-9290],[1663,15538,-8238],[1670,20598,-7210],[1672,15038,-12006],[1691,13170,-9294],[1692,13170,-9294],[1693,13170,-9294],[1694,13170,-9294],[1695,13202,-9278],[1696,13174,-9286],[1697,13202,-9278],[1698,13178,-9282],[1699,13178,-9282],[1700,13170,-9294],[1701,13214,-9286],[1717,15114,-8998],[1740,15278,-9502],[1808,12950,-12626],[1893,16202,-6474],[1895,15510,-9766],[1942,15298,-9126],[1943,15314,-9142],[1978,15462,-9354],[1980,15290,-9902],[1981,15754,-9126],[1993,15638,-9322],[1997,15630,-8966],[2046,15350,-10926],[2048,12574,-7098],[2054,15226,-7454],[2055,14602,-9074],[2062,12566,-7046],[2087,15094,-9890],[2113,14714,-6882],[2123,20666,-6406],[2156,5658,-12326],[2157,5658,-12326],[2158,5814,-12362],[2159,5746,-12386],[2160,5682,-12358],[2162,5794,-12306],[2195,13670,-4822],[2243,19878,-7426],[2280,5814,-12362],[2305,15202,-9774],[2316,14886,-9442],[2322,12494,-12094],[2324,14398,-9022],[2325,14546,-9246],[2326,14394,-9022],[2351,15254,-9750],[2352,15202,-9774],[2353,15250,-9742],[2378,11398,-13622],[2407,20454,-4514],[2428,15702,-9034],[2446,12146,-6982],[2456,16130,-8618],[2464,15354,-8890],[2478,15586,-9102],[2486,19662,-8566],[2516,14230,-11990],[2520,14750,-10854],[2529,14570,-9038],[2608,16146,-8602],[2622,11758,-17470],[2640,11782,-17090],[2644,14098,-12002],[2645,14082,-12014],[2646,14090,-12062],[2647,14098,-12066],[2648,14110,-12074],[2649,14110,-12074],[2650,14102,-12002],[2651,14110,-12074],[2652,14082,-12058],[2653,14074,-12030],[2654,14078,-12022],[2658,14590,-9502],[2664,15290,-9902],[2696,16154,-6494],[2715,14602,-9514],[2725,14594,-9506],[2731,14594,-9506],[2732,14622,-9462],[2733,14626,-9466],[2734,14630,-9470],[2735,14630,-9470],[2736,14634,-9474],[2744,19478,-6442],[2747,19606,-2766],[2748,18602,-3914],[2766,8882,-10354],[2791,15098,-9790],[2820,16398,-9414],[2829,14126,-12082],[2830,19882,-7478],[2831,14118,-12078],[2913,14118,-12078],[2915,15194,-9762],[2916,14078,-12022],[2950,15194,-9762],[2974,5790,-12282],[3000,11222,-5966],[3018,15938,-9854],[3039,5758,-12386],[3049,15306,-9370],[3054,14494,-11710],[3068,14918,-8802],[3069,14790,-4490],[3077,14842,-8670],[3097,14578,-5818],[3120,13306,-9474],[3152,19986,-7518],[3154,14194,-8930],[3162,14638,-9478],[3178,18770,-5190],[3200,13214,-9286],[3209,14614,-9454],[3210,14614,-9454],[3211,14622,-9462],[3216,14606,-9446],[3217,15862,-13518],[3224,19986,-7518],[3225,5702,-12270],[3228,14314,-9294],[3277,9398,-3458],[3295,19774,-4406],[3296,15918,-10298],[3298,14618,-10086],[3299,15362,-9070],[3300,14546,-9246],[3309,14518,-8986],[3311,15350,-9474],[3313,16890,-6038],[3327,15122,-8986],[3328,15122,-8986],[3337,15294,-9358],[3353,15450,-10130],[3374,19878,-9898],[3384,15570,-9042],[3385,14570,-9038],[3387,15394,-8846],[3388,15990,-8306],[3395,15126,-8574],[3397,14426,-8862],[3407,14914,-10058],[3409,16182,-9706],[3414,16230,-8750],[3418,15694,-9114],[3419,16218,-8850],[3421,16198,-8622],[3422,15854,-9886],[3427,15054,-8562],[3430,17226,-13654],[3435,15106,-8474],[3441,9802,-8678],[3442,9646,-9270],[3446,9546,-9834],[3453,21218,-5190],[3460,19458,-4910],[3461,20694,-8390],[3466,12878,-12150],[3471,18126,-6854],[3475,13714,-4818],[3484,16590,-15190],[3490,13814,-9598],[3498,16086,-9806],[3504,14458,-7290],[3515,12630,-8186],[3517,14730,-9406],[3539,16094,-8522],[3554,12126,-6562],[3558,19406,-4926],[3569,15946,-9790],[3572,15678,-8746],[3585,18014,-6674],[3597,14866,-7726],[3613,20122,-9878],[3622,14830,-4494],[3639,18438,-5262],[3644,14398,-9022],[3648,15174,-9618],[3649,16854,-9738],[3670,14418,-8570],[3675,10962,-8958],[3755,15074,-10258],[3774,11510,-8398],[3777,16082,-7362],[3782,15902,-9682],[3783,16014,-7738],[3800,16250,-7518],[3804,13742,-8286],[3819,19890,-9838]],"dist":[{"n":"Kentron South — Republic Square","hy":"Կենտրոն՝ Հանրապետության հրապարակ","ru":"Кентрон — площадь Республики","hub":[15305,-9324],"p":[[16900,-9099],[16576,-10499],[15864,-11537],[14452,-11052],[14012,-11759],[13115,-11539],[13339,-11099],[12856,-10799],[13191,-10644],[12878,-10051],[13192,-9207],[12678,-9050]],"c":722},{"n":"Kentron North — Opera & Cascade","hy":"Կենտրոն՝ Օպերա և Կասկադ","ru":"Кентрон — Опера и Каскад","hub":[15361,-8687],"p":[[12525,-8510],[12791,-8048],[14509,-8305],[14667,-8509],[14710,-7427],[15061,-7307],[16094,-7815],[16996,-7817],[17268,-7472],[18357,-7560],[18022,-7749],[17422,-7658],[17039,-7956],[16680,-8513],[16860,-9050],[12678,-9050]],"c":657},{"n":"Arabkir","hy":"Արաբկիր","ru":"Арабкир","hub":[14400,-6735],"p":[[12658,-7778],[12957,-7396],[12958,-6901],[13510,-6500],[13477,-6208],[15462,-4483],[15471,-3831],[16139,-3959],[16480,-3482],[16663,-3545],[17752,-2652],[18067,-2633],[18268,-3120],[19227,-2898],[19730,-2531],[19516,-2842],[19765,-2906],[17048,-4358],[16880,-5987],[15681,-7606],[15160,-7296],[14710,-7427],[14667,-8509],[14509,-8305],[12801,-8065]],"c":419},{"n":"Shengavit","hy":"Շենգավիթ","ru":"Шенгавит","hub":[12835,-12455],"p":[[7851,-14733],[8130,-14743],[8346,-14065],[8595,-14095],[8724,-13201],[9714,-11920],[10368,-12008],[10573,-12368],[11338,-12747],[11638,-12680],[11881,-12155],[11653,-11520],[12847,-10794],[13300,-10966],[13152,-11579],[13763,-11776],[14092,-11705],[14452,-11052],[14954,-11202],[14781,-15471],[15014,-15530],[14925,-16682],[14659,-17139],[15320,-17607],[15337,-17945],[16525,-17884],[16462,-18167],[15947,-18467],[15760,-18727],[15943,-19092],[15207,-19654],[14797,-19676],[14804,-19494],[13641,-19946],[13316,-19252],[13637,-18613],[13283,-18675],[13523,-17660],[11321,-17402],[11072,-17700],[10800,-17529],[10619,-17669],[10488,-17561],[10739,-17233],[10394,-17171],[10031,-17721],[10284,-17159],[9513,-17136],[8729,-16117],[8298,-16554],[8234,-15942],[8525,-15792],[8301,-15604],[8729,-15045],[8001,-15053]],"c":374},{"n":"Qanaqer-Zeytun","hy":"Քանաքեռ-Զեյթուն","ru":"Канакер-Зейтун","hub":[18098,-6512],"p":[[15671,-7639],[16938,-5872],[17048,-4358],[19377,-3127],[18527,-4251],[18302,-5235],[18908,-6573],[19391,-6392],[18357,-7560],[17268,-7472],[16996,-7817]],"c":182},{"n":"Erebuni & Nubarashen","hy":"Էրեբունի և Նուբարաշեն","ru":"Эребуни и Нубарашен","hub":[16466,-14955],"p":[[14659,-17139],[15015,-15504],[14781,-15471],[14954,-11202],[15864,-11537],[16426,-10651],[17201,-10957],[17323,-10727],[18051,-10900],[18097,-11119],[19176,-11460],[20131,-11023],[20038,-11993],[19749,-12418],[21190,-12061],[21288,-12336],[21635,-12347],[22631,-11836],[23023,-12937],[24616,-13472],[24058,-14101],[22304,-17294],[20660,-18012],[20233,-18807],[19770,-19007],[18822,-20224],[18753,-20940],[18385,-21288],[18112,-20870],[16779,-22012],[16261,-21127],[15519,-21623],[15041,-21560],[14858,-21225],[14434,-21328],[14703,-20853],[14464,-20913],[14725,-20609],[14517,-20458],[14919,-19777],[14766,-19723],[15116,-19706],[15943,-19092],[15760,-18727],[16523,-17953],[15337,-17945],[15320,-17607]],"c":291},{"n":"Nor Norq","hy":"Նոր Նորք","ru":"Нор Норк","hub":[20068,-7318],"p":[[17764,-10808],[18237,-10234],[18190,-9526],[18910,-8678],[18571,-8443],[18533,-7601],[18313,-7617],[19391,-6392],[20515,-6112],[20495,-6391],[20836,-6375],[21140,-6696],[21829,-8232],[22450,-7755],[23137,-7674],[22523,-8845],[22244,-8935],[22326,-8696],[22000,-8621],[21863,-8296],[20853,-8866],[21239,-9012],[21649,-9756],[20237,-11282],[20124,-11020],[19176,-11460]],"c":253},{"n":"Ajapnyak","hy":"Աջափնյակ","ru":"Ачапняк","hub":[12189,-7556],"p":[[5341,-5131],[5582,-4257],[6533,-4313],[6966,-4693],[6879,-4100],[7093,-3863],[7695,-4058],[8902,-3811],[9161,-3300],[10558,-4657],[11598,-5073],[11545,-5233],[12637,-5999],[13477,-6208],[13510,-6500],[12913,-6978],[12525,-8510],[12180,-8488],[12021,-8063],[11071,-8147],[11032,-8462],[9887,-8374],[8890,-8706],[7751,-8069],[7482,-7409],[7058,-7669],[6530,-7441],[6041,-5628]],"c":158},{"n":"Malatia-Sebastia","hy":"Մալաթիա-Սեբաստիա","ru":"Малатия-Себастия","hub":[9421,-10802],"p":[[6090,-7711],[6354,-7490],[7099,-7665],[7482,-7409],[7751,-8069],[8890,-8706],[9887,-8374],[11032,-8462],[11071,-8147],[12045,-8073],[12770,-9151],[13192,-9207],[12878,-10051],[13182,-10677],[11653,-11520],[11881,-12155],[11638,-12680],[11338,-12747],[10573,-12368],[10368,-12008],[9479,-12022],[9354,-11550],[8913,-11760],[8305,-11571],[8321,-10677],[8056,-10468],[7411,-10721],[6691,-10392],[6283,-9861],[6419,-8696]],"c":224},{"n":"Norq Marash","hy":"Նորք Մարաշ","ru":"Норк Мараш","hub":[17737,-9884],"p":[[16426,-10651],[16963,-9311],[16680,-8513],[17039,-7956],[17422,-7658],[18533,-7601],[18571,-8443],[18910,-8678],[18190,-9526],[18105,-10525],[17819,-10903],[17323,-10727],[17201,-10957]],"c":36},{"n":"Avan","hy":"Ավան","ru":"Аван","hub":[21006,-5232],"p":[[18302,-5235],[18527,-4251],[19377,-3127],[19818,-2915],[19291,-3466],[20045,-4123],[20610,-4167],[20786,-4868],[21720,-4781],[21783,-5248],[21405,-5743],[21722,-6157],[20998,-6503],[20495,-6391],[20515,-6112],[20220,-6031],[18908,-6573]],"c":99},{"n":"Davtashen","hy":"Դավթաշեն","ru":"Давташен","hub":[13758,-4574],"p":[[10253,-4375],[10607,-3725],[10953,-4037],[10751,-4461],[12157,-4834],[12517,-4020],[13312,-3394],[13534,-3848],[14428,-4252],[14180,-3981],[14309,-3690],[15119,-3962],[15462,-4483],[13477,-6208],[12637,-5999],[11545,-5233],[11598,-5073]],"c":56}],"homes":[[15175,-9480,"Pap Tagavori St 3"],[13729,-7282,"Vazgen I St 2"],[15529,-8362,"Tamanyan St 1A"],[15514,-7837,"Verin Antarayin St 120/14"]]};

// characters, made by scripts/assets_chars.py in Blender 5.3.0 (own shapes: metaball bodies, bone-heat skin weights, keyframed clips, baked crowd walk)


// ===== chars.js — the characters made in Blender (chars_k.js, by scripts/assets_chars.py) turned into three.js objects =====
// Heroes (player, neighbours, mission cast, room staff and guests): one SkinnedMesh each (one draw call), 17 bones that rest WITHOUT rotation,
// so the old joint code (rotation.y on thigh/shin/upper arm/forearm, head turns) still bends them; the authored clips walk/idle/talk/wave/sit
// play through THREE.AnimationMixer. At most CHR.MAX figures run a mixer per frame; the others fall back to the cheap joint code.
// Crowd: the walk is baked into a vertex animation texture; one InstancedMesh per body type, every instance has its own phase and colours.
// CHR.ok() is false without the data or without WebGL2 -> the game keeps the old jointed figures and the old crowd shapes.
const CHR=(()=>{
  const K=typeof CHK!=='undefined'?CHK:null,TH=THREE,MAX=5;
  const u8=s=>{const a=atob(s),u=new Uint8Array(a.length);for(let i=0;i<a.length;i++)u[i]=a.charCodeAt(i);return u;};
  const lin=h=>{const c=new TH.Color(h);return [Math.pow(c.r,2.2),Math.pow(c.g,2.2),Math.pow(c.b,2.2)];};
  // decode one packed mesh once (positions mm int16, normals int8, slot, AO, 4 joints + 4 weights per vertex, uint16 triangles)
  function dec(o){if(o._d)return o._d;const q=new Int16Array(u8(o.p).buffer),nb=new Int8Array(u8(o.n).buffer),P=new Float32Array(o.v*3),N=new Float32Array(o.v*3);
    for(let i=0;i<o.v*3;i++){P[i]=q[i]/1000;N[i]=nb[i]/127;}return o._d={P,N,S:u8(o.s),A:u8(o.a),J:u8(o.j),W:u8(o.w),I:new Uint16Array(u8(o.i).buffer),v:o.v,t:o.t};}
  let gl2=null;
  // CHR.off = true switches the new characters off (A/B comparisons); the game then uses the old figures
  const X={off:false};
  function ok(){if(X.off||!K||!K.m)return false;if(gl2===null){try{const r=typeof R3!=='undefined'?R3:(typeof J3!=='undefined'&&J3&&J3.R)||null;gl2=r?!!r.capabilities.isWebGL2:!!document.createElement('canvas').getContext('webgl2');}catch(e){gl2=false;}}return gl2;}
  // colour per slot: 0 eyes 1 top 2 bottom 3 skin 4 hair 5 shoes 6 shirt 7 lips 8 scalp 9 brows 10 cap 11 apron
  function cols(sp){const sk=lin(sp.skin),hr=lin(sp.hair),tp=lin(sp.top),mx=(a,b,t)=>[a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t];
    return [lin('#1d1714'),tp,lin(sp.bot),sk,hr,lin(sp.shoe||'#24201d'),lin(sp.shirt||'#e9e5dc'),mx(sk,lin('#9a4a48'),.42),hr,mx(hr,sk,.3),lin(sp.cap||sp.top),lin(sp.apron||'#f1ede4'),sp.skirt?(sp.legs?lin(sp.legs):mx(sk,lin('#3a302c'),.18)):lin(sp.bot)];}
  // ---------- heroes ----------
  const CL={};
  function clips(k){if(CL[k])return CL[k];const B=K[k],R={};
    for(const nm in B.clips){const c=B.clips[nm],tm=[];for(let i=0;i<c.n;i++)tm.push(i*c.d/(c.n-1));const tr=[];
      K.bn.forEach(b=>{const q=c.q[b];let mv=false;for(let i=1;i<q.length&&!mv;i++)for(let j=0;j<4;j++)if(Math.abs(q[i][j]-q[0][j])>1e-3)mv=true;if(!mv&&Math.abs(q[0][0]-1)<1e-3)return;
        const v=[];q.forEach(e=>v.push(e[1],e[2],e[3],e[0]));tr.push(new TH.QuaternionKeyframeTrack(b+'.quaternion',tm,v));});
      const h=B.bones[0],v=[];c.h.forEach(e=>v.push(h[2]+e[0],h[3]+e[1],h[4]+e[2]));tr.push(new TH.VectorKeyframeTrack('hips.position',tm,v));
      R[nm]=new TH.AnimationClip(nm,c.d,tr);}
    return CL[k]=R;}
  // sp: {sx:'m'|'w', lod:1 = lower-detail body (room staff, guests), top, bot, skin, hair, shoe, shirt, cap, apron, hs:0-3, coat, skirt, mous, kid, old, rough}
  function hero(sp){const k=sp.sx==='w'?'w':'m',B=K[k],C=cols(sp),lo=sp.lod&&B.lo,parts=[lo?B.lo:B.mesh,B.parts['hair'+(sp.hs|0)+(lo?'lo':'')]||B.parts['hair'+(sp.hs|0)]];
    if(sp.mous&&B.parts.mous)parts.push(B.parts.mous);if(sp.skirt&&B.parts.skirt)parts.push(B.parts.skirt);if(sp.coat)parts.push(B.parts.coat);if(sp.apron)parts.push(B.parts.apron);
    let nv=0,ni=0;const ds=parts.map(o=>{const d=dec(o);nv+=d.v;ni+=d.I.length;return d;});
    const P=new Float32Array(nv*3),N=new Float32Array(nv*3),Cc=new Float32Array(nv*3),SI=new Uint16Array(nv*4),SW=new Float32Array(nv*4),I=new Uint32Array(ni);let o=0,oi=0;
    ds.forEach(d=>{P.set(d.P,o*3);N.set(d.N,o*3);for(let i=0;i<d.v;i++){const s=d.S[i],c=C[s]||C[1],a=Math.pow(d.A[i]/255,1.25)*(s===1||s===2?.96+((i*7919)%13)/13*.08:1);Cc[(o+i)*3]=c[0]*a;Cc[(o+i)*3+1]=c[1]*a;Cc[(o+i)*3+2]=c[2]*a;
        for(let j=0;j<4;j++){SI[(o+i)*4+j]=d.J[i*4+j];SW[(o+i)*4+j]=d.W[i*4+j]/255;}}
      for(let i=0;i<d.I.length;i++)I[oi+i]=d.I[i]+o;o+=d.v;oi+=d.I.length;});
    const g=new TH.BufferGeometry();g.setAttribute('position',new TH.BufferAttribute(P,3));g.setAttribute('normal',new TH.BufferAttribute(N,3));g.setAttribute('color',new TH.BufferAttribute(Cc,3));
    g.setAttribute('skinIndex',new TH.Uint16BufferAttribute(SI,4));g.setAttribute('skinWeight',new TH.BufferAttribute(SW,4));g.setIndex(new TH.BufferAttribute(I,1));g.computeBoundingSphere();g.boundingSphere.radius*=1.25;
    const mat=new TH.MeshStandardMaterial({vertexColors:true,roughness:sp.rough||.78,metalness:0}),m=new TH.SkinnedMesh(g,mat);m.castShadow=true;m.receiveShadow=false;
    // bones: parent-relative positions, no rest rotation; inverse bind = minus the joint position
    const bs=[],inv=[],by={};B.bones.forEach(e=>{const b=new TH.Bone();b.name=e[0];const p=e[1]>=0?B.bones[e[1]]:null;b.position.set(e[2]-(p?p[2]:0),e[3]-(p?p[3]:0),e[4]-(p?p[4]:0));if(p)by[p[0]].add(b);by[e[0]]=b;bs.push(b);inv.push(new TH.Matrix4().makeTranslation(-e[2],-e[3],-e[4]));});
    m.add(bs[0]);m.bind(new TH.Skeleton(bs,inv),new TH.Matrix4());
    // a child: bigger head on the scaled-down body; older people stand a little bent (added after every clip pose)
    if(sp.kid)by.head.scale.setScalar(1.22);
    const post=[];if(sp.old)[['spine',0,.09,0],['neck',0,.12,0],['chest',0,.05,0],['shin_l',0,.06,0],['shin_r',0,.06,0],['thigh_l',0,-.06,0],['thigh_r',0,-.06,0]].forEach(e=>post.push([by[e[0]],new TH.Quaternion().setFromEuler(new TH.Euler(e[1],e[2],e[3]))]));
    const F={m,by,post,mx:null,A:null,cur:null,last:0,k,ts:sp.old?.85:1};return F;}
  // run a clip on a figure; ph = walk phase in radians (the walk follows the distance walked); false = over this frame's budget
  let fid=-1,used=0;
  function frame(){fid++;used=0;}
  function mixer(F){if(F.mx)return;F.mx=new TH.AnimationMixer(F.m);F.A={};const c=clips(F.k);for(const n in c){const a=F.mx.clipAction(c[n]);a.setLoop(TH.LoopRepeat,Infinity);F.A[n]=a;}F.A.walk.timeScale=0;F.A.sit.timeScale=.6;}
  function play(F,nm,ph,force){if(!force&&used>=MAX)return false;used++;mixer(F);const now=performance.now()/1000,dt=F.last?Math.min(.1,now-F.last):0;F.last=now;
    if(F.cur!==nm){const a=F.A[nm];a.reset();a.play();if(F.cur&&dt>0){a.crossFadeFrom(F.A[F.cur],.25,false);}else{for(const n in F.A)if(n!==nm)F.A[n].stop();}F.cur=nm;}
    if(nm==='walk'&&ph!=null){const a=F.A.walk;a.time=((ph/6.2832)%1+1)%1*a.getClip().duration;}
    F.mx.update(dt*F.ts);for(const e of F.post)e[0].quaternion.multiply(e[1]);return true;}
  // a held pose (sitting guests): sample once
  function pose(F,nm,u){mixer(F);for(const n in F.A)F.A[n].stop();const a=F.A[nm];a.reset();a.play();a.time=(u||0)*a.getClip().duration;F.cur=nm;F.mx.update(0);for(const e of F.post)e[0].quaternion.multiply(e[1]);}
  // ---------- crowd ----------
  const SKP=['#f1c9a5','#e0ac7e','#c68e5f','#a06a42','#6f4528'].map(lin);
  function crowdMat(vat,rows){const m=new TH.MeshStandardMaterial({roughness:.85,metalness:0});
    m.onBeforeCompile=sh=>{sh.uniforms.uVat={value:vat};sh.uniforms.uSk={value:SKP.map(c=>new TH.Vector3(c[0],c[1],c[2]))};
      sh.vertexShader=sh.vertexShader.replace('#include <common>','#include <common>\nattribute float vid,slot,ao;attribute vec4 iP;attribute vec3 iC1,iC2,iC3;uniform vec3 uSk[5];varying vec3 vCol;'+(vat?'uniform sampler2D uVat;':''))
        .replace('#include <beginnormal_vertex>',vat?'float fr=iP.y<.5?fract(iP.x)*16.:15.+iP.y;int r0=int(floor(fr)),r1=iP.y<.5?(r0+1)%16:r0;float fw=fract(fr);ivec2 v0=ivec2(int(vid),r0),v1=ivec2(int(vid),r1);vec3 objectNormal=normalize(mix(texelFetch(uVat,v0+ivec2(0,'+rows+'),0).xyz,texelFetch(uVat,v1+ivec2(0,'+rows+'),0).xyz,fw));':'vec3 objectNormal=normal;')
        .replace('#include <begin_vertex>',(vat?'vec3 transformed=mix(texelFetch(uVat,v0,0).xyz,texelFetch(uVat,v1,0).xyz,fw);':'vec3 transformed=position;')+
          'if(slot>12.5&&iP.w<.5)transformed=vec3(0.);vec3 sk=uSk[int(iP.z)];int s=int(slot+.5);vCol=s==1?iC1:s==2?iC2:s==3?sk:s==4||s==8?iC3:s==5?vec3(.018,.015,.013):s==6?vec3(.8,.78,.72):s==7?sk*vec3(.75,.45,.42):s==9?iC3*.5:s==10?iC1*.7:s==11?vec3(.88,.85,.8):s==12?(iP.w>.5?sk*.8:iC2):s==13?iC2:vec3(.012);vCol*=ao;');
      sh.fragmentShader=sh.fragmentShader.replace('#include <common>','#include <common>\nvarying vec3 vCol;').replace('#include <color_fragment>','diffuseColor.rgb*=vCol;');};
    m.customProgramCacheKey=()=>'chrC'+(vat?1:0);return m;}
  // one InstancedMesh for a packed crowd mesh o (o.vp: vertex animation rows) with room for n instances
  function crowdMesh(o,n){const d=dec(o),g=new TH.BufferGeometry(),vid=new Float32Array(d.v),sl=new Float32Array(d.v),ao=new Float32Array(d.v);
    for(let i=0;i<d.v;i++){vid[i]=i;sl[i]=d.S[i];ao[i]=Math.pow(d.A[i]/255,1.2);}
    g.setAttribute('position',new TH.BufferAttribute(d.P,3));g.setAttribute('normal',new TH.BufferAttribute(d.N,3));g.setAttribute('vid',new TH.BufferAttribute(vid,1));g.setAttribute('slot',new TH.BufferAttribute(sl,1));g.setAttribute('ao',new TH.BufferAttribute(ao,1));g.setIndex(new TH.BufferAttribute(d.I,1));
    const ia=(k,w)=>{const a=new TH.InstancedBufferAttribute(new Float32Array(n*w),w);a.setUsage(TH.DynamicDrawUsage);g.setAttribute(k,a);return a;};const A={iP:ia('iP',4),iC1:ia('iC1',3),iC2:ia('iC2',3),iC3:ia('iC3',3)};
    let tex=null;if(o.vp){const q=new Int16Array(u8(o.vp).buffer),nq=new Int8Array(u8(o.vn).buffer),R=o.rows,f=new Float32Array(d.v*R*2*4);
      for(let r=0;r<R;r++)for(let i=0;i<d.v;i++){const s=(r*d.v+i)*3,t=(r*d.v+i)*4,t2=((r+R)*d.v+i)*4;f[t]=q[s]/1000;f[t+1]=q[s+1]/1000;f[t+2]=q[s+2]/1000;f[t2]=nq[s]/127;f[t2+1]=nq[s+1]/127;f[t2+2]=nq[s+2]/127;}
      tex=new TH.DataTexture(f,d.v,R*2,TH.RGBAFormat,TH.FloatType);tex.minFilter=tex.magFilter=TH.NearestFilter;tex.generateMipmaps=false;tex.needsUpdate=true;}
    const m=new TH.InstancedMesh(g,crowdMat(tex,o.rows||0),n);m.frustumCulled=false;m.count=0;m.A=A;m.userData.vat=tex;return m;}
  // the street crowd: men, women (vertex-animated) and far walkers (static, very low); look(i) gives each person stable colours
  const TOPS=['#3c4050','#2b5fa8','#7a2f2f','#c8553d','#e9e4d8','#3f6f4f','#5a4a6a','#8a6d4a','#1f2a3a','#b85c7a','#d9a441','#4a5a6a'].map(lin),
    BOTS=['#2a2f3a','#1f3a5f','#3a3530','#6b5a45','#4a4a4a','#5a2a2a','#2e3b2e'].map(lin),HAIRS=['#1c1410','#2a1a12','#3b2416','#6b4423','#a8743a','#bdbdbd'].map(lin),
    COATS=['#2f2a28','#3a4048','#5a4636','#1f2630','#6b2f2f','#4a5240'].map(lin);
  function crowd(nNear,nFar){if(!ok()||!K.m.crowd||!K.w.crowd)return null;const M=crowdMesh(K.m.crowd,nNear),W=crowdMesh(K.w.crowd,nNear),Fm=crowdMesh(K.far,nFar);
    const C={M,W,F:Fm,meshes:[M,W,Fm],nm:0,nw:0,nf:0,win:false};
    C.look=i=>{let h=(i*2654435761)>>>0;const r=()=>{h^=h<<13;h>>>=0;h^=h>>17;h^=h<<5;h>>>=0;return h/4294967296;};r();
      return {w:r()<.48,sk:Math.min(4,Math.floor(r()*r()*5.2)),top:TOPS[Math.floor(r()*TOPS.length)],coat:COATS[Math.floor(r()*COATS.length)],bot:BOTS[Math.floor(r()*BOTS.length)],hair:HAIRS[r()<.2?5:Math.floor(r()*5)],sk2:r()<.5?1:0};};
    C.begin=()=>{C.nm=C.nw=C.nf=0;};
    // mode 0 walk (phase in cycles), 1 stand, 2 sit
    C.add=(mat,L,ph,mode)=>{const m=L.w?W:M,i=L.w?C.nw++:C.nm++;if(i>=m.instanceMatrix.count)return;m.setMatrixAt(i,mat);const A=m.A,t=C.win?L.coat:L.top;A.iP.setXYZW(i,ph,mode,L.sk,L.w?L.sk2:0);A.iC1.setXYZ(i,t[0],t[1],t[2]);A.iC2.setXYZ(i,L.bot[0],L.bot[1],L.bot[2]);A.iC3.setXYZ(i,L.hair[0],L.hair[1],L.hair[2]);};
    C.far=(mat,L)=>{const i=C.nf++;if(i>=Fm.instanceMatrix.count)return;Fm.setMatrixAt(i,mat);const A=Fm.A,t=C.win?L.coat:L.top;A.iP.setXYZW(i,0,1,L.sk,0);A.iC1.setXYZ(i,t[0],t[1],t[2]);A.iC2.setXYZ(i,L.bot[0],L.bot[1],L.bot[2]);A.iC3.setXYZ(i,L.hair[0],L.hair[1],L.hair[2]);};
    // (7 Dec, smoothness) no new arrays and function each frame
    const fin=(m,n)=>{m.count=Math.min(n,m.instanceMatrix.count);m.visible=m.count>0;m.instanceMatrix.needsUpdate=true;for(const k in m.A)m.A[k].needsUpdate=true;};
    C.end=()=>{fin(M,C.nm);fin(W,C.nw);fin(Fm,C.nf);};
    return C;}
  // winter clothes (coats) from November to March, by the real month like the weather
  const winter=()=>{const mo=(window.YV_MONTH!=null?window.YV_MONTH:8);return mo>=10||mo<=2;};
  return Object.assign(X,{ok,hero,play,pose,frame,crowd,winter,MAX,K});})();


// ================= tycoon layer: city budget. Coins are game money; prices are game rules, not real costs. =================
const COST={signals:150,stagger:60,parking:120,charge:300,oddeven:80,buslane:250,newroad:400},SMART=100,STAR=40,DAYMS=45000,PKG=['charge','parking','signals','buslane'];
// Save format: store.g = {coins, day, own, sm} as before, plus store.g.city = {b:{district:{buildId:level}}, ev:event or null, mods:[{d,v,till,t}], ms:missions paid}. Old saves get safe defaults here.
const g=(store.g&&typeof store.g==='object')?store.g:(store.g={});let dayAcc=0;
if(typeof g.coins!=='number'||!isFinite(g.coins))g.coins=100;if(typeof g.day!=='number'||!(g.day>=1))g.day=1;if(!Array.isArray(g.own))g.own=[];if(!Array.isArray(g.sm))g.sm=[];
if(!g.city||typeof g.city!=='object'||Array.isArray(g.city))g.city={};const gc=g.city;
if(!gc.b||typeof gc.b!=='object'||Array.isArray(gc.b))gc.b={};if(!Array.isArray(gc.mods))gc.mods=[];if(!gc.ev||typeof gc.ev!=='object')gc.ev=null;gc.ms=Math.max(0,gc.ms|0)&63;
// city.js fills these in. Without city.js the game still runs on the old income.
const cityEco={tax:()=>0,fees:()=>0,upkeep:()=>0,levels:()=>0,happy:()=>0,of:()=>0,day:()=>'',render:()=>{}};
const totStars=()=>JX.reduce((a,j)=>a+starsOf(j,'am')+starsOf(j,'pm'),0);
const owns=id=>id==='base'||id==='growth'||g.own.indexOf(id)>=0||(id==='package'&&PKG.every(x=>g.own.indexOf(x)>=0));
const ruleGain=()=>{const id=P().scen[cur].id;if(cur===0||id==='growth')return 0;return Math.max(0,-pct(S(cur).stats.peopleHours,base().peopleHours));};
// Daily income (game rule) = base 20 + stars + rule gain + district tax + fees - upkeep. Stars pay 3 coins each up to STAR_FULL, then 1 coin for every 2 more, so 160 crossroads do not drown the city budget.
const STAR_FULL=36,STARS_PER_JX=6;   // game balance: the first STAR_FULL stars pay in full whatever the number of crossroads; a crossroad has 3 stars a rush x 2 rushes
const starPay=st=>3*Math.min(st,STAR_FULL)+Math.floor(Math.max(0,st-STAR_FULL)/2);
const incomeParts=()=>{const p={base:20,stars:starPay(totStars()),rule:ruleGain(),tax:cityEco.tax(),fees:cityEco.fees(),upkeep:cityEco.upkeep()};p.total=Math.round(p.base+p.stars+p.rule+p.tax+p.fees-p.upkeep);return p;};
const income=()=>incomeParts().total;
const sgn=v=>(v<0?'\u2212':'+')+num(Math.abs(v));
// Missions: a short list mixing traffic and city goals, each paid once, in any order (g.city.ms = bit mask of the paid ones). Goals are relative to the number of crossroads in the game.
const MISS_N=Math.max(3,Math.ceil(JX.length/10));
const MISS=[
  {t:'Earn 3 stars at the crossroads',r:30,n:3,v:()=>totStars()},
  {t:'Build your first upgrade in any district',r:30,n:1,v:()=>cityEco.levels()},
  {t:'Put a city rule in force that cuts lost hours by 10% or more',r:50,n:10,u:'%',v:()=>ruleGain()},
  {t:'Lift Kentron to 60 happiness',r:60,n:60,v:()=>cityEco.of('Kentron')},
  {t:'Earn a star at '+MISS_N+' different crossroads',r:80,n:MISS_N,v:()=>JX.filter(j=>starsOf(j,'am')+starsOf(j,'pm')>0).length},
  {t:'Bring the whole city to 65 happiness',r:150,n:65,v:()=>cityEco.happy()}];
function toast(msg){const m=$('gMsg');if(!m)return;m.textContent=msg;m.style.opacity=1;clearTimeout(hud.t);hud.t=setTimeout(()=>{m.style.opacity=0;},3800);}
function missions(){let paid=0,last='';MISS.forEach((m,i)=>{if(!(gc.ms>>i&1)&&m.v()>=m.n){gc.ms|=1<<i;paid+=m.r;last=m.t;}});
  if(paid){g.coins+=paid;save();$('gCoin').textContent=num(g.coins);toast('Mission done: '+last+'. +'+paid+' coins.');}
  const el=$('miss');if(el)el.innerHTML=MISS.map((m,i)=>{const done=gc.ms>>i&1;return '<li class="'+(done?'ok':'')+'"><span>'+m.t+(done?'':' <small style="color:var(--apricot);font-weight:700;white-space:nowrap">+'+m.r+' coins</small>')+'</span><b>'+(done?'Done':Math.max(0,Math.min(m.n,Math.round(m.v())))+(m.u||'')+' / '+m.n+(m.u||''))+'</b></li>';}).join('');}
function hud(msg){const inc=income();$('gCoin').textContent=num(g.coins);$('gDay').textContent='Day '+g.day;const gi=$('gInc');gi.textContent=sgn(inc)+' a day';gi.style.color=inc<0?'var(--bad)':'';
  if(msg)toast(msg);missions();cityEco.render();}
function pay(c){if(g.coins<c){hud('Not enough coins. This costs '+c+', you have '+g.coins+'.');return false;}g.coins-=c;save();return true;}
function tickDay(dt){dayAcc+=dt;if(dayAcc>=DAYMS){dayAcc=0;g.day++;const p=incomeParts();g.coins=Math.max(0,g.coins+p.total);const ev=cityEco.day(g.day);save();
  hud('Day '+g.day+': '+sgn(p.total)+' coins'+(p.tax||p.upkeep?' (district tax +'+num(p.tax)+(p.upkeep?', upkeep \u2212'+num(p.upkeep):'')+')':'')+'.'+(ev?' '+ev:''));}}
const renderPanel1=renderPanel;renderPanel=function(){renderPanel1();const sb=$('scoreB');if(sb)sb.textContent='\u2605 '+totStars();};
const select1=select;select=function(i){const id=P().scen[i].id;if(i>0&&!owns(id)){if(id==='package'){hud('The full package needs the charge, paid parking, smart signals and bus lanes.');return;}if(!pay(COST[id]))return;g.own.push(id);save();select1(i);hud('Bought: '+D.text[i].short+'.');return;}select1(i);hud();};
const renderRank1=renderRank;renderRank=function(){renderRank1();document.querySelectorAll('#rank .row').forEach(b=>{const nm=b.querySelector('.nm');if(!nm||!nm.firstChild)return;const i=D.text.findIndex(x=>nm.firstChild.textContent===x.name);if(i<=0)return;
  const id=P().scen[i].id,t=document.createElement('small');t.className='price';t.textContent=id==='growth'?'Free look at the future':owns(id)?'Owned':id==='package'?'Needs the charge, paid parking, smart signals and bus lanes':COST[id]+' coins';nm.appendChild(t);});};
function installSmart(){const j=JX[jxI];if(g.sm.indexOf(j.id)>=0)return true;if(!pay(SMART))return false;g.sm.push(j.id);let got=0;
  ['am','pm'].forEach(p=>{const b=BEN[j.id][p],f=(b.start-b.smart)/Math.max(1,b.start-b.best),s=(f>=.9||b.smart<=b.best*1.1)?3:f>=.6?2:f>=.25?1:0,k=j.id+p,old=store[k]||{s:0};if(s>old.s){got+=STAR*(s-old.s);store[k]={s,w:Math.min(b.smart,old.w||1e9)};}});
  g.coins+=got;save();hud('Smart light installed.'+(got?' +'+got+' coins for the stars it earned.':''));return true;}
const refresh1=refresh;refresh=function(){refresh1();hud();};

// ================= city tycoon layer: 12 districts, things to build, district tax, upkeep, city events =================
// What is real, what is model, what is a game rule:
//   REAL   population per district (sums of the 83 census-based zones in main/zones.json)
//   MODEL  traffic score per district (speeds and flows of the simulated city model, current rush and city rule in force)
//   GAME   air, happiness, tax, fees, upkeep, prices, events. Nothing here changes the traffic model's numbers.
//
// ---------- ONE DATA TABLE: every size, price, effect and text of the game rules lives here. Recalibrate here, not in the logic below. ----------
// Calibrated 5 Dec 2026 from research/transport.md and research/environment.md ("Game rule suggestion" sections and "Key numbers").
// The research gives sizes as words (cheap / medium / expensive, small / strong); the points and coins below turn those words into game numbers.
// They are GAME RULES, not real costs or measured effects. why = the real problem and its cause, src = the sources the research gives for it.
// builds[]: id, name, levels (max level), cls (price class, see price), upkeep (coins a day per level), fees (coins a day per level),
//           air / happy (points per level in that district), needs (optional {id,lvl}: another build that must be there first),
//           side (one-line game note shown to the player), rule (which research finding set the size), why, src.
// events[]: id, title, text ({d} = district), a / b (two answers: label, coins (+earn, -cost), happy and air (points), stop (a build whose fees stop), days), at (optional fixed district), shield (optional build id: each level of it
//           in the district cuts the bad happiness/air of an answer by 1/(levels+1)), rule, why, src.
const CITY={
  taxPer:5000,        // tax a day = population / taxPer x happiness / 100
  wTraffic:.4,        // happiness = wTraffic x traffic + wAir x air + services + event mood
  wAir:.3,
  airSpan:60,         // air = 100 - airSpan x (slow car-km per km2 in the district / the same in the worst district today, morning) + upgrades + events
  eventEvery:4,       // one event every 4 game days
  maxLevel:3,
  // price classes: coins for level 1, 2, 3. Order follows the research's word for the cost (transport.md: paint is cheap, a metro station costs ~80x an overpass).
  price:{cheap:[25,50,100],medium:[50,100,200],expensive:[100,200,400],very:[250,500,1000]},
  pop:{'Ajapnyak':111508,'Arabkir':118870,'Avan':55093,'Davtashen':43704,'Erebuni':124959,'Kanaker-Zeytun':73834,'Kentron':119842,'Malatia-Sebastia':140785,'Nor Nork':134667,'Nork-Marash':11098,'Nubarashen':11794,'Shengavit':140525},
  builds:[
    {id:'bus',name:'Bus lane',levels:3,cls:'cheap',upkeep:.5,fees:0,air:2,happy:5,needs:null,
      side:'Level 1 paint, 2 cameras, 3 kerbs that keep cars out.',
      rule:'transport.md §1: bus lane is cheap as paint, medium with cameras, expensive when separated [S17]; fleet renewal: happiness up, air up slightly, traffic does not move on its own [S20].',
      why:'Yerevan has enough buses, the mayor says, but they sit in the same jams as cars because bus lanes are missing; the first continuous one opened on Mashtots Avenue in July 2025.',
      src:['https://armenpress.am/en/article/1260040','https://www.yerevan.am/en/news/ert-ewekowt-yan-kazmakerpman-p-op-okhowt-yownner-transportayin-mijots-neri-aveli-anargel-ert-ewekowt/']},
    {id:'parking',name:'Paid parking',levels:3,cls:'cheap',upkeep:.5,fees:3,air:1,happy:-2,needs:null,
      side:'Earns fees; drivers grumble. Level 3 is demand pricing.',
      rule:'transport.md §3: paid parking is cheap and earns money (income about x3 [S23]); happiness small minus on switch-on; demand pricing cuts circling and its emissions ~30% [S37].',
      why:'Until 2023 a whole year of parking in Yerevan cost 12,000 AMD, so parking all day in the centre was almost free; after the 2024 tariff annual permits fell from about 45,000 to about 7,700.',
      src:['https://fip.am/39670']},
    {id:'park',name:'Park & trees',levels:3,cls:'medium',upkeep:.5,fees:0,air:3,happy:5,needs:null,
      side:'Needs watering: level 1 irrigation and trees, then urban forest. Softens heat waves here.',
      rule:'environment.md §2: urban forest is medium cost, needs irrigation first; green up, air small plus, happiness up.',
      why:'Yerevan has 8.3 m² of public green per resident, below the WHO minimum of 9, after trees were felled for fuel in the 1990s and most parks were leased to businesses.',
      src:['https://www.ecolur.org/en/news/cities/15886/','https://www.mdpi.com/2073-4433/15/4/473','https://www.ecolur.org/en/news/cities/15941/']},
    {id:'dust',name:'Dust control',levels:3,cls:'cheap',upkeep:.5,fees:1,air:4,happy:1,needs:null,
      side:'Sensors on building sites, then fines. Fines bring a little money.',
      rule:'environment.md §1: construction dust enforcement is cheap, air small to medium plus, budget plus from fines.',
      why:'Dust broke Armenia\'s limit in 28% of Yerevan\'s 2024 observations, with about 300 high-rises under construction and a 70,000 AMD fine far below the 2-4 million AMD cost of netting a site.',
      src:['https://www.ecolur.org/en/news/air/15860/','https://jam-news.net/smoke-and-dust-across-city-tackling-air-pollution-in-yerevan/','https://evnreport.com/?p=43731']},
    {id:'bike',name:'Bike lanes',levels:3,cls:'medium',upkeep:.5,fees:0,air:2,happy:3,needs:null,
      side:'',
      rule:'transport.md §7: bike-lane network is medium cost and slow to build up; air and happiness up.',
      why:'In 2022 Yerevan\'s street network had no designated bike or scooter lanes, so riders use pavements and clash with people on foot.',
      src:['https://evnreport.com/?p=18384','https://evnreport.com/?p=23927']},
    {id:'waste',name:'Waste sorting',levels:3,cls:'medium',upkeep:1,fees:0,air:1,happy:6,needs:null,
      side:'Bins, then compost of food waste. Rubbish is what residents complain about most.',
      rule:'environment.md §4: source sorting + compost is medium cost, cuts landfill load over years; §6: garbage is the top resident concern (Gallup 2023), so its happiness weight is high.',
      why:'Garbage collection was Yerevan residents\' top concern in 2023 (33.4%); only 0.19% of the city\'s waste is sorted for recycling and about 57% is organic, and it goes to the Nubarashen dump, which is not a sanitary landfill.',
      src:['https://arka.am/en/news/society/gallup_poll_reveals_issues_most_concerning_yerevan_residents','https://openknowledge.worldbank.org/bitstreams/08fd0629-527b-4fe0-804f-bba4671a6b21/download','https://www.ecolur.org/en/news/waste/16235/']},
    {id:'water',name:'Leak repair',levels:3,cls:'expensive',upkeep:1,fees:0,air:0,happy:4,needs:null,
      side:'Slow, costly pipe work. Softens summer water cuts here.',
      rule:'environment.md §5: leak repair programme is expensive and slow, recovers part of the ~55% losses and can end rationing (Phnom Penh 72% to 6%).',
      why:'The sources that supply Yerevan gave about 24% less water, and about 55% of Armenia\'s piped water earns no revenue, so in summer 2026 some addresses in all 12 districts got water only 17 hours a day.',
      src:['https://www.ecolur.org/en/news/sos/16295/','https://arka.am/en/news/economy/17-hours-instead-of-24-hours-veolia-jur-names-4-reasons-for-changing-water-schedules-in-armenia','https://www.bancomundial.org/content/dam/theworldbankgroupasset/document/2026/Armenia%20Water%20Compact_Final.pdf']},
    {id:'metro',name:'Metro station',levels:3,cls:'very',upkeep:2,fees:0,air:4,happy:10,needs:{id:'bus',lvl:1},
      side:'Needs a bus lane first: feeder buses bring the riders.',
      rule:'transport.md §2: metro station is very expensive (~107 bn AMD [S11]) and the ridership gain is tied to a bus hub [S13]; cuts car trips from the district.',
      why:'Yerevan\'s metro is one line of 10 stations and carries only about a fifth of validated public-transport trips; its 11th station, Ajapnyak, has slipped from 2024 to 2027.',
      src:['https://www.yerevan.am/en/transport-department/','https://yerevan.am/en/news/tareskzbits-minch-ew-marti-10-e-nerarhyal-tomsayin-hamakargi-shahagortsman-ent-ats-k-owm-vacharhvel-','https://arka.am/en/news/society/yerevan-mayor-explains-delay-in-construction-of-new-metro-station/','https://armenpress.am/en/article/1266945']}
  ],
  events:[
    {id:'smog',title:'Winter smog',text:'Cold air is trapped over {d}. Smoke and building dust hang in the streets.',
      a:{label:'Stop dusty building work for 3 days',coins:-25,happy:3,air:8,days:3},b:{label:'Let the sites carry on',coins:0,happy:-4,air:-8,days:3},
      rule:'environment.md §1: winter inversion event, all sources\' air effect stronger in winter.',
      why:'Winter inversions over Yerevan lasted more than 90 days in 2024, trapping dust and smoke; City Hall reported an average PM2.5 AQI of 142 in November 2025.',
      src:['https://www.ecolur.org/en/news/air/15860/','https://arka.am/en/news/society/yerevan-city-hall-air-quality-in-november-unhealthy-for-sensitive-groups']},
    {id:'court',title:'Court stops parking fees',text:'A court suspends the parking tariff. Drivers in {d} park for free.',
      a:{label:'Appeal and re-vote the tariff',coins:-25,happy:-2,days:3},b:{label:'Leave parking free for now',coins:0,happy:3,stop:'parking',days:5},
      rule:'transport.md §3: risk event "court annuls tariff": parking income drops to zero until the council re-votes [S26, S22].',
      why:'Yerevan\'s courts annulled the 2024 parking tariff rise and suspended the 2025 decision, and parking was reported free until a new one.',
      src:['https://www.pan.am/en/323133','https://arka.am/en/news/society/deputy-mayor-raising-the-price-of-parking-on-red-lines-in-yerevan-helped-avoid-shameful-situation-']},
    {id:'strike',title:'Bus drivers strike',text:'Drivers on the {d} routes stop work over pay and the new rules.',
      a:{label:'Talk and raise their pay',coins:-30,happy:2,days:3},b:{label:'Dismiss the strikers',coins:0,happy:-6,days:4},
      rule:'transport.md §1: unified ticket side effect: strike risk [S4].',
      why:'During the 2024 fare and cash reform Yerevan bus drivers struck on 3 December; 32 were dismissed and then reinstated.',
      src:['https://jam-news.net/yerevans-transport-reform-whats-changing-and-why-its-stirring-discontent/']},
    {id:'inspect',title:'Fare dodgers',text:'Many riders in {d} board without paying.',
      a:{label:'Send fare inspectors',coins:35,happy:-3,days:3},b:{label:'Let it be',coins:0,happy:0,days:2},
      rule:'transport.md §1: unified ticket + inspectors: fare income +40-75% [S7]; temporary happiness drop [S4].',
      why:'When Yerevan tightened fare controls in April 2026, daily fare income rose from about 37 to about 65 million AMD, so many rides had gone unpaid.',
      src:['https://arka.am/en/news/society/yerevan-public-transport-daily-collections-nearly-double-following-tightened-controls-avinyan/']},
    {id:'dustalarm',title:'Dust alarm on a building site',text:'A sensor on a high-rise site in {d} shows red.',
      a:{label:'Fine the builder and stop the site',coins:10,happy:2,air:5,days:3},b:{label:'Look the other way',coins:0,happy:-3,air:-5,days:3},
      rule:'environment.md §1: construction dust enforcement; sensors flag at 35 µg/m³; fine is small compared with the cost of netting.',
      why:'Yerevan put dust sensors on 184 building sites by December 2025, but the 70,000 AMD fine is tiny next to the 2-4 million AMD cost of netting a site.',
      src:['https://evnreport.com/?p=43731']},
    {id:'lease',title:'Café wants the park',text:'A business asks to renew its lease on park land in {d}.',
      a:{label:'Take the park back',coins:-30,happy:6,air:2,days:4},b:{label:'Renew the lease',coins:30,happy:-3,days:4},
      rule:'environment.md §2: reclaim leased park: cheap money, high political cost, budget minus lease income; green and happiness plus.',
      why:'The city\'s greening agency says 90% or more of Yerevan\'s parks are leased to businesses; over half of Ring Park was occupied by about 100 of them by 2020.',
      src:['https://www.ecolur.org/en/news/cities/15941/','https://evnreport.com/?p=47509']},
    {id:'scooter',title:'Scooter crashes',text:'Shared scooters in {d} keep hitting people on the pavements.',
      a:{label:'Night ban and a 20 km/h cap',coins:0,happy:3,days:4},b:{label:'Leave it to the operators',coins:0,happy:-4,days:4},
      rule:'transport.md §7: scooter rules (night ban + speed cap) are free; Helsinki injuries −64% [S68].',
      why:'Shared scooters came to Yerevan in 2021 with no lanes to ride in; one hospital saw 38 scooter casualties in five months of 2022.',
      src:['https://evnreport.com/?p=18384','https://evnreport.com/?p=23927']},
    {id:'watercut',title:'Summer water cuts',text:'Taps in {d} run dry at night. Water comes only 17 hours a day.',shield:'water',
      a:{label:'Send water trucks',coins:-30,happy:-2,days:4},b:{label:'Ask people to store water',coins:0,happy:-8,days:4},
      rule:'environment.md §5: water stress meter: supply down ~24%, summer rationing (17 h) gives happiness minus; leak repair can end rationing.',
      why:'The sources that supply Yerevan gave about 24% less water, so from May to September 2026 some addresses in all 12 districts got water only from 07:00 to midnight.',
      src:['https://www.ecolur.org/en/news/sos/16295/','https://arka.am/en/news/economy/17-hours-instead-of-24-hours-veolia-jur-names-4-reasons-for-changing-water-schedules-in-armenia']},
    {id:'landfill',title:'Landfill fire',text:'The Nubarashen landfill is burning. Smoke drifts over {d}.',at:'Nubarashen',
      a:{label:'Send every fire crew now',coins:-40,happy:-1,air:-4,days:3},b:{label:'Let it burn out',coins:0,happy:-6,air:-15,days:5},
      rule:'environment.md §4: landfill fire event while the landfill is not upgraded: air big minus for days, budget minus for firefighting.',
      why:'The Nubarashen landfill takes 1,000-1,200 tonnes a day into an open dump used since the 1950s, where organic waste gives off gas and can catch fire by itself.',
      src:['https://www.ecolur.org/en/news/waste/16235/']},
    {id:'heat',title:'Heat wave',text:'A heat wave sits over {d}. Streets bake and people stay indoors.',shield:'park',
      a:{label:'Open cooling centres and water points',coins:-20,happy:-1,days:3},b:{label:'Wait for cooler days',coins:0,happy:-6,days:3},
      rule:'environment.md §5: heat-wave event, worse in low-green districts, softened by trees and cheap cooling centres (Ahmedabad heat plan).',
      why:'Yerevan\'s summer heatwave period grew by about 40 days from 1981 to 2013, and the city has 8.3 m² of public green per resident, under the WHO minimum of 9.',
      src:['https://www.mdpi.com/2413-8851/10/5/257','https://www.ecolur.org/en/news/cities/16472/']}
  ]
};
// ---------- end of the data table ----------

const cyClamp=(v,a,b)=>Math.max(a,Math.min(b,v)),cyN=dists.length,cyIdx={};dists.forEach((d,i)=>{cyIdx[d.name]=i;});
const cyBuild=id=>CITY.builds.find(b=>b.id===id);CITY.builds.forEach(b=>{if(!b.price)b.price=CITY.price[b.cls]||CITY.price.medium;});const cyMax=b=>Math.min(b.levels||CITY.maxLevel,b.price.length);
// model roads inside each district (road midpoint inside the district outline), and district areas in km2
const cyRoadD=(()=>{const a=new Int8Array(roads.length).fill(-1);roads.forEach(r=>{const m=r.p[r.p.length>>1];for(let i=0;i<cyN;i++)if(inside(m,dists[i].p)){a[r.k]=i;break;}});return a;})();
const cyArea=dists.map(d=>{let s=0;const p=d.p;for(let i=0,j=p.length-1;i<p.length;j=i++)s+=p[j][0]*p[i][1]-p[i][0]*p[j][1];return Math.max(.1,Math.abs(s)/2e6);});
// MODEL: per district, T = flow-weighted average of speed / free-flow speed over the rush (0-100); dens = car-km per km2 weighted by how slow they are
const cyCache={};
function cyModel(p,i){const key=p+':'+i;if(cyCache[key])return cyCache[key];const s=D.periods[p].scen[i],nu=new Float64Array(cyN),de=new Float64Array(cyN),sl=new Float64Array(cyN);
  for(const r of roads){const d=cyRoadD[r.k];if(d<0)continue;const f=(B36.indexOf(s.flows[r.k*2])*36+B36.indexOf(s.flows[r.k*2+1]))*10;if(!(f>0))continue;
    let a=0,c=0;for(let tt=0;tt<NT;tt++){const v=digit(s.speeds,r.k,tt);if(v<0)continue;a+=(v+.5)/10;c++;}if(!c)continue;a/=c;nu[d]+=f*a;de[d]+=f;sl[d]+=f*r.L/1000*(1-a);}
  return cyCache[key]=dists.map((d,j)=>({T:de[j]?100*nu[j]/de[j]:100,dens:sl[j]/cyArea[j]}));}
const CY_REF=Math.max(1,...cyModel('am',0).map(x=>x.dens));
// state helpers (state lives in g.city, see econ.js)
const cyLv=(name,id)=>{const o=gc.b[name];return o?cyClamp(o[id]|0,0,cyMax(cyBuild(id))):0;};
const cyLive=name=>gc.mods.filter(m=>m.d===name&&g.day<=m.till);
const cyMood=name=>cyLive(name).reduce((a,m)=>a+(+m.v||0),0),cyAirMod=name=>cyLive(name).reduce((a,m)=>a+(+m.a||0),0),cyStopped=(name,id)=>cyLive(name).some(m=>m.s===id);
// GAME RULES: air, happiness, tax of one district. extra = {id:+1} to preview one more level.
function cyStat(name,extra){const m=cyModel(per,cur)[cyIdx[name]];let aUp=0,hUp=0;
  CITY.builds.forEach(b=>{const l=cyLv(name,b.id)+((extra&&extra[b.id])||0);aUp+=l*b.air;hUp+=l*b.happy;});
  const air=cyClamp(100-CITY.airSpan*m.dens/CY_REF+aUp+cyAirMod(name),0,100),happy=cyClamp(CITY.wTraffic*m.T+CITY.wAir*air+hUp+cyMood(name),0,100),pop=CITY.pop[name]||0;
  return {name,pop,T:m.T,air,happy,tax:pop/CITY.taxPer*happy/100};}
const cyNames=dists.map(d=>d.name).filter(n=>CITY.pop[n]).sort((a,b)=>CITY.pop[b]-CITY.pop[a]);
const cyAll=()=>cyNames.map(n=>cyStat(n));
function cySum(){const A=cyAll();let pop=0,h=0,a=0,tax=0;A.forEach(s=>{pop+=s.pop;h+=s.happy*s.pop;a+=s.air*s.pop;tax+=s.tax;});return {pop,happy:h/pop,air:a/pop,tax,A};}
const cyEach=f=>{let t=0;cyNames.forEach(n=>CITY.builds.forEach(b=>{t+=f(b,cyLv(n,b.id),n);}));return t;};
cityEco.tax=()=>Math.round(cySum().tax);
cityEco.fees=()=>Math.round(cyEach((b,l,n)=>cyStopped(n,b.id)?0:l*b.fees));
cityEco.upkeep=()=>Math.round(cyEach((b,l)=>l*b.upkeep));
cityEco.levels=()=>cyEach((b,l)=>l);
cityEco.happy=()=>Math.round(cySum().happy);
cityEco.of=name=>cyIdx[name]===undefined?0:Math.round(cyStat(name).happy);

// ---------- events: which one and where depend only on the day number ----------
const cyHash=n=>{let x=Math.imul(n|0,0x9E3779B1)>>>0;x^=x>>>15;x=Math.imul(x,0x85EBCA6B)>>>0;x^=x>>>13;x=Math.imul(x,0xC2B2AE35)>>>0;return (x^(x>>>16))>>>0;};
const cyEventFor=day=>{const h=cyHash(day),E=CITY.events[h%CITY.events.length];return {day,i:E.id,d:E.at&&CITY.pop[E.at]?E.at:cyNames[(h>>>8)%cyNames.length],done:0};};
// an answer as it lands in a district: a shield build there softens its bad happiness and air
const cyAdj=(E,c,d)=>{if(!E.shield)return c;const b=cyBuild(E.shield),l=cyLv(d,E.shield);if(!b||!l)return c;const f=1-l/(cyMax(b)+1),o=Object.assign({},c);if(o.happy<0)o.happy=Math.round(o.happy*f);if(o.air<0)o.air=Math.round(o.air*f);o.soft=b.name+' level '+l;return o;};
const cyEv=()=>{const e=gc.ev;if(!e)return null;const E=CITY.events.find(x=>x.id===e.i);return E&&cyIdx[e.d]!==undefined?E:null;};
const cyEffect=(c,d)=>{const x=[];if(c.soft)x.push('softened by '+c.soft);if(c.coins)x.push((c.coins>0?'+':'−')+Math.abs(c.coins)+' coins');const y=[];if(c.happy)y.push('happiness '+(c.happy<0?'−':'+')+Math.abs(c.happy));if(c.air)y.push('air '+(c.air<0?'−':'+')+Math.abs(c.air));if(c.stop){const b=cyBuild(c.stop);y.push((b?b.name.toLowerCase():c.stop)+' fees stop');}
  if(y.length)x.push(d+' '+y.join(', ')+' for '+c.days+' days');return x.join(' · ')||'No change';};
cityEco.day=function(day){gc.mods=gc.mods.filter(m=>day<=m.till);
  if(gc.ev&&gc.ev.done&&day>gc.ev.day+CITY.eventEvery-1)gc.ev=null;
  if(day%CITY.eventEvery===0&&!(gc.ev&&!gc.ev.done)){gc.ev=cyEventFor(day);const E=cyEv();if(!E){gc.ev=null;return '';}return 'City event: '+E.title+' in '+gc.ev.d+'. Open City to answer.';}
  return '';};
function cityChoose(k){const E=cyEv(),e=gc.ev;if(!E||e.done)return;const c=cyAdj(E,k===2?E.b:E.a,e.d);
  if(c.coins<0&&!pay(-c.coins))return;if(c.coins>0)g.coins+=c.coins;
  if(c.happy||c.air||c.stop)gc.mods.push({d:e.d,v:c.happy||0,a:c.air||0,s:c.stop||'',till:g.day+c.days-1,t:E.title});e.done=k===2?2:1;save();hud(E.title+': '+cyEffect(c,e.d)+'.');}
function cityBuy(name,id){const b=cyBuild(id);if(!b||cyIdx[name]===undefined)return;const l=cyLv(name,id);if(l>=cyMax(b))return;
  if(b.needs&&cyLv(name,b.needs.id)<b.needs.lvl){hud(b.name+' needs '+cyBuild(b.needs.id).name+' level '+b.needs.lvl+' in '+name+' first.');return;}
  if(!pay(b.price[l]))return;(gc.b[name]||(gc.b[name]={}))[id]=l+1;save();hud('Built: '+b.name+' level '+(l+1)+' in '+name+'.');}

// ---------- UI: a fourth tab "City", built here ----------
(function(){const st=document.createElement('style');st.id='cyStyle';st.textContent=
'.tabs{gap:2px;overflow-x:auto;scrollbar-width:none}.tabs::-webkit-scrollbar{display:none}.tabs button{padding:12px 9px;min-height:44px;white-space:nowrap;flex:0 0 auto}'+
'#gHud{cursor:pointer;pointer-events:auto;min-height:44px}'+
'#pane-city .cyHelp{padding:10px 0 2px}'+
'#pane-city .cySum{grid-template-columns:repeat(4,minmax(0,1fr));margin-top:10px}#pane-city .cySum b{font-size:clamp(19px,5.4vw,26px)}#pane-city .cySum div{min-width:0}#pane-city .cySum span{font-size:11.5px}'+
'@media (max-width:99999px){#pane-city .cySum{grid-template-columns:repeat(2,minmax(0,1fr))}#pane-city .cySum div:nth-child(3){padding-left:0;border-left:0}#pane-city .cySum div:nth-child(n+3){border-top:1px solid var(--rule)}}'+
'.cyInc{padding:6px 0 4px;font-variant-numeric:tabular-nums}.cyInc b{color:var(--paper)}'+
'.cyD{min-height:44px}.cyD .pc{font-size:19px;color:var(--good)}.cyD .pc small{display:block;font-family:var(--body);font-weight:400;font-size:11px;color:var(--muted);letter-spacing:0;text-align:right}'+
'.cyD[aria-expanded="true"]{background:rgba(255,171,61,.07);border-left-color:var(--apricot)}'+
'.cyBars{grid-column:1/-1;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:10px;margin-top:4px}'+
'.cyBars span{display:flex;justify-content:space-between;font-size:11.5px;color:var(--muted);font-weight:600}.cyBars span b{color:var(--paper);font-variant-numeric:tabular-nums}'+
'.cyBars i{display:block;height:6px;border-radius:3px;background:rgba(246,237,230,.1);overflow:hidden;margin-top:3px}.cyBars i u{display:block;height:100%;border-radius:3px;transition:width .5s}'+
'.cyBox{padding:12px 20px 16px 17px;border-bottom:1px solid var(--rule);border-left:3px solid var(--apricot);background:rgba(255,171,61,.04);display:grid;gap:10px}'+
'@media (max-width:899px){.cyBox{padding-right:16px;padding-left:13px}.cyD{padding-left:13px;padding-right:16px}}'+
'.cyB{display:grid;grid-template-columns:minmax(0,1fr) auto;gap:2px 10px;align-items:center;width:100%;text-align:left;min-height:56px;padding:9px 12px;border-radius:14px;border:2px solid var(--tuff);background:rgba(21,17,26,.5);color:var(--paper);cursor:pointer;box-shadow:0 4px 0 rgba(0,0,0,.4);transition:transform .08s,box-shadow .08s}'+
'.cyB:active{transform:translateY(3px);box-shadow:0 1px 0 rgba(0,0,0,.4)}'+
'.cyB .t{font-family:var(--display);font-weight:700;font-size:15.5px;letter-spacing:-.01em}.cyB .t em{font-style:normal;color:var(--apricot);letter-spacing:2px;margin-left:6px;white-space:nowrap}.cyB .t em s{text-decoration:none;color:rgba(246,237,230,.22)}'+
'.cyB .e{grid-column:1;font-size:12px;color:var(--muted);line-height:1.3}.cyB .e b{color:var(--good);font-weight:700}.cyB .e b.neg{color:var(--bad)}'+
'.cyB .p{grid-row:1/3;grid-column:2;font-family:var(--display);font-weight:800;font-size:15px;color:var(--basalt);background:var(--apricot);border-radius:10px;padding:7px 10px;white-space:nowrap;box-shadow:0 3px 0 #a8650e}'+
'.cyB.no .p{background:rgba(246,237,230,.14);color:var(--muted);box-shadow:none}.cyB.max{border-color:var(--good);cursor:default}.cyB.max .p{background:none;color:var(--good);box-shadow:none}'+
'.cyWhy{font-size:12px;color:var(--muted);margin:-4px 2px 0;line-height:1.35}.cyWhy a,.cyEv a{color:var(--tuff);display:inline-block;padding:6px 0}'+
'.cyMood{font-size:12px;color:var(--apricot);font-weight:600}'+
'.cyEv{margin:10px 0 6px;padding:12px 14px 14px;border:2px solid var(--apricot);border-radius:16px;background:rgba(255,171,61,.09)}'+
'.cyEv h3{font-family:var(--display);font-weight:800;font-size:19px;letter-spacing:-.02em;margin:0 0 2px}.cyEv h3 small{font-family:var(--body);font-weight:600;font-size:11.5px;color:var(--apricot);letter-spacing:.04em;text-transform:uppercase;display:block;margin-bottom:2px}'+
'.cyEv p{font-size:14px;margin:0 0 4px;color:#dccfd0}.cyEv .btns{display:grid;gap:10px;margin:10px 0 0}.cyEv .btn{text-align:left;min-height:48px;width:100%}.cyEv .btn small{display:block;font-weight:600;font-size:12px;opacity:.85}'+
'.cyEv.done{border-color:var(--rule);background:none}';
  document.head.appendChild(st);})();
const cyCol=v=>v>=66?'var(--good)':v>=45?'var(--apricot)':'var(--bad)';
const cyBar=(lab,v)=>'<div><span>'+lab+' <b>'+Math.round(v)+'</b></span><i><u style="width:'+cyClamp(v,0,100).toFixed(0)+'%;background:'+cyCol(v)+'"></u></i></div>';
const cyF1=v=>(Math.round(v*10)/10).toFixed(1),cyS=v=>(v<0?'−':'+')+(Number.isInteger(Math.abs(v))?Math.abs(v):cyF1(Math.abs(v)));
const cySrc=(why,src)=>{const ok=(src||[]).filter(u=>/^https?:\/\//.test(u));return why?esc(why)+ok.map((u,i)=>' <a href="'+esc(u)+'" target="_blank" rel="noopener">Source'+(ok.length>1?' '+(i+1):'')+'</a>').join(''):'';};
let cyOpen='',cyPane=null;
function cyBuildHTML(name){const s0=cyStat(name);let h='<div class="cyBox" id="cyBox">';
  const md=cyLive(name);if(md.length)h+='<div class="cyMood">'+md.map(m=>esc(m.t)+': '+[m.v?'happiness '+cyS(m.v):'',m.a?'air '+cyS(m.a):'',m.s&&cyBuild(m.s)?cyBuild(m.s).name.toLowerCase()+' fees stopped':''].filter(Boolean).join(', ')+', '+(m.till-g.day+1)+' day'+(m.till-g.day?'s':'')+' left').join(' · ')+'</div>';
  CITY.builds.forEach(b=>{const l=cyLv(name,b.id),mx=cyMax(b),full=l>=mx,lock=!full&&b.needs&&cyLv(name,b.needs.id)<b.needs.lvl,cant=!full&&(lock||g.coins<b.price[l]);
    const eff=[];if(b.air)eff.push('Air '+cyS(b.air));if(b.happy)eff.push('Happiness '+cyS(b.happy));if(b.fees)eff.push('fees +'+b.fees+' a day'+(cyStopped(name,b.id)?' (stopped now)':''));if(b.upkeep)eff.push('upkeep '+b.upkeep+' a day');
    let net='';if(!full){const x={};x[b.id]=1;const dv=cyStat(name,x).tax-s0.tax+(cyStopped(name,b.id)?0:b.fees)-b.upkeep;const r=Math.round(dv*10)/10;net=' <b class="'+(dv<0?'neg':'')+'">Here: about '+cyS(r)+' coin'+(Math.abs(r)===1?'':'s')+' a day.</b>';}
    h+='<button type="button" class="cyB'+(full?' max':cant?' no':'')+'" data-b="'+b.id+'"'+(full?' aria-disabled="true"':'')+' aria-label="'+esc(b.name)+', level '+l+' of '+mx+(full?', finished':', next level costs '+b.price[l]+' coins')+'"><span class="t">'+esc(b.name)+'<em aria-hidden="true">'+'●'.repeat(l)+'<s>'+'●'.repeat(mx-l)+'</s></em></span><span class="p">'+(full?'Max':b.price[l]+' coins')+'</span><span class="e">Each level: '+eff.join(' · ')+'.'+(lock?' Needs '+esc(cyBuild(b.needs.id).name)+' level '+b.needs.lvl+' first.':net)+(b.side?' '+esc(b.side):'')+'</span></button>';
    const w=cySrc(b.why,b.src);if(w)h+='<div class="cyWhy">Why: '+w+'</div>';});
  return h+'</div>';}
function cityRender(){if(!cyPane)return;const S=cySum(),p=incomeParts(),E=cyEv(),e=gc.ev,rush=per==='am'?'morning':'evening';let h='';
  if(E){const txt=esc(E.text.replace('{d}',e.d)),w=cySrc(E.why,E.src);
    if(!e.done)h+='<div class="cyEv" id="cyEv"><h3><small>City event · day '+e.day+'</small>'+esc(E.title)+' in '+esc(e.d)+'</h3><p>'+txt+'</p>'+(w?'<p class="small">Why: '+w+'</p>':'')+'<div class="btns"><button type="button" class="btn main" data-ev="1">'+esc(E.a.label)+'<small>'+cyEffect(cyAdj(E,E.a,e.d),e.d)+'</small></button><button type="button" class="btn" data-ev="2">'+esc(E.b.label)+'<small>'+cyEffect(cyAdj(E,E.b,e.d),e.d)+'</small></button></div></div>';
    else{const c=cyAdj(E,e.done===2?E.b:E.a,e.d);h+='<div class="cyEv done" id="cyEv"><h3><small>City event · day '+e.day+' · answered</small>'+esc(E.title)+' in '+esc(e.d)+'</h3><p>You chose: '+esc(c.label)+'. '+cyEffect(c,e.d)+'.</p></div>';}}
  h+='<div class="live cySum"><div><b>'+num(S.pop)+'</b><span>people · real, census-based zones</span></div><div><b style="color:'+cyCol(S.happy)+'">'+Math.round(S.happy)+'</b><span>happiness, 0–100 · game rule</span></div><div><b style="color:'+cyCol(S.air)+'">'+Math.round(S.air)+'</b><span>air, 0–100 · game rule</span></div><div><b style="color:var(--'+(p.total<0?'bad':'good')+')">'+sgn(p.total)+'</b><span>coins a day</span></div></div>';
  h+='<p class="small cyInc">A day pays: base <b>20</b> + stars <b>'+p.stars+'</b> + city rule <b>'+p.rule+'</b> + district tax <b>'+num(p.tax)+'</b>'+(p.fees?' + fees <b>'+p.fees+'</b>':'')+' − upkeep <b>'+p.upkeep+'</b> = <b>'+sgn(p.total)+'</b></p>';
  h+='<div class="rows">';S.A.forEach(s=>{const on=cyOpen===s.name;
    h+='<button type="button" class="row cyD" data-d="'+esc(s.name)+'" aria-expanded="'+on+'"><span class="nm">'+esc(s.name)+'<small>'+num(s.pop)+' people</small></span><span class="pc">+'+cyF1(s.tax)+'<small>tax a day</small></span><span class="cyBars">'+cyBar('Happy',s.happy)+cyBar('Air',s.air)+cyBar('Traffic',s.T)+'</span></button>';
    if(on)h+=cyBuildHTML(s.name);});
  h+='</div><p class="small cyHelp">Upgrades change air, happiness and income by game rules. Traffic numbers change only with the simulated city rules. Coins and prices are game rules.</p>';
  h+='<p class="small cyHelp">Real: people per district. Model: the traffic bar, which is the average speed in the '+rush+' rush as a share of the free speed on the model roads inside the district, with '+(cur?esc(D.text[cur].short)+' in force':'no city rule in force')+'. Game rules: air, happiness, tax, fees, upkeep and events. Each upgrade and event names the real Yerevan problem behind it, with sources; the sizes of its effects are game rules. Tap a district to build.</p>';
  cyPane.innerHTML=h;}
function cyGoTab(){const sh=(()=>{try{return ygShell;}catch(e){return null;}})();
  if(sh&&sh.openPanel)sh.openPanel('city');else{const b=document.querySelector('.tabs button[data-tab="city"]');if(b)b.click();}}
(function(){const tabs=document.querySelector('#cityPanel .tabs'),first=$('pane-jx');if(!tabs||!first)return;
  const b=document.createElement('button');b.setAttribute('role','tab');b.dataset.tab='city';b.setAttribute('aria-selected','false');b.textContent='City';
  const jb=tabs.querySelector('button[data-tab="jx"]');tabs.insertBefore(b,jb?jb.nextSibling:null);
  cyPane=document.createElement('div');cyPane.className='pane';cyPane.id='pane-city';first.parentNode.insertBefore(cyPane,first.nextSibling);
  // same wiring as game5.js, for all four tabs
  const all=()=>document.querySelectorAll('.tabs button');all().forEach(x=>x.onclick=()=>{all().forEach(y=>y.setAttribute('aria-selected',y===x));document.querySelectorAll('.pane').forEach(p=>p.classList.toggle('on',p.id==='pane-'+x.dataset.tab));if(x.dataset.tab==='city')cityRender();});
  cyPane.addEventListener('click',ev=>{const t=ev.target;if(t.closest('a'))return;
    const eb=t.closest('[data-ev]');if(eb){cityChoose(+eb.dataset.ev);return;}
    const bb=t.closest('.cyB');if(bb){if(!bb.classList.contains('max'))cityBuy(cyOpen,bb.dataset.b);return;}
    const db=t.closest('.cyD');if(db){cyOpen=cyOpen===db.dataset.d?'':db.dataset.d;cityRender();}});
  const ab=tabs.querySelector('button[data-tab="about"]');if(ab&&/About the model/.test(ab.textContent)){ab.textContent='About';ab.setAttribute('aria-label','About the model');}   // four tabs must fit 390 px
  // the coin chip opens the City tab
  const gh=$('gHud');if(gh){gh.setAttribute('role','button');gh.tabIndex=0;gh.setAttribute('aria-label','City budget. Open the City page');gh.addEventListener('click',()=>cyGoTab());gh.addEventListener('keydown',e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();cyGoTab();}});}
  // the About page: say what the city layer is
  const h3=[...document.querySelectorAll('#pane-about h3')].find(x=>/game money/i.test(x.textContent)),ul=h3&&h3.nextElementSibling;
  if(ul&&ul.tagName==='UL'){const li=document.createElement('li');li.id='cyAbout';
    li.textContent='The City page: people per district are real (census-based zones). The traffic bar is the model: average speed as a share of free speed on the model roads inside the district, weighted by cars. Everything else is a game rule: air falls with slow car-kilometres per square kilometre and changes with upgrades and events; happiness = '+CITY.wTraffic+' × traffic + '+CITY.wAir+' × air + upgrades + events; tax a day = people ÷ '+num(CITY.taxPer)+' × happiness ÷ 100; every built level costs upkeep. Upgrades and events never change the traffic numbers.';ul.appendChild(li);}
})();
cityEco.render=()=>{if(cyPane&&cyPane.classList.contains('on'))cityRender();};
// ---------- helpers for other files ----------
// cityFocus(name): open the City page with that district expanded. Returns true if the district exists.
function cityFocus(name){if(cyIdx[name]===undefined||!CITY.pop[name])return false;cyOpen=name;cyGoTab();cityRender();
  const el=[...cyPane.querySelectorAll('.cyD')].find(x=>x.dataset.d===name);if(el&&el.scrollIntoView)try{el.scrollIntoView({block:'start',behavior:'auto'});}catch(e){}return true;}
// cityDistrictAt(x,y): district name at a world point in metres with y up — the frame of roads[].p, dists and the three.js world (x, -blobY). Null outside the city.
function cityDistrictAt(x,y){for(let i=0;i<cyN;i++)if(inside([x,y],dists[i].p))return dists[i].name;return null;}

// ================= landmark models from published dimensions (heights: TV tower 311.7 m, Mother Armenia 51 m with a 22 m statue, Cascade 302 m long with 5 terraces rising 118 m, cathedral 54 m; the Opera's height is an estimate) =================
const LK=JSON.parse($('lk').textContent);let lmkData=null;
function lmk3d(){if(lmkData)return lmkData;const o=[],ring=(c,r,z,n,rot)=>{const p=[];for(let i=0;i<n;i++){const a=(rot||0)+i/n*Math.PI*2;p.push([c[0]+Math.cos(a)*r,-c[1]+Math.sin(a)*r,z]);}return p;},
    add=(c,r,z0,z1,n,col,rot)=>o.push({p:ring(c,r,z0,n,rot),h:z1-z0,c:col});
  const R=[224,62,52],W=[246,246,246],G=[120,124,132];
  // TV tower: lattice base to the 71 m deck, banded shaft, antenna
  add(LK.tv,30,0,36,4,R,.78);add(LK.tv,21,36,71,4,W,.78);add(LK.tv,13,71,81,14,G);[[81,120,R,7.5],[120,160,W,6.2],[160,200,R,5],[200,240,W,3.6],[240,280,R,2.4],[280,311.7,W,1.3]].forEach(s=>add(LK.tv,s[3],s[0],s[1],4,s[2],.78));
  // Mother Armenia: basalt pedestal 29 m, copper statue 22 m
  add(LK.mother,15,0,29,4,[74,70,78],.78);add(LK.mother,4,29,44,10,[186,128,88]);add(LK.mother,2.6,44,51,10,[186,128,88]);add([LK.mother[0]+3,LK.mother[1]],.7,36,54,6,[200,150,110]);
  // Cascade: five terraces rising to 118 m
  LK.cascade.forEach((q,i)=>o.push({p:q.map(v=>[v[0],-v[1],0]),h:118*(i+1)/5,c:i%2?[236,230,218]:[248,244,234]}));
  // Cathedral: drum and pointed dome above the main body (body set to 25 m), total 54 m
  add(LK.cath,11,25,40,12,[232,156,96]);[[40,45,10],[45,49,7],[49,52,4],[52,54,1.5]].forEach(s=>add(LK.cath,s[2],s[0],s[1],12,[214,128,72]));
  // Opera: low dome over the round hall (body set to 30 m, an estimate)
  add(LK.opera,24,30,34,24,[150,140,150]);add(LK.opera,15,34,37,24,[150,140,150]);
  return lmkData=o;}
const LKN=[{n:'TV tower · 312 m',c:LK.tv,z:330},{n:'Mother Armenia · 51 m',c:LK.mother,z:70},{n:'Cascade',c:LK.cascade[2][0],z:90},{n:'Cathedral · 54 m',c:LK.cath,z:70},{n:'Opera',c:LK.opera,z:55}];
const buildings0=buildings;buildings=function(){const first=!bldData,b=buildings0();if(first)LM.forEach(l=>{if(/Gregory the Illuminator Cathedral/.test(l.n))b[l.i].h=25;else if(/Opera/.test(l.n))b[l.i].h=30;});return b;};
const layers0=layers;layers=function(){const L=layers0();if(mode!=='city'||viewMode!=='city'||!bldOn)return L;const cart=COORDINATE_SYSTEM.CARTESIAN,lab=L.pop();
  L.push(new SolidPolygonLayer({id:'lmk3d',data:lmk3d(),getPolygon:d=>d.p,extruded:true,getElevation:d=>d.h,getFillColor:d=>d.c,coordinateSystem:cart,modelMatrix:UP,material:{ambient:.5,diffuse:.6,shininess:16,specularColor:[90,90,90]}}));
  if(view.zoom>fitZoom()+.5)L.push(new TextLayer({id:'lmkn',data:LKN,getPosition:d=>[d.c[0],-d.c[1],d.z],getText:d=>d.n,getSize:11.5,getColor:[255,240,205,255],fontFamily:'Instrument Sans, system-ui, sans-serif',fontWeight:700,background:true,getBackgroundColor:[21,17,26,200],backgroundPadding:[5,2],characterSet:'auto',coordinateSystem:cart,modelMatrix:UP,parameters:{depthTest:false}}));
  L.push(lab);return L;};
window.__yt={go:(x,y,z,o)=>{touched=true;cam=null;setView({target:[x,-y,SLAB],zoom:z,rotationX:58,rotationOrbit:o||0});}};

// ================= traffic you can see in the city view: car models flowing on the real roads at street zoom (density and speed follow the city model's flows) =================
let carClock=0,carNear=null,carKey='';const CCOL=[[255,255,255],[255,89,94],[255,202,58],[138,201,38],[25,130,196],[255,146,76],[60,64,80]];
function cityCars(dtSec){carClock+=dtSec*3;if(view.zoom<fitZoom()+2.1||introP<1)return null;const tx=view.target[0],ty=view.target[1],R=Math.min(900,420/Math.pow(2,view.zoom+2)+260),key=Math.round(tx/120)+':'+Math.round(ty/120)+':'+Math.round(R/80)+':'+tripKey;
  if(key!==carKey){carKey=key;carNear=roads.filter(r=>r.L>25&&r.p.some(q=>Math.abs(q[0]-tx)<R&&Math.abs(q[1]-ty)<R));carNear.forEach(r=>{if(!r.cum){let c=[0];for(let i=1;i<r.p.length;i++)c.push(c[i-1]+Math.hypot(r.p[i][0]-r.p[i-1][0],r.p[i][1]-r.p[i-1][1]));r.cum={p:r.p,c:c,L:c[c.length-1]};}});}
  const body=[],cab=[],i0=scn();let n=0;
  for(const r of carNear){const dg=digit(S(i0).speeds,r.k,t);if(dg<0)continue;const v=Math.max(1,(dg+.5)/10*D.ff[r.k]/3.6),f=flowOf(i0,r.k);if(f<40)continue;const lanes=[3,3,2,1][r.c],L=r.cum.L,sp=Math.max(7.5/lanes*1.0,Math.min(400,v*3600/f)),N=Math.min(70,Math.floor(L/sp));
    for(let i=0;i<N&&n<900;i++){const d=((i*sp+carClock*v+(r.k*37%100)/100*sp)%L+L)%L,e=JXS.along(r.cum,d),ln=(i+r.k)%lanes,off=(ln-(lanes-1)/2)*3.1,x=e[0]+Math.sin(e[2])*off,y=e[1]-Math.cos(e[2])*off;
      if(Math.abs(x-tx)>R||Math.abs(y-ty)>R)continue;const cs=Math.cos(e[2]),sn=Math.sin(e[2]),q=(hl,hw,z,sh)=>{sh=sh||0;const ax=cs*hl,ay=sn*hl,bx=-sn*hw,by=cs*hw,ox=cs*sh,oy=sn*sh;return [[x+ox-ax-bx,y+oy-ay-by,z],[x+ox+ax-bx,y+oy+ay-by,z],[x+ox+ax+bx,y+oy+ay+by,z],[x+ox-ax+bx,y+oy-ay+by,z]];};
      body.push({p:q(2.2,.95,.25),c:CCOL[(i*7+r.k)%7]});cab.push({p:q(1.15,.86,1.0,-.2)});n++;}}
  return {body,cab};}
const layers1=layers;let carT=0;layers=function(){const L=layers1();if(mode!=='city')return L;if(view.zoom>fitZoom()+2.1){for(let i=0;i<L.length;i++){const id=L[i]&&L[i].id;if(id&&/^roads\d$/.test(id))L[i]=L[i].clone({widthScale:.42,getColor:[92,98,112,255],updateTriggers:{getColor:'street'}});else if(id==='trips')L[i]=L[i].clone({visible:false});}}const ts=performance.now(),c=cityCars(Math.min(.1,(ts-(carT||ts))/1000));carT=ts;if(!c||!c.body.length)return L;
  const cart=COORDINATE_SYSTEM.CARTESIAN,lab=L.pop(),m={ambient:.7,diffuse:.5,shininess:30,specularColor:[255,255,255]};
  L.push(new SolidPolygonLayer({id:'ccar',data:c.body,getPolygon:d=>d.p,extruded:true,getElevation:.75,getFillColor:d=>d.c,coordinateSystem:cart,modelMatrix:UP,material:m}),
    new SolidPolygonLayer({id:'ccab',data:c.cab,getPolygon:d=>d.p,extruded:true,getElevation:.55,getFillColor:[32,40,56],coordinateSystem:cart,modelMatrix:UP,material:m}));L.push(lab);return L;};
// ================= full-screen game layout on phones: the 3D view fills the screen, the panel is a sheet that slides over it =================
const SH=['peek','half','full'],dv=(window.CSS&&CSS.supports&&CSS.supports('height','1dvh'))?'dvh':'vh',SHV={peek:'88px',half:'48'+dv,full:'86'+dv};let sheet='half';
function setSheet(s){sheet=s;document.documentElement.style.setProperty('--sheet',SHV[s]);const st=document.querySelector('.story');if(st)st.scrollTop=0;$('grip').setAttribute('aria-expanded',s!=='peek');}
$('grip').onclick=()=>setSheet(SH[(SH.indexOf(sheet)+1)%3]);setSheet('half');

// ================= game shell: start menu, Menu button, panel as a closed sheet (phones) or drawer (desktop), crossroad title chip =================
// Runs last in the shared scope. Markup and CSS are in shell.html. Body classes: yg-menu (menu or a menu card is up), pn-open (panel showing),
// pn-city (panel shows the city pages even while a crossroad is live), pn-full (phone sheet at full height).
const ygShell=(()=>{
  const body=document.body,root=document.documentElement,story=document.querySelector('.story'),over=$('ygOver'),menuBtn=$('ygMenuBtn');
  if(!story||!over||!menuBtn)return null;
  const unit=(window.CSS&&CSS.supports&&CSS.supports('height','1dvh'))?'dvh':'vh',HEIGHTS={closed:'0px',half:'48'+unit,full:'80'+unit};
  let size='closed',panelMode='',lastFocus=null;
  const isOpen=()=>body.classList.contains('pn-open'),menuUp=()=>!over.hidden,focus=el=>{if(el)try{el.focus({preventScroll:true});}catch(e){}};

  // ---- panel: closed by default; setSheet keeps its name and now also knows 'closed' ----
  setSheet=function(s){if(s==='peek')s='half';if(!HEIGHTS[s])s='closed';size=s;try{sheet=s==='closed'?'half':s;}catch(e){}
    root.style.setProperty('--sheet',HEIGHTS[s]);body.classList.toggle('pn-full',s==='full');const gr=$('grip');if(gr)gr.setAttribute('aria-expanded',s==='full');};
  const grip=$('grip');if(grip){grip.onclick=()=>setSheet(size==='half'?'full':'half');grip.setAttribute('aria-label','Make the panel taller or shorter');}
  const top=document.createElement('div');top.className='ygPnTop';top.innerHTML='<b>Yerevan Traffic</b><button type="button" id="ygPnX" aria-label="Close the panel">×</button>';story.insertBefore(top,story.firstChild);
  story.id=story.id||'ygStory';menuBtn.setAttribute('aria-haspopup','dialog');
  function openPanel(what){closeOver(true);const ctl=what==='ctl'&&body.classList.contains('jx');panelMode=ctl?'jx':'city';body.classList.toggle('pn-city',!ctl);
    if(!ctl){const tab=document.querySelector('.tabs button[data-tab="'+(what==='ctl'?'jx':what)+'"]');if(tab)tab.click();}
    if(!isOpen())lastFocus=document.activeElement;body.classList.add('pn-open');setSheet('half');story.scrollTop=0;
    if(!ctl&&what!=='jx'&&what!=='ctl'){const tabs=story.querySelector('.tabs');if(tabs)story.scrollTop=Math.max(0,tabs.getBoundingClientRect().top-story.getBoundingClientRect().top+story.scrollTop-(top.offsetHeight||48)-6);}
    focus($('ygPnX'));}
  function closePanel(){if(!isOpen())return;body.classList.remove('pn-open','pn-city');panelMode='';setSheet('closed');
    if(story.contains(document.activeElement))focus(lastFocus&&lastFocus.isConnected&&lastFocus.offsetParent?lastFocus:menuBtn);}
  $('ygPnX').onclick=closePanel;
  // a crossroad picked from the panel's own list: close the panel so the flight is seen full-screen
  const lv=$('lvls');if(lv)lv.addEventListener('click',e=>{if(e.target.closest('.lvl'))closePanel();});

  // ---- start menu and its two cards ----
  const stars=()=>JX.reduce((a,j)=>a+starsOf(j,'am')+starsOf(j,'pm'),0);
  // stars are a plain count everywhere (no "/ 36"; JX keeps growing). renderPanel is reassigned by name, so wrapping it here wins.
  const plainStars=()=>{const sb=$('scoreB');if(sb){const s=stars();sb.textContent='★ '+(typeof num==='function'?num(s):s);sb.setAttribute('aria-label',s+' stars earned');}};
  if(typeof renderPanel==='function'){const rp0=renderPanel;renderPanel=function(){const r=rp0.apply(this,arguments);try{plainStars();}catch(e){}return r;};}
  // panel copy written for the first six crossroads (panel5.html is not this file's): reword only if the old text is still there
  (()=>{const cp=document.querySelector('#cityPanel > p.small');if(cp&&/^Six real crossroads/.test(cp.textContent.trim()))cp.textContent='Real Yerevan crossroads from the city model. Open one, set the green seconds, beat the smart light.';
    if(JX.length>6)document.querySelectorAll('#pane-about li').forEach(li=>{if(/^The six crossroads here/.test(li.textContent.trim()))li.textContent='The crossroads here are signalised junctions of the city model. Lane counts of the ones marked as estimated come from the street class. Counts from the street would be needed to confirm the order.';});})();
  try{plainStars();}catch(e){}
  function sync(){$('ygStars').textContent=stars();const c=store&&store.g?store.g.coins:0;$('ygCoins').textContent=typeof num==='function'?num(c):c;}
  // the ten crossroads that lose the most hours in the current rush; sorted each time the list opens, any JX length
  function fillList(){const box=$('ygRows'),lost=j=>{const v=j&&j.lost?+j.lost[per]:0;return isFinite(v)?v:0;};box.innerHTML='';
    const topN=JX.map((j,i)=>i).sort((a,b)=>lost(JX[b])-lost(JX[a])||a-b).slice(0,10);
    $('ygListN').textContent=topN.length?'Most hours lost in the '+(per==='am'?'morning':'evening')+' rush, in the city model. Tap one to fly there.':'No crossroads loaded.';
    topN.forEach(i=>{const j=JX[i],b=document.createElement('button'),s=starsOf(j,per),h=typeof num==='function'?num(lost(j)):Math.round(lost(j)),nm=j.title||('Crossroad '+(i+1));b.type='button';b.className='ygRow';
      b.setAttribute('aria-label','Crossroad '+(i+1)+', '+nm+(j.where?', '+j.where:'')+', about '+h+' hours lost, '+s+' of 3 stars');
      const n=document.createElement('span'),m=document.createElement('span'),t=document.createElement('span'),d=document.createElement('span'),st=document.createElement('span');
      n.className='n'+(i>98?' w':'');n.textContent=i+1;t.className='t';t.textContent=nm;d.className='d';d.textContent=(j.where?j.where+' · ':'')+h+' hours lost';m.appendChild(t);m.appendChild(d);st.className='s';st.setAttribute('aria-hidden','true');st.innerHTML='★'.repeat(s)+'<i>'+'★'.repeat(3-s)+'</i>';
      b.appendChild(n);b.appendChild(m);b.appendChild(st);b.onclick=()=>{closeOver();openJx(i);};box.appendChild(b);});}
  const cityTab=()=>document.querySelector('.tabs button[data-tab="city"]');
  function openOver(v){v=v||'menu';closePanel();sync();$('ygGoCity').hidden=!cityTab();if(v==='list')fillList();over.dataset.view=v;over.setAttribute('aria-labelledby',v==='list'?'ygListT':v==='how'?'ygHowT':'ygTitle');
    over.hidden=false;over.scrollTop=0;body.classList.add('yg-menu');menuBtn.setAttribute('aria-expanded','true');focus(v==='menu'?$('ygPlay'):over.querySelector('#'+(v==='list'?'ygList':'ygHow')+' button'));}
  function closeOver(quiet){if(over.hidden)return;over.hidden=true;body.classList.remove('yg-menu');menuBtn.setAttribute('aria-expanded','false');if(!quiet)focus(menuBtn);}
  menuBtn.onclick=()=>openOver('menu');
  // Play goes straight into the 3D world over the city centre; if 3D is unavailable the menu just closes
  $('ygPlay').onclick=()=>{closeOver();if(mode==='city'&&typeof enterWorld==='function'){try{enterWorld(15300,-9600,900,false);}catch(e){}}};
  $('ygGoCity').onclick=()=>{if(cityTab())openPanel('city');};
  $('ygGoList').onclick=()=>openOver('list');
  $('ygGoHow').onclick=()=>openOver('how');
  $('ygGoRules').onclick=()=>openPanel('rules');
  $('ygGoAbout').onclick=()=>openPanel('about');
  over.addEventListener('click',e=>{const b=e.target.closest('[data-yg]');if(b){b.dataset.yg==='menu'?openOver('menu'):closeOver();return;}
    if(e.target===over&&over.dataset.view!=='menu')closeOver();});
  ['pointerdown','wheel','touchmove'].forEach(k=>over.addEventListener(k,e=>e.stopPropagation(),{passive:true}));

  // ---- crossroad title chip: opens the controls; leaving the crossroad closes them ----
  const jh=$('jxHud'),jt=$('jxTitle');let chip=null;
  if(jh&&jt){chip=document.createElement('button');chip.type='button';chip.id='ygChip';chip.setAttribute('aria-controls',story.id);chip.innerHTML='<span id="ygChipT"></span><em><span aria-hidden="true">▸</span> Controls</em>';jh.insertBefore(chip,jh.firstChild);
    const name=()=>{chip.firstChild.textContent=jt.textContent;};name();new MutationObserver(name).observe(jt,{childList:true,characterData:true,subtree:true});
    chip.onclick=()=>{if(isOpen()&&panelMode==='jx')closePanel();else openPanel('ctl');};}
  let wasJx=body.classList.contains('jx');
  new MutationObserver(()=>{const on=body.classList.contains('jx');if(on===wasJx)return;wasJx=on;if(!on&&panelMode==='jx')closePanel();}).observe(body,{attributes:true,attributeFilter:['class']});

  // ---- keyboard: Escape closes the menu or the panel; Tab stays inside the menu while it is up ----
  document.addEventListener('keydown',e=>{
    if(e.key==='Escape'){if(menuUp()){e.preventDefault();closeOver();}else if(isOpen()){e.preventDefault();closePanel();}return;}
    if(e.key==='Tab'&&menuUp()){const f=[...over.querySelectorAll('button')].filter(b=>b.offsetParent);if(!f.length)return;const a=document.activeElement,i=f.indexOf(a);
      if(e.shiftKey&&(i<=0)){e.preventDefault();focus(f[f.length-1]);}else if(!e.shiftKey&&(i<0||i===f.length-1)){e.preventDefault();focus(f[0]);}}});

  setSheet('closed');openOver('menu');   // the menu shows on every load; nothing about it is stored
  return {openMenu:()=>openOver('menu'),closeMenu:closeOver,openList:()=>openOver('list'),openHow:()=>openOver('how'),openPanel,closePanel,state:()=>({menu:menuUp()?over.dataset.view:'',panel:isOpen()?panelMode:'',sheet:size})};
})();

// city_places.js — GENERATED by scripts/make_city_places.py from main/places_research.json (real places research, 7 Dec 2026). Do not edit by hand.
// Parks whose name and position come from OpenStreetMap (© OpenStreetMap contributors, ODbL): [name, x, y] in the game's data coordinates (y is flipped when placed).
window.CITYPARKS=[["Victory Park",16191.1,7585.7],["Yerevan Park (amusement park)",12147.1,9100.7],["Luna Park",15545.8,10124.4],["Play City amusement park and Family Park",19280.8,5137.8],["Lovers' Park",14831.0,8081.7],["English Park",14940.1,9999.7],["Children's Park",14826.8,9759.5],["Circular Park",15778.9,10095.5],["Park after Martiros Saryan",15479.5,8527.8],["Park after Komitas",15655.5,8536.3],["Shahumyan Public Garden",15181.9,9696.4],["Tumanyan Park (TUMO Park)",12563.4,7813.8],["Buenos Aires Park",12499.9,6457.4],["Park Azatamartikneri",10985.9,8250.4],["Vahagn Davtyan's Park",15724.2,6521.5],["Arabkir park",14138,5937],["Yerevan Zoo",18674.8,7712.8],["Nansen Park",19492.6,7236.3],["Tigran Mets Park",20151.5,7491.2],["Living Plants Collection of Armenia",19098.8,5895.6],["Lyon Park",16596.1,12245.3],["Komitas Park and Pantheon",14436.5,11504.7],["Movses Gorgisyan Square",11231.4,13323.2],["Jrvezh Forest Park",24772.6,9383.5],["Salt Lake and Vardavar Park",17070.0,11905.8]];
// Real places with an OpenStreetMap position: [name, x, y, building index in bld.json (-1 none), group m/o/l/h, building height m]
window.CITYPLACES=[["Dalma Garden Mall",13250,9382,1671,"m",10],["Yerevan Mall",14182,12033,381,"m",6],["Rio Mall",14698,6936,766,"m",13],["Rossia Mall",15359,10217,6,"m",13],["Metronome Shopping Center",16146,8627,27005,"m",0],["Megamall Armenia",19955,7461,32748,"m",6],["Erebuni Mall",16017,13495,48581,"m",6],["Eurobaza shopping centre",15466,15900,7037,"m",10],["Tashir shopping centre",15519,10585,13,"m",19],["Petak Trade Center",14869,11280,902,"m",6],["AR-BE Armenian-Belarusian Trading House",11476,13752,6298,"m",6],["GUM Market",15538,10755,15,"m",6],["Malatia market",10487,9970,405,"m",10],["Yerevan Vernissage",15826,9796,-1,"m",0],["Pak Shuka",14600,9476,1060,"m",10],["Kayarani Shuka",14958,11960,2572,"m",10],["Elite Plaza Business Center",15143,9856,22934,"o",54],["Yerevan Plaza Business Center",14748,10012,30,"o",22],["Kamar Business Center",15094,9819,22936,"o",48],["Erebuni Plaza",15308,9761,17,"o",32],["Forum Business Center",15580,6034,1027,"o",19],["TGA business centre",12228,7152,46079,"o",19],["IT Park",12158,7009,2558,"o",19],["Business Center 34",13974,12447,4263,"o",13],["Andron business centre",12591,12764,16593,"o",29],["LIM Urban Offices",17826,4926,3814,"o",13],["Viasphere Technopark",14383,11956,-1,"o",0],["Sayat-Nova 19",15943,8962,248,"o",45],["Baghramyan 59",14022,7797,17405,"o",60],["Mamikonyants 41",15178,6064,559,"o",71],["Aram 64 Tower 1",15022,8955,24099,"o",42],["Northern Avenue",15528,8988,-1,"h",0],["\"New Yerevan\" residential complex",8864,10941,-1,"h",0],["Defanse Housing new district",9162,7669,-1,"h",0],["Aria Residence",12262,7724,39504,"h",13],["Shinararner Residence",11975,7478,-1,"h",0],["Northern Ray residential area",15679,7059,-1,"h",0],["Davtashen residential quarters",13261,4643,-1,"h",0],["Noy and Haghtanak",11474,8738,-1,"h",0],["Nubarashen settlement",18334,19514,-1,"h",0],["Hrazdan Stadium",13812,9282,-1,"l",0],["Vazgen Sargsyan Republican Stadium",16440,10235,-1,"l",0],["Karen Demirchyan Sports and Concerts Complex",12865,8420,365,"l",10],["Alashkert Stadium and Mika Stadium",12271,12738,-1,"l",0],["Yerevan Football Academy",19078,4786,-1,"l",0],["Yerevan State University and other Kentron universities",16514,9154,-1,"l",0],["American University of Armenia and Russian-Armenian University",14657,7859,5704,"l",16],["Eurasia International University",16915,6186,5163,"l",22],["Haybusak University of Yerevan",12233,7088,1932,"l",16],["Erebuni Medical Center",16215,14810,545,"l",16],["Izmirlian Medical Center",17177,6553,819,"l",22],["Armenia Republican Medical Centre",12449,6279,702,"l",22],["Astghik Medical Center",11294,10079,-1,"l",0],["Kilikia Central Bus Station",13454,10154,-1,"l",0],["Coca-Cola, Pepsi and Champagne Wines factories",17290,4490,-1,"l",0],["Grand Candy and other plants",14370,13242,-1,"l",0],["Komitas Pantheon",14410,11374,-1,"l",0],["Yerablur military pantheon",10331,11584,-1,"l",0],["Yerevan central cemetery and Military cemetery",17721,12487,-1,"l",0],["Old Kanaker cemetery",17607,5694,-1,"l",0],["Avan main cemetery",20504,5942,-1,"l",0]];
// Rides in Victory Park (v) and Yerevan Park (y): [park, kind, name, x, y] from OSM attraction tags
window.CITYRIDES=[["v","amusement_ride","",16161,7638],["v","playground","",16246,7700],["v","big_wheel","",16234,7645],["v","bumper_car","",16131,7675],["v","carousel","",16121,7594],["v","carousel","",16157,7594],["v","carousel","",16201,7625],["v","carousel","",16233,7624],["v","carousel","",16102,7636],["v","pirate_ship","",16188,7568],["v","carousel","",16232,7696],["v","carousel","",16206,7597],["v","carousel","",16223,7600],["v","carousel","",16274,7658],["v","big_wheel","",16126,7650],["y","bumper_car","Rush and Crush",12170,8918],["y","amusement_ride","Kontiki",12149,8927],["y","playground","",12122,8943],["y","amusement_ride","World Trip",12138,8932],["y","carousel","Eureka",12136,8954],["y","carousel","Noonj Swing",12179,8936],["y","roller_coaster","Yan Coaster",12166,8949],["y","carousel","Samba Tower",12165,8972],["y","drop_tower","Free Fall",12154,8946],["y","big_wheel","Yerevan Wheel",12118,9184],["y","roller_coaster","Zor's Coaster",12026,9211],["y","roller_coaster","Pony Trek",12241,9100],["y","amusement_ride","Angry Planes",12265,9033],["y","pirate_ship","Santa Maria",12169,9102],["y","carousel","Jumbo Helix",12198,9059],["y","roller_coaster","Happy Coaster",12242,9066],["y","carousel","Sky Bikes",12272,9046],["y","carousel","Flying Flowers",12217,9088],["y","swing_carousel","Windstarz",12132,9119],["y","swing_carousel","Wave Swingers",12160,9065],["y","carousel","Musik Express",12079,9122],["y","carousel","",12244,9153],["y","carousel","",12236,9188],["y","carousel","",12302,9168]];

// city_view.js — the city view (owner's decision, 7 Dec 2026): the game is a city you look down on again (SimCity style), not a third-person life game.
// The life game (life*.js) is no longer built into the page; this file is the little it did that the city view still needs.
// Loaded after shell.js, in the same script scope as world3.js.
window.CITYON=true;
(()=>{
  // 1. loader: world3's frame wrapper enters the 3D city on the first frame (CITYON). Once the scene exists, tell the title screen the city is built,
  //    let the tiles and street props in reach stream in behind the title (no tile left to build for 3 frames, or no new tile for 12 frames, at most 6 s),
  //    compile the shaders once, then unlock Play. Same rule the life game used.
  let first=true;const f0=frame;
  frame=function(ts){f0(ts);if(!first||typeof J3==='undefined'||!J3||!J3.scene)return;first=false;const st=window.__ygStage;if(!st)return;st('built');J3.burst=1;const t0=performance.now();let n=-1,same=0,quiet=0;
    const step=()=>{if(!J3||!J3.scene){st('ready');return;}J3.burst=1;const k=J3.ntiles();same=k===n?same+1:0;n=k;const pr=J3.props;quiet=J3.pend&&J3.pend()===0&&(!pr||pr.bad||pr.stat)?quiet+1:0;
      // (review) Medium and up: also wait for the photo textures, whose arrival rebuilds the city, so that rebuild does not land after Play
      const q=QLV>=2?'1k':'512',tx=QLV<1||typeof TEXM==='undefined'||(TEX[q]&&TEX[q].ok);
      if(((same<12&&quiet<3)||!tx)&&performance.now()-t0<6000){requestAnimationFrame(step);return;}requestAnimationFrame(()=>{if(J3)J3.burst=0;try{R3.compile(J3.scene,J3.cam);}catch(e){}st('ready');});};requestAnimationFrame(step);};
  // if the 3D city cannot start at all (no WebGL), still unlock the title after 12 s so the page is not stuck on the loading bar
  setTimeout(()=>{if(first&&window.__ygStage){first=false;window.__ygStage('ready');}},12000);
  // 3. Time button (look only, a game rule: it changes the light, not the traffic model, which knows only the morning and the evening rush hour):
  //    Auto = the hour of the chosen rush hour, then Noon, Dusk (19:00), Night (22:00). Sits above the Graphics button.
  window.CITYHR=null;const TN=[['Auto',null],['Noon',12],['Dusk',19],['Night',22]];let ti=0;
  const f1=frame;frame=function(ts){f1(ts);const g=document.getElementById('gfxB');if(!g||document.getElementById('timeB'))return;const b=document.createElement('button');b.id='timeB';b.type='button';b.className='plate';
    b.style.cssText='position:absolute;left:14px;bottom:106px;z-index:6;font-size:12px;font-weight:600;padding:8px 11px;opacity:.92';const lab=()=>{b.textContent='Time: '+TN[ti][0];};lab();
    b.onclick=()=>{ti=(ti+1)%TN.length;window.CITYHR=TN[ti][1];lab();};g.parentNode.appendChild(b);};
  // 2. the old flat map is gone: the back button only shows inside a crossroad (where it reads "<- City")
  const css=document.createElement('style');css.textContent='body:not(.jx) #jxBack{display:none!important}';document.head.appendChild(css);
})();

// Late city data (loading track): far buildings come in region files (d/b<x>_<y>.json) and the old traffic game's extra scenarios in d/per.json.
// Regions near a saved position far from the centre are queued in window.__ygQ before this code runs (first wave); since 7 Dec (fastload track) the rest
// download after the Play button unlocks and are added through window.__ygMore, one region per task, when the camera comes near them (see the loader in split_page.py).
// A far building keeps its index (a building already filled in is skipped); its stand-in (one point far outside the city, height 0) gets the real height and
// shape in place, is added to the building tile index W.idx (so tile streaming picks it up), a tile already built where it stands is rebuilt, and the life
// game is told which buildings arrived (event 'ygbld' with the list), so it adds them to its collision grid instead of rebuilding the whole grid.
// q=1 collects the arrivals until more('end') (the first-wave queue, before the city is built)
{let pend=[];const tell=a=>{if(!a.length)return;try{dispatchEvent(new CustomEvent('ygbld',{detail:a}));}catch(e){}},
  more=(k,o,q)=>{if(k==='end'){const a=pend;pend=[];tell(a);return;}if(k==='per'){for(const p in o)o[p].forEach((s,i)=>{const t=D.periods[p]&&D.periods[p].scen[i+1];if(t){t.speeds=s[0];t.flows=s[1];}});return;}
  if(k!=='bld')return;const B=buildings(),add=[];for(let r=0;r<o.length;){const i=o[r++],h=o[r++],n=o[r++];let x=o[r++],y=o[r++];const p=[[x,-y]];for(let m=1;m<n;m++){x+=o[r++];y+=o[r++];p.push([x,-y]);}if(!B[i]||B[i].p[0][0]!==-1000000)continue;B[i].h=h;B[i].p=p;add.push(i);}
  if(W&&W.idx){const ch={};add.forEach(i=>{const k=Math.floor(B[i].p[0][0]/TS)+','+Math.floor(B[i].p[0][1]/TS);(W.idx[k]||(W.idx[k]=[])).push(i);ch[k]=1;});for(const k in ch)W.idx[k].sort((a,b)=>a-b);if(J3&&J3.retile)J3.retile(Object.keys(ch));}
  if(q){for(const i of add)pend.push(i);}else tell(add);};
  // the loader asks where the camera is and how far tile streaming can reach (+500 m), to add the far regions only when the camera comes near them
  (window.__ygQ||[]).forEach(a=>more(a[0],a[1],1));more('end');window.__ygQ=null;window.__ygMore=more;window.__ygCam=()=>[WC.x,WC.y,QP().R+(PHONE?200:680)+500];}

if(!window.LIFEON&&!window.CITYON)start3d();refresh();setTime(t);if((window.LIFEON||window.CITYON)&&window.__ygStage){window.__ygStage("build");requestAnimationFrame(()=>requestAnimationFrame(frame));}else requestAnimationFrame(frame);onScroll();
})();
