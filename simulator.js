(()=>{
const root=document.getElementById('corner-lab'), $=id=>root.querySelector('#cl-'+id);
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x)), mix=(a,b,t)=>a+(b-a)*t, norm=a=>Math.atan2(Math.sin(a),Math.cos(a));
const def={arbF:100,arbR:100,pF:27.5,pR:27.5,cF:-3,cR:-2.5,toeF:-.05,toeR:.1,sF:120,sR:120,bF:6,bR:6,rF:8,rR:8,hF:55,hR:65,wing:6,diff:40,bias:59};
let config={...def,arbF:210,arbR:45}, baseline={...def}, t=3.76, running=false, prev=0;
const groups={
 roll:['Stiffening the front bar shifts more lateral load transfer to the front axle, generally reducing its total cornering grip. Stiffening the rear does the opposite. Compare at the apex using load-transfer share and yaw rate.',[['arbF','Front bar',25,240,5,'%'],['arbR','Rear bar',25,240,5,'%']]],
 pressure:['Pressure changes peak grip and tyre response. The illustrative optimum is 27.5 psi hot.',[['pF','Front hot pressure',22,34,.5,'psi'],['pR','Rear hot pressure',22,34,.5,'psi']]],
 camber:['Negative camber helps the loaded outside tyre in a corner, but excessive camber reduces longitudinal grip.',[['cF','Front camber',-6,0,.25,'°'],['cR','Rear camber',-6,0,.25,'°']]],
 toe:['Negative toe is toe-out; positive is toe-in. Excessive toe creates scrub and alters tyre force response.',[['toeF','Front toe / wheel',-.5,.5,.05,'°'],['toeR','Rear toe / wheel',-.5,.5,.05,'°']]],
 spring:['Stiffer springs reduce roll and change the front/rear distribution of load transfer.',[['sF','Front wheel rate',50,230,5,'N/mm'],['sR','Rear wheel rate',50,230,5,'N/mm']]],
 damper:['Bump and rebound influence transient roll and pitch response. Effects are more evident during entry and exit.',[['bF','Front bump',1,12,1,'clicks'],['bR','Rear bump',1,12,1,'clicks'],['rF','Front rebound',1,12,1,'clicks'],['rR','Rear rebound',1,12,1,'clicks']]],
 height:['Ride height changes centre-of-gravity height and the simplified underfloor aero contribution.',[['hF','Front ride height',30,95,5,'mm'],['hR','Rear ride height',35,105,5,'mm']]],
 wing:['More rear wing adds rear downforce at speed and increases drag.',[['wing','Rear wing angle',0,14,1,'°']]],
 diff:['More locking redistributes drive torque toward the loaded rear tyre; excessive locking can resist rotation.',[['diff','Power locking',0,100,5,'%']]],
 brake:['Front brake percentage controls which axle reaches the tyre friction limit first under braking.',[['bias','Front brake bias',42,78,1,'%']]]
};
const R=36, lead=62, arc=R*Math.PI/2, L=lead+arc+108, dt=.01, duration=9, M=1350, a=1.38,b=1.42, track=1.66, I=2150;
function ref(s){if(s<lead)return {x:s-lead,y:0,h:0};if(s<lead+arc){let q=(s-lead)/R;return {x:R*Math.sin(q),y:R*(1-Math.cos(q)),h:q}}return{x:R,y:R+s-lead-arc,h:Math.PI/2}}
function project(x,y){let s1=clamp(x+lead,0,lead), s2=lead+R*clamp(Math.atan2(x,R-y),0,Math.PI/2),s3=lead+arc+clamp(y-R,0,108);return [s1,s2,s3].map(s=>({s,d:(ref(s).x-x)**2+(ref(s).y-y)**2})).sort((j,k)=>j.d-k.d)[0].s}
function driver(st){let s=project(st.x,st.y),speed=Math.hypot(st.u,st.v),target=ref(s+clamp(speed*.36,6,12)), angle=norm(Math.atan2(target.y-st.y,target.x-st.x)-st.h);
let steer=clamp(Math.atan2(2*(a+b)*Math.sin(angle),Math.hypot(target.x-st.x,target.y-st.y)),-.34,.34);
let remaining=lead-s, desired=s<lead?Math.min(29,Math.sqrt(20.2**2+2*5.7*Math.max(0,remaining-6))):s<lead+arc-6?20.2:Math.min(32,20.2+Math.max(0,s-lead-arc+6)*.30);
let acc=clamp((desired-speed)*2.1,-8.7,5.3);
return{steer,acc};}
function sim(p,inputs){
let st={x:-62,y:0,h:0,u:28,v:0,w:0,ax:0,ay:0,roll:0,rollV:0,pitch:0}, arr=[], commands=[];
for(let i=0;i<=Math.round(duration/dt);i++){
const ctrl=inputs?inputs[i]:driver(st);commands.push(ctrl);
let {u,v,w}=st; const speed=Math.hypot(u,v), q=.5*1.225*speed*speed;
const hCG=.46+((p.hF+p.hR)-120)/2000, floor=clamp(1-((p.hF-50)/40)**2*.55,.2,1.15),aeroF=q*.50*floor,aeroR=q*(.50+.065*p.wing)*floor;
const drag=q*(.78+.007*p.wing*p.wing)+200;
const kF=p.sF*.72+p.arbF*.80,kR=p.sR*.72+p.arbR*.80,rollSplit=kF/(kF+kR);
let rollTarget=M*st.ay*hCG/((kF+kR)*1750),wn=5.8*Math.sqrt((kF+kR)/332.8),zeta=clamp((p.bF+p.bR+p.rF+p.rR)/34,.22,1.45);
st.rollV+=(wn*wn*(rollTarget-st.roll)-2*zeta*wn*st.rollV)*dt;st.roll+=st.rollV*dt;
const pitchTarget=st.ax, pitchRate=4.6*28/(p.bF+p.bR+p.rF+p.rR);st.pitch+=clamp(pitchRate*dt,0,1)*(pitchTarget-st.pitch);
const pitchTransfer=M*st.pitch*hCG/(a+b); let front=M*9.81*b/(a+b)-pitchTransfer+aeroF,rear=M*9.81*a/(a+b)+pitchTransfer+aeroR;
let totalTransfer=M*st.ay*hCG/track, elastic=st.roll*(kF+kR)*1750/track;
let df=totalTransfer*.25*.51+elastic*.75*rollSplit,dr=totalTransfer*.25*.49+elastic*.75*(1-rollSplit);
// Limit transfer at wheel lift; preserve the axle normal load.
let actualDf=clamp(df,-front/2+25,front/2-25), actualDr=clamp(dr,-rear/2+25,rear/2-25);
let loads=[front/2+actualDf,front/2-actualDf,rear/2+actualDr,rear/2-actualDr];
const demand=M*ctrl.acc; // equal brake torque per axle; drive torque split by diff
let lock=p.diff/100, leftDrive=.5+lock*.7*(loads[2]-loads[3])/(loads[2]+loads[3]);
let wheelReq=demand<0?[demand*p.bias/200,demand*p.bias/200,demand*(1-p.bias/100)/2,demand*(1-p.bias/100)/2]:[0,0,demand*leftDrive,demand*(1-leftDrive)];
let Fx=-drag,Fy=0,T=0,tires=[];
for(let j=0;j<4;j++){
let f=j<2, left=j%2===0, wx=f?a:-b, wy=left?-track/2:track/2;
let toe=(f?p.toeF:p.toeR)*Math.PI/180*(left?1:-1), steer=(f?ctrl.steer:0)+toe;
let vx=u-w*wy,vy=v+w*wx,along=vx*Math.cos(steer)+vy*Math.sin(steer),cross=-vx*Math.sin(steer)+vy*Math.cos(steer);
let slip=Math.atan2(cross,Math.max(2,along)),pressure=f?p.pF:p.pR,camber=f?p.cF:p.cR;
let outside=(left?1:-1)*Math.sign(st.ay||1), dynamicCamber=camber+outside*Math.abs(st.roll)*180/Math.PI*.60;
let mu=1.58*Math.pow(3500/loads[j],.18)*clamp(1-.009*(pressure-27.5)**2,.66,1);
let camLat=clamp(1-.017*(dynamicCamber+2.3)**2,.63,1),camLong=clamp(1-.012*camber*camber,.64,1);
let maxY=mu*loads[j]*camLat,maxX=mu*loads[j]*camLong;
let fx=clamp(wheelReq[j],-maxX,maxX),cap=Math.sqrt(Math.max(.02,1-(fx/maxX)**2));
let cAlpha=(f?65000:69000)*Math.pow(loads[j]/3500,.70)*clamp(1+(pressure-27.5)*.045,.72,1.3);
let fy=-maxY*cap*Math.tanh(cAlpha*slip/Math.max(100,maxY*cap));
let bx=fx*Math.cos(steer)-fy*Math.sin(steer),by=fx*Math.sin(steer)+fy*Math.cos(steer);
Fx+=bx;Fy+=by;T+=wx*by-wy*bx;
tires.push({use:Math.min(100,100*Math.hypot(fx/maxX,fy/maxY)),slip:slip*180/Math.PI,load:loads[j],fy,fx,steer});
}
if(demand>0)T-=lock*lock*2200*clamp(w,-1.2,1.2)*clamp(demand/3000,0,1);
st.ax=Fx/M;st.ay=Fy/M;
arr.push({...st,speed,tires,ctrl,station:project(st.x,st.y)});
st.u=Math.max(2,st.u+(st.ax+st.w*st.v)*dt);st.v+=(st.ay-st.w*st.u)*dt;st.w+=T/I*dt;st.h+=st.w*dt;st.x+=(st.u*Math.cos(st.h)-st.v*Math.sin(st.h))*dt;st.y+=(st.u*Math.sin(st.h)+st.v*Math.cos(st.h))*dt;
}
return{arr,commands};
}
let base,cur;
function compute(){base=sim(baseline);cur=sim(config,base.commands);render();}
function phaseTime(station){let i=base.arr.findIndex(z=>z.station>=station);return i<0?duration:i*dt;}
function lineOffset(st){let q=ref(st.station);return (st.x-q.x)*Math.sin(q.h)-(st.y-q.y)*Math.cos(q.h);}
function transferShare(st){let f=Math.abs(st.tires[0].load-st.tires[1].load),r=Math.abs(st.tires[2].load-st.tires[3].load);return f+r<5?null:100*f/(f+r);}

function fmt(v,d=0){return Number(v).toFixed(d)}
function delta(v,d=1){return (v>=0?'+':'')+fmt(v,d)}
function val(p,k,unit){return fmt(p[k],unit==='°'? (k.startsWith('toe')?2:k.startsWith('c')?2:0):unit==='psi'?1:0)+(unit==='°'||unit==='%'?'':' ')+unit}
function updateControls(){let group=groups[$('category').value];$('desc').textContent=group[0];$('params').innerHTML=group[1].map(([k,label,min,max,step,unit])=>'<div class="cl-control"><div class="cl-line"><label class="form-label" for="cl-p-'+k+'">'+label+'</label><span class="tabular-nums" id="cl-v-'+k+'">'+val(config,k,unit)+'</span></div><input class="form-range" type="range" id="cl-p-'+k+'" min="'+min+'" max="'+max+'" step="'+step+'" value="'+config[k]+'"><span class="text-small text-muted">Baseline: '+val(baseline,k,unit)+'</span></div>').join('');
group[1].forEach(([k,label,min,max,step,unit])=>{$('p-'+k).addEventListener('input',e=>{config[k]=+e.target.value;$('v-'+k).textContent=val(config,k,unit);compute();});});}
const cvs=$('canvas'), ctx=cvs.getContext('2d');
const color=k=>getComputedStyle(root).getPropertyValue(k).trim();
function render(){
if(!base||!cur)return;
const i=clamp(Math.round(t/dt),0,base.arr.length-1), A=base.arr[i],B=cur.arr[i],show=$('compare').checked;
$('scrub').value=t;$('time').textContent=fmt(t,2)+' / '+duration+' s';
let station=A.station;
$('phase').textContent=station<lead-12?'Approach / braking':station<lead+arc*.28?'Corner entry':station<lead+arc*.72?'Mid-corner / apex':station<lead+arc+12?'Corner exit':'Exit straight';
$('speed').textContent=fmt(B.speed*3.6)+' km/h';$('speedd').textContent=show?delta((B.speed-A.speed)*3.6,1)+' vs baseline':'';
$('g').textContent=fmt(Math.abs(B.ay)/9.81,2)+' g';$('gd').textContent=show?delta((Math.abs(B.ay)-Math.abs(A.ay))/9.81,2)+' g vs base':'';
$('gap').textContent=show?fmt(Math.hypot(B.x-A.x,B.y-A.y),2)+' m':'—';
const lateralDelta=lineOffset(B)-lineOffset(A),yaw=B.w*180/Math.PI,baseYaw=A.w*180/Math.PI,frontShare=transferShare(B),baseShare=transferShare(A);
$('offset').textContent=show?delta(lateralDelta,2)+' m':'—';
$('offsetd').textContent=show?(Math.abs(lateralDelta)<.005?'On baseline line':lateralDelta>0?'Wider than baseline':'Tighter than baseline'):'Enable comparison';
$('yaw').textContent=fmt(yaw,1)+'°/s';
$('yawd').textContent=show?delta(yaw-baseYaw,1)+'°/s vs base':'';
$('transfer').textContent=frontShare===null?'—':fmt(frontShare)+'% front';
$('transferd').textContent=frontShare===null||baseShare===null?'No lateral load transfer':(show?delta(frontShare-baseShare,1)+' pp vs base':fmt(100-frontShare)+'% rear');

let names=['Front left','Front right','Rear left','Rear right'];
$('tires').innerHTML=B.tires.map((q,j)=>'<div><div class="cl-line text-small"><span>'+names[j]+'</span><span class="tabular-nums">'+fmt(q.use)+'%</span></div><div class="cl-grip"><span style="width:'+q.use+'%"></span></div></div>').join('');
let fs=(Math.abs(B.tires[0].slip)+Math.abs(B.tires[1].slip))/2,rs=(Math.abs(B.tires[2].slip)+Math.abs(B.tires[3].slip))/2;
$('balance').textContent='Mean slip angles: front '+fmt(fs,1)+'°, rear '+fmt(rs,1)+'°'+(Math.abs(B.ctrl.steer)>.015?(fs>rs+1.5?' · Front slipping more (understeer tendency)':rs>fs+1.5?' · Rear slipping more (oversteer tendency)':' · Similar front/rear slip'):'');
let count=Object.keys(config).filter(k=>config[k]!==baseline[k]).length;$('changes').textContent=count?count+' setting'+(count===1?'':'s')+' changed relative to baseline':'Current setup matches baseline.';
const W=cvs.width,H=cvs.height;
const c1=color('--viz-series-1')||color('--blue'), c2=color('--viz-series-2')||color('--orange'), fg=color('--foreground'), muted=color('--muted'), bg=color('--background'), border=color('--border');
ctx.clearRect(0,0,W,H);ctx.fillStyle=muted;ctx.fillRect(0,0,W,H);
// Fit track and visible paths, using a stable scale for ordinary changes.
let xs=[-70,48],ys=[-13,150];for(let j=0;j<cur.arr.length;j+=20){xs.push(cur.arr[j].x);ys.push(cur.arr[j].y);if(show){xs.push(base.arr[j].x);ys.push(base.arr[j].y);}}let xmin=Math.min(...xs)-5,xmax=Math.max(...xs)+5,ymin=Math.min(...ys)-5,ymax=Math.max(...ys)+5;
if($('zoom').checked){
 const cx=show?(A.x+B.x)/2:B.x,cy=show?(A.y+B.y)/2:B.y;
 const halfX=Math.max(9,Math.abs(A.x-B.x)/2+4),halfY=Math.max(13,Math.abs(A.y-B.y)/2+4);
 xmin=cx-halfX;xmax=cx+halfX;ymin=cy-halfY;ymax=cy+halfY;
}
let s=Math.min((W-60)/(ymax-ymin),(H-45)/(xmax-xmin)); // rotated map: car enters from bottom, exits toward right
const ox=(W-(ymax-ymin)*s)/2,oy=(H-(xmax-xmin)*s)/2;
function point(x,y){return[ox+(y-ymin)*s,oy+(xmax-x)*s]}
function line(points,width,stroke,dash=[]){ctx.beginPath();points.forEach((v,j)=>{let [x,y]=point(v.x,v.y);if(j)ctx.lineTo(x,y);else ctx.moveTo(x,y)});ctx.lineWidth=width;ctx.strokeStyle=stroke;ctx.setLineDash(dash);ctx.lineCap='round';ctx.lineJoin='round';ctx.stroke();ctx.setLineDash([])}
let center=[];for(let j=0;j<=L;j+=1)center.push(ref(j));line(center,14.4*s,border);line(center,13.7*s,bg);line(center,1.4,border,[6,9]);
function edge(off){return center.map(z=>({x:z.x+Math.sin(z.h)*off,y:z.y-Math.cos(z.h)*off}))}
line(edge(6.6),2,fg);line(edge(-6.6),2,fg);
let kerb=edge(-6.6).slice(lead+6,lead+Math.round(arc)-7);line(kerb,9,border);line(kerb,9,fg,[12,12]);
function path(d,col,dash,alpha){ctx.globalAlpha=alpha;line(d.arr.filter((_,k)=>k%5===0),4,col,dash);ctx.globalAlpha=1;}
if(show)path(base,c2,[9,8],.85);path(cur,c1,[],.95);
function marker(k,label){let r=ref(k),[x,y]=point(r.x,r.y);ctx.fillStyle=fg;ctx.font='500 '+Math.max(21,11*W/Math.max(320,cvs.clientWidth))+'px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';let dx=Math.cos(r.h)*16*s,dy=Math.sin(r.h)*16*s;let lx=clamp(x+dx,75,W-75),ly=clamp(y+dy,24,H-24);if($('zoom').checked&&(x<0||x>W||y<0||y>H))return;ctx.fillText(label,lx,ly);}
marker(lead-5,'ENTRY');marker(lead+arc/2,'APEX');marker(lead+arc+8,'EXIT');
function car(st,col,ghost){
let [x,y]=point(st.x,st.y);ctx.save();ctx.translate(x,y);ctx.rotate(st.h); // original car forward +x becomes screen up
let scale=$('zoom').checked?s:Math.max(5.1,s*1.22,8*W/Math.max(320,cvs.clientWidth));
ctx.scale(scale,scale);ctx.globalAlpha=ghost?.65:1;
ctx.fillStyle=fg;for(let j=0;j<4;j++){let xx=j%2===0?-.92:.92,yy=j<2?-1.35:1.35;ctx.save();ctx.translate(xx,yy);ctx.rotate(st.tires[j].steer);ctx.fillRect(-.23,-.48,.46,.96);ctx.restore()}
ctx.beginPath();ctx.roundRect(-.83,-2.14,1.66,4.28,.35);ctx.fillStyle=col;ctx.fill();ctx.strokeStyle=fg;ctx.lineWidth=.10;ctx.stroke();ctx.fillStyle=bg;ctx.fillRect(-.61,-1.0,1.22,.78);ctx.fillRect(-.56,.40,1.12,.62);ctx.fillStyle=fg;ctx.fillRect(-1.0,1.53,2,.19);
if(!ghost){ctx.strokeStyle=fg;ctx.lineWidth=.14;ctx.beginPath();ctx.moveTo(0,-2.3);ctx.lineTo(0,-3.6);ctx.stroke();ctx.beginPath();ctx.moveTo(-.25,-3.28);ctx.lineTo(0,-3.62);ctx.lineTo(.25,-3.28);ctx.stroke();}
ctx.restore();
}
if(show)car(A,c2,true);car(B,c1,false);
if(show && $('zoom').checked){let [ax,ay]=point(A.x,A.y);ctx.save();ctx.translate(ax,ay);ctx.rotate(A.h);ctx.scale(s,s);ctx.strokeStyle=c2;ctx.lineWidth=.11;ctx.setLineDash([.2,.15]);ctx.strokeRect(-.98,-2.25,1.96,4.5);ctx.restore();}

}
$('category').addEventListener('change',updateControls);
$('scrub').addEventListener('input',e=>{running=false;$('play').textContent='Play replay';t=+e.target.value;render()});
root.querySelectorAll('[data-jump]').forEach(btn=>btn.addEventListener('click',()=>{running=false;$('play').textContent='Play replay';t=btn.dataset.jump==='start'?0:phaseTime(btn.dataset.jump==='entry'?lead:btn.dataset.jump==='apex'?lead+arc/2:lead+arc);render()}));
$('compare').addEventListener('change',render);
$('zoom').addEventListener('change',render);
$('save').addEventListener('click',()=>{baseline={...config};updateControls();compute()});
$('reset').addEventListener('click',()=>{config={...baseline};updateControls();compute()});
$('factory').addEventListener('click',()=>{baseline={...def};config={...def};updateControls();compute()});
$('play').addEventListener('click',()=>{running=!running;$('play').textContent=running?'Pause replay':'Play replay';if(running){if(t>=duration)t=0;prev=performance.now();requestAnimationFrame(tick)}});
function tick(now){if(!running)return;t=Math.min(duration,t+(now-prev)/1000*.65);prev=now;render();if(t>=duration){running=false;$('play').textContent='Play replay';return}requestAnimationFrame(tick)}
updateControls();compute();t=phaseTime(lead+arc/2);render();
new ResizeObserver(render).observe(cvs);
})();
