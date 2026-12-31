(()=>{
'use strict';
const P=CornerPhysics,{clamp,DT,rad,deg}=P,root=document.getElementById('corner-lab'),$=id=>root.querySelector('#cl-'+id);
const C={current:'#58dbc0',base:'#f3b76d',text:'#dbe9ed',muted:'#94aab4',grid:'#344750',green:'#63c69a',orange:'#efad68',red:'#ef7774',blue:'#6ca9e9',dark:'#111b23',road:'#4b555d',kerb:'#d1dad9'};
const groups={
 roll:{name:'Anti-roll bars',title:'Lateral load transfer',unit:'N · axle split',desc:'Stiffening one axle shifts a larger share of lateral load transfer to it, generally reducing its relative grip. Front stiffness increases understeer tendency; rear stiffness increases oversteer tendency. Compare at the apex, not only the exit.',params:[['arbF','Front bar',25,240,5,'%'],['arbR','Rear bar',25,240,5,'%']],scenario:'medium'},
 pressure:{name:'Tyre pressure',title:'Estimated contact patch',unit:'cm²',desc:'Pressure affects peak tyre grip and response. The generic optimum is 27.5 psi hot. Contact area is approximated as normal load divided by inflation pressure; it is not a literal tyre footprint model.',params:[['pF','Front hot pressure',22,34,.5,'psi'],['pR','Rear hot pressure',22,34,.5,'psi']],scenario:'medium'},
 camber:{name:'Camber',title:'Tyre inclination',unit:'degrees',desc:'Negative camber helps the loaded outer tyre in a corner. Excessive camber reduces longitudinal grip. The diagram exaggerates inclination to make small values visible.',params:[['cF','Front camber',-6,0,.25,'°'],['cR','Rear camber',-6,0,.25,'°']],scenario:'medium'},
 toe:{name:'Toe',title:'Wheel alignment',unit:'angles × 16',desc:'Negative toe is toe-out; positive is toe-in. The top-down diagram exaggerates toe angles and excludes steering input to show the setup itself.',params:[['toeF','Front toe / wheel',-.5,.5,.05,'°'],['toeR','Rear toe / wheel',-.5,.5,.05,'°']],scenario:'chicane'},
 spring:{name:'Springs',title:'Suspension movement',unit:'mm · roll',desc:'Stiffer springs reduce roll and change load transfer distribution. On bumps, suspension travel and normal load are calculated with a simplified quarter-car model.',params:[['sF','Front wheel rate',50,230,5,'N/mm'],['sR','Rear wheel rate',50,230,5,'N/mm']],scenario:'bumps'},
 damper:{name:'Dampers',title:'Suspension response',unit:'mm · travel',desc:'Bump damping resists compression and rebound damping resists extension. Watch tyre contact and suspension travel over bumps. The generic clicks map to illustrative damping coefficients.',params:[['bF','Front bump',1,12,1,'clicks'],['bR','Rear bump',1,12,1,'clicks'],['rF','Front rebound',1,12,1,'clicks'],['rR','Rear rebound',1,12,1,'clicks']],scenario:'bumps'},
 height:{name:'Ride height',title:'Ride height and aero',unit:'mm · N',desc:'Ride height shifts centre-of-gravity height and affects the simplified underfloor aero model. A lower setting is not always more efficient; the model has an illustrative floor-height optimum.',params:[['hF','Front ride height',30,95,5,'mm'],['hR','Rear ride height',35,105,5,'mm']],scenario:'sweeper'},
 wing:{name:'Rear wing',title:'Aero forces',unit:'N',desc:'Rear-wing angle increases rear downforce and drag in this model. Its effect grows with speed. The model does not resolve detailed airflow or wing stall.',params:[['wing','Rear wing angle',0,14,1,'°']],scenario:'sweeper'},
 diff:{name:'Differential',title:'Driven rear tyre forces',unit:'N',desc:'Power locking redistributes drive torque toward the loaded rear tyre and resists rotation. The bars show requested and delivered force, not measured wheelspin.',params:[['diff','Power locking',0,100,5,'%']],scenario:'hairpin'},
 brake:{name:'Brake bias',title:'Braking force distribution',unit:'N',desc:'Brake bias controls the front/rear force demand. A saturated tyre cannot supply additional longitudinal force. The model does not integrate individual wheel speeds or reproduce ABS.',params:[['bias','Front brake bias',42,78,1,'%']],scenario:'braking'}
};
let config={...P.defaults,arbF:185,arbR:65},baseline={...P.defaults},key='medium',group='roll',mode='fixed',route=P.geometry(key),base,cur,t=0,running=false,prev=0,queued=false,initial=true;
const fmt=(n,d=0)=>Number.isFinite(n)?Number(n).toFixed(d):'—',signed=(n,d=1)=>Number.isFinite(n)?(n>=0?'+':'')+fmt(n,d):'—',tyreColor=q=>q.use>=95?C.red:q.use>=80?C.orange:C.green;
function set(id,txt){$(id).textContent=txt}
function labelVal(v,k,unit){const n=unit==='°'?(k.startsWith('toe')?2:k.startsWith('c')?2:0):unit==='psi'?1:0;return fmt(v,n)+(unit==='°'||unit==='%'?'':' ')+unit;}
function canvas(id){
 const e=$(id),rect=e.getBoundingClientRect(),w=Math.max(230,rect.width||e.width/2),h=Math.max(90,rect.height||w/1.6),dpr=Math.min(2,window.devicePixelRatio||1);
 if(e.width!==Math.round(w*dpr)||e.height!==Math.round(h*dpr)){e.width=Math.round(w*dpr);e.height=Math.round(h*dpr);}
 const c=e.getContext('2d');c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,w,h);return{c,w,h};
}
function ln(c,pts,color,width=1,dash=[]){if(pts.length<2)return;c.beginPath();c.moveTo(...pts[0]);for(let p of pts.slice(1))c.lineTo(...p);c.strokeStyle=color;c.lineWidth=width;c.setLineDash(dash);c.lineJoin='round';c.lineCap='round';c.stroke();c.setLineDash([]);}
function rr(c,x,y,w,h,r,fill,stroke){c.beginPath();c.roundRect(x,y,w,h,r);if(fill){c.fillStyle=fill;c.fill()}if(stroke){c.strokeStyle=stroke;c.lineWidth=1;c.stroke()}}
function text(c,s,x,y,color=C.text,size=11,align='left',weight=500){c.fillStyle=color;c.font=weight+' '+size+'px system-ui';c.textAlign=align;c.textBaseline='middle';c.fillText(s,x,y)}
function arrow(c,x,y,dx,dy,color,width=1.6){let l=Math.hypot(dx,dy);if(l<1)return;const ux=dx/l,uy=dy/l,head=Math.min(6,l*.4);ln(c,[[x,y],[x+dx,y+dy]],color,width);ln(c,[[x+dx-ux*head-uy*head*.55,y+dy-uy*head+ux*head*.55],[x+dx,y+dy],[x+dx-ux*head+uy*head*.55,y+dy-uy*head-ux*head*.55]],color,width)}
function rectWheel(c,x,y,angle,color,w=11,h=23){c.save();c.translate(x,y);c.rotate(angle);rr(c,-w/2,-h/2,w,h,3,color);c.restore()}
const icons={medium:'M8 28V18Q8 6 22 6H29',hairpin:'M7 29V11Q7 3 16 3Q25 3 25 11V29',sweeper:'M2 28Q10 7 30 5',chicane:'M4 29C4 8 17 26 17 14S24 4 29 4',bumps:'M3 26V15Q3 5 18 5H29M7 16h5M9 10h5M15 5v5',braking:'M3 15H29M8 9v12M14 9v12'};
$('scenarios').innerHTML=Object.entries(P.scenarios).map(([k,s])=>'<button class="scenario" type="button" data-scenario="'+k+'" aria-pressed="'+(k===key)+'"><svg viewBox="0 0 32 32" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="'+icons[k]+'"/></svg><span>'+s.label+'</span></button>').join('');
function changeScenario(k){pause();key=k;route=P.geometry(k);root.querySelectorAll('[data-scenario]').forEach(e=>e.setAttribute('aria-pressed',String(e.dataset.scenario===k)));set('scenario-name',route.cfg.label);$('scrub').max=route.cfg.duration;$('related').hidden=groups[group].scenario===k;compute(true)}
root.querySelectorAll('[data-scenario]').forEach(e=>e.addEventListener('click',()=>changeScenario(e.dataset.scenario)));
function updateCategoryButtons(){
 $('categories').innerHTML=Object.entries(groups).map(([k,g])=>{let n=g.params.filter(([p])=>config[p]!==baseline[p]).length;return '<button class="category" type="button" data-category="'+k+'" aria-pressed="'+(k===group)+'">'+g.name+(n?'<span class="changed">'+n+'</span>':'')+'</button>'}).join('');
 root.querySelectorAll('[data-category]').forEach(e=>e.addEventListener('click',()=>{group=e.dataset.category;updateControls();render()}));
}
function updateControls(){
 const g=groups[group];set('category-title',g.name);set('desc',g.desc);set('detail-title',g.title);set('detail-unit',g.unit);$('desc').hidden=true;$('parameter-info').setAttribute('aria-expanded','false');
 $('params').innerHTML=g.params.map(([k,label,min,max,step,unit])=>'<div class="param"><div class="param-head"><label for="cl-p-'+k+'">'+label+'</label><output id="cl-v-'+k+'">'+labelVal(config[k],k,unit)+'</output></div><div class="range-wrap"><input type="range" id="cl-p-'+k+'" min="'+min+'" max="'+max+'" step="'+step+'" value="'+config[k]+'"><i class="reference-tick" style="left:calc('+((baseline[k]-min)/(max-min)*100)+'% - 1px)"></i></div><div class="param-foot"><span>'+labelVal(min,k,unit)+'</span><span>Baseline '+labelVal(baseline[k],k,unit)+'</span><span>'+labelVal(max,k,unit)+'</span></div></div>').join('');
 g.params.forEach(([k,label,min,max,step,unit])=>$('p-'+k).addEventListener('input',e=>{config[k]=+e.target.value;set('v-'+k,labelVal(config[k],k,unit));scheduleCompute()}));updateCategoryButtons();
 $('related').hidden=g.scenario===key;$('related').textContent='Test: '+P.scenarios[g.scenario].label;
}
function scheduleCompute(){if(queued)return;queued=true;requestAnimationFrame(()=>{queued=false;compute(false);updateCategoryButtons()})}
function compute(jump=false){base=P.simulate(baseline,route,null,mode==='adaptive');cur=P.simulate(config,route,mode==='fixed'?base.commands:null,mode==='adaptive');if(jump||initial){t=P.atStation(base,route.apex)?.time||0;initial=false}t=clamp(t,0,route.cfg.duration);render()}
function pause(){running=false;set('play-label','Play');set('play-icon','▶');$('play').setAttribute('aria-label','Play replay')}
function selected(){let a=P.atTime(base,t),b=$('align').value==='station'?P.atStation(cur,a.station):P.atTime(cur,t);return{a,b,display:b||cur.arr.at(-1),valid:!!b,show:$('compare').checked}}
function headingLabel(s){if(route.cfg.stop)return s<route.entry?'Approach':s<route.finish?'Braking':'Slowdown';if(s<route.entry-8)return'Approach / braking';if(s<route.entry+3)return'Turn-in';if(s<route.exit-3)return'Mid-corner';if(s<route.exit+12)return'Corner exit';return'Exit straight'}
function phaseJumps(){return{start:0,entry:route.entry,apex:route.apex,exit:route.cfg.stop?route.finish:route.exit}}
function drawTrack({a,b,display,valid,show}){
 const {c,w,h}=canvas('canvas');c.fillStyle='#192e25';c.fillRect(0,0,w,h);
 // Rotate world so approach runs upwards and the first right-hander goes right.
 const pts=route.pts,all=[...pts,...cur.arr.filter((_,i)=>i%20===0),...(show?base.arr.filter((_,i)=>i%20===0):[])];let xmin=Math.min(...all.map(x=>x.x))-10,xmax=Math.max(...all.map(x=>x.x))+10,ymin=Math.min(...all.map(x=>x.y))-10,ymax=Math.max(...all.map(x=>x.y))+10;
 if($('zoom').checked){let cx=show?(a.x+display.x)/2:display.x,cy=show?(a.y+display.y)/2:display.y,dx=Math.max(10,show?Math.abs(a.x-display.x)/2+4:10),dy=Math.max(13,show?Math.abs(a.y-display.y)/2+4:13);xmin=cx-dx;xmax=cx+dx;ymin=cy-dy;ymax=cy+dy}
 const scale=Math.min((w-18)/(ymax-ymin),(h-15)/(xmax-xmin)),ox=(w-(ymax-ymin)*scale)/2,oy=(h-(xmax-xmin)*scale)/2;
 const xy=(x,y)=>[ox+(y-ymin)*scale,oy+(xmax-x)*scale],mapped=pts.map(q=>xy(q.x,q.y));ln(c,mapped,'#66716e',scale*14.1);ln(c,mapped,C.road,scale*13.6);ln(c,mapped,'#7b8488',.7,[5,6]);
 for(const sign of [-1,1]){let edge=pts.map(q=>xy(q.x+Math.sin(q.h)*6.7*sign,q.y-Math.cos(q.h)*6.7*sign));ln(c,edge,'#bdc9c4',.8)}
 for(const tr of route.turns){const inner=pts.filter(q=>q.s>tr.start+2&&q.s<tr.end-2).map(q=>xy(q.x-Math.sin(q.h)*6.8*Math.sign(tr.k),q.y+Math.cos(q.h)*6.8*Math.sign(tr.k)));ln(c,inner,'#e1ddc6',3);ln(c,inner,'#a94e4c',3,[4,5]);}
 if(route.cfg.bumps)for(let k=0;k<6;k++){let q=route.point(route.entry+5+k*7.5);let v=xy(q.x+Math.sin(q.h)*2,q.y-Math.cos(q.h)*2);c.fillStyle='#c4a36a';c.beginPath();c.arc(...v,Math.max(1.7,scale*.65),0,Math.PI*2);c.fill()}
 const routeLine=(run,col,dash)=>ln(c,run.arr.filter((_,i)=>i%4===0).map(q=>xy(q.x,q.y)),col,2,dash);
 if(show)routeLine(base,C.base,[6,4]);routeLine(cur,C.current,[]);
 for(const [name,st] of Object.entries(phaseJumps())){if(name==='start')continue;let q=route.point(st),[x,y]=xy(q.x,q.y);if(x<12||x>w-12||y<12||y>h-12)continue;let pos=xy(q.x+Math.sin(q.h)*8,q.y-Math.cos(q.h)*8);text(c,name==='apex'&&route.cfg.stop?'BRAKE':name.toUpperCase(),clamp(pos[0],26,w-28),clamp(pos[1],10,h-10),'#c4d2cb',9,'center',600);}
 function car(st,col,ghost){
  const [x,y]=xy(st.x,st.y);c.save();c.translate(x,y);c.rotate(st.h);const unit=$('zoom').checked?Math.max(scale,3.8):Math.max(scale,4.6);c.scale(unit,unit);c.globalAlpha=ghost?.75:1;
  for(let j=0;j<4;j++){let px=j%2===0?-.92:.92,py=j<2?-1.35:1.35;
   rectWheel(c,px,py,st.tires[j].steer,ghost?col:tyreColor(st.tires[j]),.46,.92);
   if(!ghost&&$('forces').checked){const q=st.tires[j];arrow(c,px,py,clamp(q.by/2800,-1.7,1.7),clamp(-q.bx/2800,-1.7,1.7),'#9be6fc',.10);}
  }
  rr(c,-.81,-2.14,1.62,4.28,.34,ghost?'rgba(243,183,109,.18)':col,ghost?C.base:'#102b2b');rr(c,-.61,-1.02,1.22,.81,.1,'#213d46');rr(c,-.52,.38,1.04,.62,.1,'#213d46');rr(c,-1,1.67,2,.17,.04,'#11191c');
  if(!ghost){const beta=Math.atan2(st.v,Math.max(.4,st.u));arrow(c,0,-2.3,Math.sin(beta)*1.25,-Math.cos(beta)*1.25,'#f4fcff',.10);}c.restore()
 }
 if(show)car(a,C.base,true);if(valid)car(b,C.current,false);
 // Baseline outline remains visible when both cars overlap.
 if(show&&$('zoom').checked){const [x,y]=xy(a.x,a.y);c.save();c.translate(x,y);c.rotate(a.h);c.scale(scale,scale);c.setLineDash([.2,.15]);c.strokeStyle=C.base;c.lineWidth=.09;c.strokeRect(-.98,-2.2,1.96,4.4);c.restore()}
 const barLength=10*scale;ln(c,[[w-12-barLength,h-12],[w-12,h-12]],'#b3c7bc',1.5);text(c,'10 m',w-12-barLength/2,h-21,'#b3c7bc',9,'center');
}
function chartData(show){let x=[],max=2.5;const aligned=$('align').value==='station';
 for(let i=0;i<base.arr.length;i+=5){let a=base.arr[i],b=aligned?P.atStation(cur,a.station):cur.arr[i];const aa=a.balance?.value,bb=b?.balance?.value;if(Number.isFinite(bb))max=Math.max(max,Math.abs(bb));if(show&&Number.isFinite(aa))max=Math.max(max,Math.abs(aa));x.push({time:a.time,base:aa,cur:bb,station:a.station});}
 return{x,max:clamp(Math.ceil(max/2)*2,4,20)}
}
function drawChart({a,b,show}){
 const {c,w,h}=canvas('balance-chart'),{x,max}=chartData(show),left=34,right=w-8,top=12,bottom=h-21,mid=(top+bottom)/2,y=v=>mid-clamp(v,-max,max)/max*(bottom-top)/2,xp=t=>left+(right-left)*t/route.cfg.duration;
 c.fillStyle='rgba(239,173,104,.09)';c.fillRect(left,top,right-left,mid-top);c.fillStyle='rgba(108,169,233,.09)';c.fillRect(left,mid,right-left,bottom-mid);
 for(let v of [-max,0,max]){let yy=y(v);ln(c,[[left,yy],[right,yy]],C.grid,v===0?1.2:.7,v===0?[4,4]:[]);text(c,(v>0?'+':'')+fmt(v)+'°',left-5,yy,C.muted,9,'right')}
 if(route.cfg.stop){text(c,'Straight-line test — no corner balance',mid?((left+right)/2):w/2,mid-6,C.muted,11,'center');return}
 for(const [name,s] of Object.entries(phaseJumps())){if(name==='start')continue;let q=P.atStation(base,s);if(!q)continue;let xx=xp(q.time);ln(c,[[xx,top],[xx,bottom]],C.grid,.8,[2,3]);text(c,name[0].toUpperCase()+name.slice(1),clamp(xx,left+15,right-13),h-9,C.muted,9,'center')}
 function series(k,col,dash){let run=[];for(let p of x){if(Number.isFinite(p[k]))run.push([xp(p.time),y(p[k])]);else{ln(c,run,col,1.8,dash);run=[]}}ln(c,run,col,1.8,dash)}
 if(show)series('base',C.base,[5,4]);series('cur',C.current,[]);
 let xx=xp(t);ln(c,[[xx,top],[xx,bottom]],'#b2c4cd',1);for(const [v,col] of [[show?a.balance?.value:null,C.base],[b?.balance?.value,C.current]])if(Number.isFinite(v)){c.beginPath();c.arc(xx,y(v),3.3,0,Math.PI*2);c.fillStyle=col;c.fill()}
}
function drawDetail({a,display,valid,show}){
 const {c,w,h}=canvas('detail');c.fillStyle=C.dark;c.fillRect(0,0,w,h);const runs=show?[{s:a,p:baseline,col:C.base,label:'Baseline'},{s:valid?display:null,p:config,col:C.current,label:'Current'}]:[{s:valid?display:null,p:config,col:C.current,label:'Current'}],pw=w/runs.length;
 for(let i=0;i<runs.length;i++){const {s,p,col,label}=runs[i],xx=i*pw,cy=h*.50,cx=xx+pw*.5;const scale=Math.min(pw/135,h/145);
  c.save();c.beginPath();c.rect(xx,0,pw,h);c.clip();text(c,label,cx,13,col,11,'center',600);if(!s){text(c,'Not reached',cx,cy,C.muted,12,'center');c.restore();continue}
  function tinyCar(y=cy){rr(c,cx-18*scale,y-36*scale,36*scale,72*scale,8*scale,'#516a75');rr(c,cx-13*scale,y-15*scale,26*scale,15*scale,3,'#21333b')}
  function bar(x,y,frac,color,width=pw*.76){rr(c,x,y,width,7,3,'#2c3b44');rr(c,x,y,clamp(frac,0,1)*width,7,3,color)}
  function pair(j,k,title){const l=s.tires[j].load,r=s.tires[k].load,total=l+r;let yy=title==='Front'?h*.34:h*.65;text(c,title,cx,yy-14,C.muted,10,'center');let x=xx+pw*.13,width=pw*.74;rr(c,x,yy,width,10,3,'#30434d');rr(c,x,yy,width*l/total,10,3,col);rr(c,x+width*l/total,yy,width*r/total,10,3,'#536c79');text(c,fmt(l/1000,1)+' / '+fmt(r/1000,1)+' kN',cx,yy+22,C.text,10,'center')}
  if(group==='roll'){pair(0,1,'Front');pair(2,3,'Rear');const f=P.transferShare(s);text(c,f===null?'No transfer':fmt(f)+'% front',cx,h-11,col,11,'center',650);}
  else if(group==='pressure'){let j=s.tires[0].load>s.tires[1].load?0:1;const q=s.tires[j];let width=clamp(Math.sqrt(q.patch)*3.4,18,53)*scale,depth=width*.65;rr(c,cx-width/2,cy-depth/2,width,depth,5*scale,col);for(let n=-2;n<=2;n++)ln(c,[[cx+n*width/7,cy-depth*.36],[cx+n*width/7,cy+depth*.36]],'#1b4644',.7);text(c,fmt(q.patch)+' cm²',cx,h*.23,C.text,11,'center');text(c,fmt(q.pressure,1)+' psi · loaded front',cx,h-13,C.muted,10,'center')}
  else if(group==='camber'){let ground=h*.76;ln(c,[[xx+10,ground],[xx+pw-10,ground]],'#70818c',1);rr(c,cx-31*scale,ground-36*scale,62*scale,20*scale,4,'#627b86');for(let j=0;j<2;j++){let q=s.tires[j],x=cx+(j?1:-1)*36*scale,ang=q.camber*rad*(j?-1:1)*3;rectWheel(c,x,ground-19*scale,ang,tyreColor(q),10*scale,36*scale);text(c,fmt(q.camber,1)+'°',x,ground+12,C.text,10,'center')}text(c,'Front · angles ×3',cx,h*.27,C.muted,10,'center')}
  else if(group==='toe'){tinyCar();for(let j=0;j<4;j++){let front=j<2,left=j%2===0,ang=(front?p.toeF:p.toeR)*rad*(left?1:-1)*16;rectWheel(c,cx+(left?-26:26)*scale,cy+(front?-25:25)*scale,ang,col,9*scale,19*scale)}text(c,'F '+fmt(p.toeF,2)+'° / R '+fmt(p.toeR,2)+'°',cx,h-11,C.text,10,'center')}
  else if(group==='spring'||group==='damper'){const road=s.tires.map(q=>q.road),tr=s.tires.map(q=>q.travel);let gy=h*.74;ln(c,[[xx+10,gy],[xx+pw-10,gy]],'#7d9198',1);c.save();c.translate(cx,gy-23*scale);c.rotate(clamp(s.roll*3,-.25,.25));rr(c,-34*scale,-12*scale,68*scale,19*scale,4,col);c.restore();for(let j=0;j<2;j++){let x=cx+(j?1:-1)*34*scale,wy=gy-8*scale-clamp(road[j]*120,-8,8)*scale;rectWheel(c,x,wy,0,tyreColor(s.tires[j]),11*scale,15*scale);const ny=gy-22*scale+clamp(tr[j]*180,-9,9)*scale;let zig=[[x,wy-8*scale]];for(let z=1;z<=5;z++)zig.push([x+(z%2?-4:4)*scale,wy-8*scale+(ny-(wy-8*scale))*z/6]);zig.push([x,ny]);ln(c,zig,C.text,1.4)}
   text(c,'Roll '+fmt(s.roll*deg,1)+'°',cx,h*.26,C.text,11,'center');text(c,'Travel '+fmt(tr[0]*1000,0)+' / '+fmt(tr[1]*1000,0)+' mm',cx,h-12,C.muted,10,'center')}
  else if(group==='height'||group==='wing'){const gy=h*.76;ln(c,[[xx+8,gy],[xx+pw-8,gy]],'#74858c',1);let front=cx-39*scale,rear=cx+39*scale,fy=gy-(16+p.hF*.095)*scale,ry=gy-(16+p.hR*.095)*scale;ln(c,[[front,fy],[rear,ry]],col,9*scale);for(let x of [front+8*scale,rear-8*scale]){c.beginPath();c.arc(x,gy-8*scale,8*scale,0,Math.PI*2);c.fillStyle='#3d4d56';c.fill()}ln(c,[[rear-5*scale,ry-12*scale],[rear+9*scale,ry-12*scale-p.wing*.32*scale]],col,3*scale);for(const [x,force] of [[front+11*scale,s.aeroF],[rear-12*scale,s.aeroR]])arrow(c,x,h*.20,0,clamp(force/30,4,h*.3),C.blue,2);if(group==='wing'){arrow(c,cx,gy-37*scale,clamp(s.drag/30,3,pw*.28),0,C.orange,1.5);text(c,fmt(s.aeroF+s.aeroR)+' N down',cx,h-12,C.text,10,'center')}else text(c,fmt(p.hF)+' / '+fmt(p.hR)+' mm',cx,h-12,C.text,10,'center')}
  else if(group==='diff'||group==='brake'){const indices=group==='diff'?[[2],[3]]:[[0,1],[2,3]],names=group==='diff'?['Rear left','Rear right']:['Front axle','Rear axle'];indices.forEach((list,k)=>{let force=list.reduce((v,j)=>v+Math.abs(s.tires[j].fx),0),requested=list.reduce((v,j)=>v+Math.abs(s.tires[j].request),0),limit=list.reduce((v,j)=>v+s.tires[j].maxX,0),yy=h*(.34+k*.32),bw=pw*.74;let x=xx+pw*.13;text(c,names[k],cx,yy-14,C.muted,10,'center');bar(x,yy,force/Math.max(1,limit,requested),requested>force+20?C.red:col,bw);let mark=x+bw*clamp(requested/Math.max(1,limit,requested),0,1);ln(c,[[mark,yy-3],[mark,yy+10]],C.text,1.2);text(c,fmt(force)+' / '+fmt(requested)+' N',cx,yy+18,C.text,10,'center')});text(c,'Delivered / requested',cx,h-10,C.muted,9,'center')}
  c.restore();if(i===0&&runs.length===2)ln(c,[[pw,6],[pw,h-6]],C.grid,.8);
 }
 const notes={roll:'Left / right normal loads · front share of lateral transfer',pressure:'Approximate area of the more heavily loaded front tyre',camber:'Dynamic front camber · wheels exaggerated for clarity',toe:'Static alignment only · steering input omitted',spring:'Front suspension travel from road input · simplified body roll',damper:'Front suspension travel from road input · simplified response',height:'Configured clearances and calculated downforce arrows',wing:'Downforce (blue) · drag (amber)',diff:'Red = demanded force exceeds available longitudinal grip',brake:'Red = demanded brake force exceeds available longitudinal grip'};
 set('detail-foot',notes[group]);
}
function telemetry(v){
 const {a,b,display:s,valid,show}=v,bal=b?.balance,baseBal=a.balance;set('phase',headingLabel(a.station));set('time',fmt(t,2)+' s');$('scrub').value=t;
 set('track-status',!valid?'Position not reached':s.offTrack?'Off track':Math.abs(Math.atan2(s.v,s.u))*deg>18?'Large sideslip':'On track');$('track-status').classList.toggle('warn',!valid||s.offTrack||Math.abs(Math.atan2(s.v,s.u))*deg>18);
 const state=!valid?'Position not reached':!bal?'Straight-line / no balance':Math.abs(bal.sideslip)>18?'Large sideslip':bal.value>.45?'Understeer tendency':bal.value<-.45?'Oversteer tendency':'Near-neutral balance';
 set('balance-state',state);$('balance-state').style.color=state.startsWith('Under')?C.orange:state.startsWith('Over')?C.blue:state==='Near-neutral balance'?C.green:C.muted;
 set('balance-value',bal?signed(bal.value,2)+'° slip difference':'');$('current-marker').hidden=!bal;$('base-marker').hidden=!show||!baseBal;if(bal)$('current-marker').style.left=clamp(50+bal.value/6*50,0,100)+'%';if(baseBal)$('base-marker').style.left=clamp(50+baseBal.value/6*50,0,100)+'%';
 set('front-slip',bal?fmt(bal.front,1)+'°':'—');set('rear-slip',bal?fmt(bal.rear,1)+'°':'—');
 set('speed',valid?fmt(s.speed*3.6)+' km/h':'—');set('speedd',valid&&show?signed((s.speed-a.speed)*3.6,1)+' km/h vs base':'');set('g',valid?fmt(Math.abs(s.ay)/9.81,2)+' g':'—');set('gd',valid&&show?signed((Math.abs(s.ay)-Math.abs(a.ay))/9.81,2)+' g vs base':'');
 let off=valid?s.offset-a.offset:0;const sameDirection=Math.sign(route.point(a.station).k);off*=sameDirection||1;
 set('offset',valid&&show?signed(off,2)+' m':'—');set('offsetd',!valid||!show?'':Math.abs(off)<.005?'Matches baseline':sameDirection?(off>0?'Wider than baseline':'Tighter than baseline'):(off>0?'Left of baseline':'Right of baseline'));
 set('yaw',valid?fmt(s.w*deg,1)+'°/s':'—');set('yawd',valid&&show?signed((s.w-a.w)*deg,1)+'°/s vs base':'');
 const ex=route.cfg.stop?route.finish:route.exit,ae=P.atStation(base,ex),be=P.atStation(cur,ex),af=P.atStation(base,route.finish),bf=P.atStation(cur,route.finish);
 const invalid=bf&&cur.arr.some(q=>q.time<=bf.time&&q.offTrack);
 set('exitspeed',be?fmt(be.speed*3.6)+' km/h':'—');set('exitspeedd',be&&ae&&show?signed((be.speed-ae.speed)*3.6,1)+' km/h vs base':'');
 set('resulttime',bf?fmt(bf.time,2)+' s':'Not reached');set('resulttimed',invalid?'Off-track run':af&&bf&&show?signed(bf.time-af.time,2)+' s vs base':'');
 let count=Object.keys(config).filter(k=>config[k]!==baseline[k]).length;set('changes',count?count+' changed':'Matches baseline');
 const names=['Front left','Front right','Rear left','Rear right'];$('tires').innerHTML=names.map((n,j)=>'<div class="tyre"><div class="tyre-line"><span>'+n+'</span><strong>'+(valid?fmt(s.tires[j].use)+'%':'—')+'</strong></div><div class="tyre-bar"><i style="width:'+(valid?s.tires[j].use:0)+'%;background:'+(valid?tyreColor(s.tires[j]):C.grid)+'"></i>'+(show?'<b style="left:'+clamp(a.tires[j].use,.5,99.5)+'%"></b>':'')+'</div><div class="tyre-line">'+(valid?fmt(s.tires[j].load/1000,2)+' kN':'')+'</div></div>').join('');
 const share=valid?P.transferShare(s):null,bs=P.transferShare(a);set('transfer',share===null?'—':fmt(share)+'%');set('transferd',share!==null&&bs!==null&&show?signed(share-bs,1)+' pp vs base':'');
 let steer=valid?clamp(s.ctrl.steer/.43*50,-50,50):0;$('steer').style.left=(steer<0?50+steer:50)+'%';$('steer').style.width=Math.abs(steer)+'%';$('brake').style.width=(valid?clamp(-s.ctrl.acc/8.7*100,0,100):0)+'%';$('throttle').style.width=(valid?clamp(s.ctrl.acc/5.3*100,0,100):0)+'%';
 for(const btn of root.querySelectorAll('[data-jump]')){const q=P.atStation(base,phaseJumps()[btn.dataset.jump]);btn.textContent=route.cfg.stop&&btn.dataset.jump==='apex'?'Heavy brake':btn.dataset.jump[0].toUpperCase()+btn.dataset.jump.slice(1);btn.setAttribute('aria-current',String(q&&Math.abs(q.time-t)<.1))}
}
function render(){if(!base||!cur)return;const v=selected();telemetry(v);drawTrack(v);drawChart(v);drawDetail(v)}
$('scrub').addEventListener('input',e=>{pause();t=+e.target.value;render()});
root.querySelectorAll('[data-jump]').forEach(e=>e.addEventListener('click',()=>{pause();t=P.atStation(base,phaseJumps()[e.dataset.jump])?.time||0;render()}));
$('balance-chart').addEventListener('pointerdown',e=>{pause();const el=$('balance-chart'),rect=el.getBoundingClientRect();t=clamp((e.clientX-rect.left-34)/(rect.width-42),0,1)*route.cfg.duration;render()});
for(const k of ['align','compare','zoom','forces'])$(k).addEventListener('change',render);
$('balance-info').addEventListener('click',()=>{$('balance-detail').hidden=!$('balance-detail').hidden;$('balance-info').setAttribute('aria-expanded',String(!$('balance-detail').hidden))});
$('parameter-info').addEventListener('click',()=>{$('desc').hidden=!$('desc').hidden;$('parameter-info').setAttribute('aria-expanded',String(!$('desc').hidden))});
$('related').addEventListener('click',()=>{changeScenario(groups[group].scenario);$('related').hidden=true});
$('save').addEventListener('click',()=>{baseline={...config};updateControls();compute()});
$('reset').addEventListener('click',()=>{config={...baseline};updateControls();compute()});
$('isolate').addEventListener('click',()=>{let keep=Object.fromEntries(groups[group].params.map(([k])=>[k,config[k]]));config={...baseline,...keep};updateControls();compute()});
$('factory').addEventListener('click',()=>{config={...P.defaults};baseline={...P.defaults};updateControls();compute()});
function changeMode(m){pause();mode=m;$('fixed').setAttribute('aria-pressed',String(m==='fixed'));$('adaptive').setAttribute('aria-pressed',String(m==='adaptive'));compute(true)}
$('fixed').addEventListener('click',()=>changeMode('fixed'));$('adaptive').addEventListener('click',()=>changeMode('adaptive'));
$('play').addEventListener('click',()=>{if(running){pause();return}if(t>=route.cfg.duration-.01)t=0;running=true;set('play-label','Pause');set('play-icon','Ⅱ');$('play').setAttribute('aria-label','Pause replay');prev=performance.now();requestAnimationFrame(tick)});
function tick(now){if(!running)return;t=clamp(t+(now-prev)/1000*.7,0,route.cfg.duration);prev=now;render();if(t>=route.cfg.duration){pause();return}requestAnimationFrame(tick)}
updateControls();compute(true);set('scenario-name',route.cfg.label);$('scrub').max=route.cfg.duration;
new ResizeObserver(()=>render()).observe(root);
})();
