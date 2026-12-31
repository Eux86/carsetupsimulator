/* Generic four-tyre educational vehicle dynamics model. SI units internally. */
(function(root,factory){const v=factory();if(typeof module==='object'&&module.exports)module.exports=v;else root.CornerPhysics=v;})(typeof globalThis==='object'?globalThis:this,()=>{
'use strict';
const clamp=(v,l,h)=>Math.max(l,Math.min(h,v)),mix=(a,b,t)=>a+(b-a)*t, norm=r=>Math.atan2(Math.sin(r),Math.cos(r)),rad=Math.PI/180,deg=180/Math.PI;
const defaults={arbF:100,arbR:100,pF:27.5,pR:27.5,cF:-3,cR:-2.5,toeF:-.05,toeR:.1,sF:120,sR:120,bF:6,bR:6,rF:8,rR:8,hF:55,hR:65,wing:6,diff:40,bias:59};
const DT=.01,M=1350,A=1.38,B=1.42,WB=A+B,TRACK=1.66,I=2150,G=9.81;
const scenarios={
 medium:{label:'Medium corner',radius:36,entry:62,exit:100,top:28,corner:20.2,duration:9,arcs:[[36,90]],description:'Balanced medium-speed corner'},
 hairpin:{label:'Hairpin',entry:75,exit:65,top:27,corner:11.5,duration:11,arcs:[[13,165]],description:'Tight braking and traction'},
 sweeper:{label:'Fast sweeper',entry:75,exit:120,top:38,corner:30,duration:9.5,arcs:[[80,70]],description:'Aerodynamics at higher speed'},
 chicane:{label:'Chicane',entry:55,exit:80,top:25,corner:15,duration:10,arcs:[[25,55],[0,9],[25,-100],[0,9],[25,45]],description:'Rapid changes of direction'},
 bumps:{label:'Bumpy corner',entry:62,exit:85,top:26,corner:18.5,duration:9.5,arcs:[[36,90]],bumps:true,description:'One-sided kerbs and road bumps'},
 braking:{label:'Braking zone',entry:45,exit:120,top:30,corner:7,duration:10,arcs:[],stop:true,description:'Straight-line heavy braking'}
};
function geometry(key){
 const cfg=scenarios[key]||scenarios.medium, pts=[{x:0,y:0,h:0,s:0,k:0}],turns=[], segs=[];
 let x=0,y=0,h=0,s=0;
 function add(len,k){if(len<=0)return;const start=s,n=Math.ceil(len/.4),ds=len/n;segs.push({start,end:start+len,k});for(let i=0;i<n;i++){let mid=h+k*ds/2;x+=Math.cos(mid)*ds;y+=Math.sin(mid)*ds;h+=k*ds;s+=ds;pts.push({x,y,h,s,k});}if(k)turns.push({start,end:s,k});}
 add(cfg.entry,0);for(const [r,angle] of cfg.arcs){if(r===0)add(angle,0);else add(Math.abs(r*angle*rad),Math.sign(angle)/r);}
 const exit=s;add(cfg.exit,0);
 const total=s,entry=cfg.entry,apex=turns.length?(turns[0].start+turns[0].end)/2:entry+12,finish=cfg.stop?entry+45:exit+Math.min(35,cfg.exit);
 function point(st){st=clamp(st,0,total);let lo=0,hi=pts.length-1;while(hi-lo>1){let mid=(lo+hi)>>1;if(pts[mid].s<=st)lo=mid;else hi=mid;}let p=pts[lo],q=pts[hi],f=clamp((st-p.s)/(q.s-p.s||1),0,1);return{x:mix(p.x,q.x,f),y:mix(p.y,q.y,f),h:mix(p.h,q.h,f),s:st,k:q.k};}
 function project(px,py,hint=0){let best=Infinity,bs=0,bd=0;for(let i=0;i<pts.length-1;i++){let p=pts[i],q=pts[i+1],dx=q.x-p.x,dy=q.y-p.y,t=clamp(((px-p.x)*dx+(py-p.y)*dy)/(dx*dx+dy*dy),0,1),xx=p.x+dx*t,yy=p.y+dy*t,d=(px-xx)**2+(py-yy)**2,station=mix(p.s,q.s,t); // prefer nearby branch on crossing tracks
 let score=d+Math.max(0,Math.abs(station-hint)-30)*.12;if(score<best){best=score;bs=station;bd=(px-xx)*Math.sin(mix(p.h,q.h,t))-(py-yy)*Math.cos(mix(p.h,q.h,t));}}
 return {s:bs,offset:bd};}
 function road(st,j){if(!cfg.bumps)return 0;let z=0;for(let i=0;i<6;i++){let c=entry+5+i*7.5;if(j>=2)c+=WB;if(j%2===0&&i!==4)continue;let d=(st-c)/1.05;if(Math.abs(d)<1)z+=.035*Math.cos(Math.PI*d/2)**2;}return z;}
 return {cfg,pts,turns,segs,total,entry,apex,exit,finish,point,project,road,width:13.6};
}
function driver(st,route,adaptive){
 const speed=Math.hypot(st.u,st.v),pr=route.project(st.x,st.y,st.station),s=pr.s,cfg=route.cfg,look=clamp(speed*.36,6,13),target=route.point(s+look);
 let angle=norm(Math.atan2(target.y-st.y,target.x-st.x)-st.h);
 let steer=clamp(Math.atan2(2*WB*Math.sin(angle),Math.hypot(target.x-st.x,target.y-st.y)),-.43,.43);
 let desired=cfg.top;
 if(cfg.stop){desired=s<route.entry?cfg.top:Math.max(3,Math.sqrt(Math.max(0,cfg.top**2-2*8.6*(s-route.entry))));}
 else if(s<route.entry)desired=Math.min(cfg.top,Math.sqrt(cfg.corner**2+2*5.7*Math.max(0,route.entry-s-5)));
 else if(s<route.exit-5)desired=cfg.corner;
 else desired=Math.min(cfg.top+3,cfg.corner+Math.max(0,s-route.exit+5)*.30);
 let acc=clamp((desired-speed)*2.1,-8.7,5.3);
 // Ordinary path-following feedback; adaptive mode uses tyre reserve and sideslip to moderate throttle/steering.
 if(adaptive && st.tires){
  const maxUse=Math.max(...st.tires.map(q=>q.use))/100, rearSlip=Math.abs(st.v/Math.max(2,st.u));
  const correction=clamp(-Math.atan2(st.v,Math.max(2,st.u))*.35,-.18,.18);
  steer=clamp(steer+correction,-.43,.43);
  if(!cfg.stop && s>route.entry-9&&s<route.exit+12){if(maxUse>.94&&acc>0)acc*=clamp((1.05-maxUse)/.11,0,1);if(rearSlip>.10)acc=Math.min(acc,-1.2*clamp(rearSlip/.1,0,3));}
 }
 return {steer,acc};
}
function handling(st,route){
 const at=route.point(st.station),turn=at.k;
 if(Math.abs(turn)<.002||st.speed<3)return null;
 const direction=Math.sign(turn);
 // Force-generating slip per axle, signed with corner direction; normal-load-weighted.
 function axle(j){const q=st.tires.slice(j,j+2),load=q[0].load+q[1].load;return -direction*(q[0].slip*q[0].load+q[1].slip*q[1].load)/Math.max(1,load);}
 const f=axle(0),r=axle(2);
 return {front:f,rear:r,value:f-r,sideslip:Math.atan2(st.v,st.u)*deg,frontUse:(st.tires[0].use+st.tires[1].use)/2,rearUse:(st.tires[2].use+st.tires[3].use)/2};
}
function simulate(p,route,inputs=null,adaptive=false){
 let st={x:0,y:0,h:0,u:route.cfg.top-1,v:0,w:0,ax:0,ay:0,roll:0,rollV:0,pitch:0,station:0},arr=[],commands=[],vSusp=Array.from({length:4},()=>({zs:0,zu:0,vs:0,vu:0,road:0}));
 for(let i=0;i<=Math.round(route.cfg.duration/DT);i++){
  const ctrl=inputs?inputs[Math.min(i,inputs.length-1)]:driver(st,route,adaptive);commands.push(ctrl);
  let {u,v,w}=st;const speed=Math.hypot(u,v),q=.5*1.225*speed*speed;
  const hCG=.46+((p.hF+p.hR)-120)/2000, floor=clamp(1-((p.hF-50)/40)**2*.55,.2,1.15),aeroF=q*.50*floor,aeroR=q*(.50+.065*p.wing)*floor,drag=q*(.78+.007*p.wing*p.wing)+200;
  const kF=p.sF*.72+p.arbF*.80,kR=p.sR*.72+p.arbR*.80,rollSplit=kF/(kF+kR);
  let rollTarget=M*st.ay*hCG/((kF+kR)*1750),wn=5.8*Math.sqrt((kF+kR)/332.8),zeta=clamp((p.bF+p.bR+p.rF+p.rR)/34,.22,1.45);
  st.rollV+=(wn*wn*(rollTarget-st.roll)-2*zeta*wn*st.rollV)*DT;st.roll+=st.rollV*DT;
  const pitchRate=4.6*28/(p.bF+p.bR+p.rF+p.rR);st.pitch+=clamp(pitchRate*DT,0,1)*(st.ax-st.pitch);
  const pitchTransfer=M*st.pitch*hCG/WB,front=Math.max(100,M*G*B/WB-pitchTransfer+aeroF),rear=Math.max(100,M*G*A/WB+pitchTransfer+aeroR);
  const totalTransfer=M*st.ay*hCG/TRACK,elastic=st.roll*(kF+kR)*1750/TRACK,df=totalTransfer*.25*.51+elastic*.75*rollSplit,dr=totalTransfer*.25*.49+elastic*.75*(1-rollSplit);
  const actualDf=clamp(df,-front/2+25,front/2-25),actualDr=clamp(dr,-rear/2+25,rear/2-25);
  let loads=[front/2+actualDf,front/2-actualDf,rear/2+actualDr,rear/2-actualDr];
  // Independent linear quarter-car response to bumps: incremental sprung and unsprung displacement.
  for(let j=0;j<4;j++){let v=vSusp[j],f=j<2,k=(f?p.sF:p.sR)*1000,baseLoad=loads[j],road=route.road(st.station,j),rv=(road-v.road)/DT,compression=v.vu-v.vs,c=400+270*(compression>=0?(f?p.bF:p.bR):(f?p.rF:p.rR));
   let force=k*(v.zu-v.zs)+c*compression,ft=235000*(road-v.zu)+140*(rv-v.vu);
   v.vs+=force/(M/4-42)*DT;v.zs+=v.vs*DT;v.vu+=(Math.max(-baseLoad,ft)-force)/42*DT;v.zu+=v.vu*DT;v.road=road;
   loads[j]=Math.max(25,baseLoad+ft);
  }
  const demand=M*ctrl.acc,lock=p.diff/100,leftDrive=.5+lock*.7*(loads[2]-loads[3])/(loads[2]+loads[3]);
  let req=demand<0?[demand*p.bias/200,demand*p.bias/200,demand*(1-p.bias/100)/2,demand*(1-p.bias/100)/2]:[0,0,demand*leftDrive,demand*(1-leftDrive)];
  let Fx=-drag,Fy=0,T=0,tires=[];
  for(let j=0;j<4;j++){
   let f=j<2,left=j%2===0,wx=f?A:-B,wy=left?-TRACK/2:TRACK/2,toe=(f?p.toeF:p.toeR)*rad*(left?1:-1),steer=(f?ctrl.steer:0)+toe;
   const vx=u-w*wy,vy=v+w*wx,along=vx*Math.cos(steer)+vy*Math.sin(steer),cross=-vx*Math.sin(steer)+vy*Math.cos(steer),slip=Math.atan2(cross,Math.max(2,along)),pressure=f?p.pF:p.pR,staticCamber=f?p.cF:p.cR;
   const outside=(left?1:-1)*Math.sign(st.ay||1),camber=staticCamber+outside*Math.abs(st.roll)*deg*.6;
   const mu=1.58*Math.pow(3500/loads[j],.18)*clamp(1-.009*(pressure-27.5)**2,.66,1),camLat=clamp(1-.017*(camber+2.3)**2,.63,1),camLong=clamp(1-.012*staticCamber*staticCamber,.64,1);
   const maxY=mu*loads[j]*camLat,maxX=mu*loads[j]*camLong,fx=clamp(req[j],-maxX,maxX),cap=Math.sqrt(Math.max(.02,1-(fx/maxX)**2)),cAlpha=(f?65000:69000)*Math.pow(loads[j]/3500,.70)*clamp(1+(pressure-27.5)*.045,.72,1.3);
   const fy=-maxY*cap*Math.tanh(cAlpha*slip/Math.max(100,maxY*cap)),bx=fx*Math.cos(steer)-fy*Math.sin(steer),by=fx*Math.sin(steer)+fy*Math.cos(steer);
   Fx+=bx;Fy+=by;T+=wx*by-wy*bx;
   const s=vSusp[j];tires.push({use:Math.min(100,100*Math.hypot(fx/maxX,fy/maxY)),slip:slip*deg,load:loads[j],fy,fx,bx,by,steer,camber,pressure,maxX,maxY,request:req[j],limited:Math.max(0,Math.abs(req[j])-Math.abs(fx)),travel:(s.zu-s.zs),road:s.road,patch:loads[j]/(pressure*6894.76)*10000});
  }
  if(demand>0)T-=lock*lock*2200*clamp(w,-1.2,1.2)*clamp(demand/3000,0,1);
  st.ax=Fx/M;st.ay=Fy/M;st.tires=tires;
  const pr=route.project(st.x,st.y,st.station);st.station=pr.s;
  const sample={...st,speed,tires,ctrl,offset:pr.offset,aeroF,aeroR,drag,time:i*DT,offTrack:Math.abs(pr.offset)>route.width/2-1};
  sample.balance=handling(sample,route);arr.push(sample);
  st.u=Math.max(.4,st.u+(st.ax+st.w*st.v)*DT);st.v+=(st.ay-st.w*st.u)*DT;st.w+=T/I*DT;st.h+=st.w*DT;st.x+=(st.u*Math.cos(st.h)-st.v*Math.sin(st.h))*DT;st.y+=(st.u*Math.sin(st.h)+st.v*Math.cos(st.h))*DT;
 }
 return {arr,commands};
}
function atTime(run,t){return run.arr[clamp(Math.round(t/DT),0,run.arr.length-1)];}
function atStation(run,s){const i=run.arr.findIndex(q=>q.station>=s);return i<0?null:run.arr[i];}
function transferShare(st){let f=Math.abs(st.tires[0].load-st.tires[1].load),r=Math.abs(st.tires[2].load-st.tires[3].load);return f+r<5?null:100*f/(f+r);}
return {defaults,scenarios,geometry,simulate,atTime,atStation,transferShare,clamp,DT,rad,deg,constants:{M,A,B,WB,TRACK,G}};
});
