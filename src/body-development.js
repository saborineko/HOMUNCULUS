import {clamp} from './controller.js';

function supportError(points,com){
  const p=points.map(p=>p.slice(0,2)).sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
  if(!p.length)return 1;
  const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
  const half=ps=>{const h=[];for(const v of ps){while(h.length>1&&cross(h.at(-2),h.at(-1),v)<=0)h.pop();h.push(v);}return h;};
  const a=half(p),b=half(p.slice().reverse());a.pop();b.pop();const hull=[...a,...b];
  if(hull.length>=3&&hull.every((v,i)=>cross(v,hull[(i+1)%hull.length],com)>=-1e-8))return 0;
  return Math.min(...(hull.length?hull:p).map((a,i)=>{const b=hull[(i+1)%hull.length]||a,dx=b[0]-a[0],dy=b[1]-a[1],t=clamp(((com[0]-a[0])*dx+(com[1]-a[1])*dy)/(dx*dx+dy*dy||1),0,1);return Math.hypot(com[0]-a[0]-t*dx,com[1]-a[1]-t*dy);}));
}

// Evidence of bodily support and locomotion, measured only in the live world.
// Episode thresholds are designer priors. A strategy name is never an ability.
export class BodyDevelopment {
  constructor(mj, model, controller) {
    this.mj=mj; this.model=model; this.controller=controller;
    this.ids=Object.fromEntries(['pelvis','torso','head',...['L','R'].flatMap(s=>['upperarm','forearm','palm','finger','thumb','thigh','shin','foot'].map(n=>s+n))].map(n=>[n,mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY.value,n)]));
    this.names=Object.fromEntries(Object.entries(this.ids).map(([n,id])=>[id,n]));
    this.force=new mj.DoubleBuffer(6);
    this.data={seconds:0,armSupportSeconds:0,quadrupedSeconds:0,crawlDistance:0,groundTravel:0,standingSeconds:0,singleSupportSeconds:0,weightTransfers:0,falls:0,rolls:0,crawlCycles:0,walkDistance:0,excludedSeconds:0,maxStanding:0,maxQuadruped:0,maxArmSupport:0,maxSingleSupport:0,slipDistance:0,episodes:Object.fromEntries(['roll','arms','quadruped','crawl','stand','single','walk','reach','grip','hold'].map(k=>[k,{count:0,contexts:[],last:-1000}])),history:[]};
    this.timers={arms:0,quadruped:0,stand:0,single:0,roll:0,crawl:0,reach:0,grip:0,hold:0};
    this.active={};this.offTimers={};this.wasUpright=false;this.last=null;this.origin=null;this.lastSupport=null;this.supportChanges=0;this.walkOrigin=null;this.lastWeight=null;this.rollOrigin=null;this.excludedUntil=0;this.current=null;
  }
  pos(d,n){return Array.from(d.xpos.slice(this.ids[n]*3,this.ids[n]*3+3));}
  support(d,forces=true){
    const points=[],parts=new Set(),footNames=new Set(),loads={};const v=d.contact;
    try{for(let i=0;i<d.ncon;i++){const c=v.get(i);try{
      const g=Array.from(c.geom);if(!g.includes(this.controller.floor)||c.dist>.002)continue;
      const id=this.model.geom_bodyid[g.find(x=>x!==this.controller.floor)],name=this.names[id];if(!name)continue;
      let force=1;if(forces){this.mj.mj_contactForce(this.model,d,i,this.force);force=Math.abs(this.force.GetView()[0]);if(force<2)continue;}
      const group=/palm|finger|thumb|forearm|upperarm/.test(name)?name[0]+'arm':/foot|shin/.test(name)?name[0]+'leg':name;
      parts.add(group);loads[group]=(loads[group]||0)+force;points.push(Array.from(c.pos));
      if(/foot/.test(name))footNames.add(name);
    }finally{c.delete();}}}finally{v.delete();}
    const arms=['Larm','Rarm'].filter(n=>parts.has(n)).length,legs=['Lleg','Rleg'].filter(n=>parts.has(n)).length;
    const feet=footNames.size;
    const trunk=parts.has('pelvis')||parts.has('torso')||parts.has('head')||parts.has('Lthigh')||parts.has('Rthigh');
    const p=this.pos(d,'pelvis'),h=this.pos(d,'head'),com=Array.from(d.subtree_com.slice(this.ids.pelvis*3,this.ids.pelvis*3+3));
    const error=supportError(points,com);
    return {arms,legs,feet,trunk,parts:[...parts],loads,p,h,com,error,clear:!trunk&&p[2]>.18&&h[2]>.22,points};
  }
  certify(key,condition,dt,time,threshold,context){
    this.timers[key]=condition?this.timers[key]+dt:0;
    if(!condition){this.offTimers[key]=(this.offTimers[key]||0)+dt;if(this.offTimers[key]>=1)this.active[key]=false;return;}
    this.offTimers[key]=0;
    if(this.timers[key]+1e-8<threshold||this.active[key])return;
    const e=this.data.episodes[key];if(time-e.last<2)return;
    this.active[key]=true;e.count++;e.last=time;if(!e.contexts.includes(context)){e.contexts.push(context);if(e.contexts.length>16)e.contexts.shift();}
    this.data.history.push({time,type:key,context});if(this.data.history.length>100)this.data.history.shift();
  }
  observe(d,dt,externalUntil=0){
    const s=this.support(d),o=this.controller.sense(d),m=this.data,time=d.time;
    this.current=s;
    if(time<Math.max(this.excludedUntil,externalUntil)){m.excludedSeconds+=dt;this.last=null;this.origin=null;this.rollOrigin=null;this.timers=Object.fromEntries(Object.keys(this.timers).map(k=>[k,0]));return;}
    m.seconds+=dt;
    const context=[Math.round(o.forward),Math.round(o.u),Math.round(s.p[2]*2)].join('/');
    const arms=s.arms>0&&s.h[2]>.2&&o.speed<1.5;
    const quad=s.arms>0&&s.legs>0&&s.arms+s.legs>=3&&s.clear&&s.error<.18&&o.speed<1;
    const stand=o.standing&&s.feet===2&&s.arms===0&&!s.trunk;
    const single=s.feet===1&&s.arms===0&&!s.trunk&&s.p[2]>.7&&s.h[2]>1.15&&o.u>.65&&s.error<.13&&o.speed<.5;
    let slip=0,travel=0;
    if(this.last){
      travel=Math.hypot(s.p[0]-this.last.p[0],s.p[1]-this.last.p[1]);
      if(s.p[2]<.65)m.groundTravel+=travel;
      for(const n of ['Lpalm','Rpalm','Lfoot','Rfoot'])if(s.parts.includes(n[0]+(/foot/.test(n)?'leg':'arm'))&&this.last.parts.includes(n[0]+(/foot/.test(n)?'leg':'arm'))){const p=this.pos(d,n),prior=this.last.limbs[n];slip+=Math.hypot(p[0]-prior[0],p[1]-prior[1]);}
      if(this.wasUpright&&s.p[2]<.55){m.falls++;this.wasUpright=false;}
    }
    m.slipDistance+=slip;
    const mask=s.parts.filter(n=>/arm|leg/.test(n)).sort().join(',');
    if(quad){this.origin??=s.p.slice();if(this.lastSupport!==null&&this.lastSupport!==mask)this.supportChanges++;this.lastSupport=mask;}
    else {this.origin=null;this.supportChanges=0;this.lastSupport=null;}
    const crawl=quad&&this.origin&&this.supportChanges>=2&&Math.hypot(s.p[0]-this.origin[0],s.p[1]-this.origin[1])>.12&&slip/Math.max(dt,.001)<.5;
    if(crawl)m.crawlDistance+=travel;
    m.crawlCycles=Math.floor(this.supportChanges/2);
    if(stand)this.wasUpright=true;
    if(arms)m.armSupportSeconds+=dt;if(quad)m.quadrupedSeconds+=dt;if(stand)m.standingSeconds+=dt;if(single)m.singleSupportSeconds+=dt;
    const weight=(s.loads.Lleg||0)-(s.loads.Rleg||0);if(stand&&Math.abs(weight)>25){const side=Math.sign(weight);if(this.lastWeight!==null&&side!==this.lastWeight)m.weightTransfers++;this.lastWeight=side;}
    if(s.p[2]<.45){this.rollOrigin??=[o.forward,o.u];}else this.rollOrigin=null;
    const rolled=this.rollOrigin&&Math.hypot(o.forward-this.rollOrigin[0],o.u-this.rollOrigin[1])>1.2&&o.speed<.5;
    for(const [key,ok,threshold] of [['arms',arms,.75],['quadruped',quad,1],['stand',stand,3],['single',single,.5],['roll',rolled,.3],['crawl',crawl,.5]])this.certify(key,ok,dt,time,threshold,context);
    m.rolls=m.episodes.roll.count;
    this.certify('reach',s.arms+s.legs>=2&&this.controller.sensors.contacts.hand>0,dt,time,.3,context);
    this.certify('grip',this.controller.sensors.contacts.grip,dt,time,.3,context);
    this.certify('hold',this.controller.sensors.holdSeconds>=.5,dt,time,.1,context);
    m.maxStanding=Math.max(m.maxStanding,this.timers.stand);m.maxQuadruped=Math.max(m.maxQuadruped,this.timers.quadruped);m.maxArmSupport=Math.max(m.maxArmSupport,this.timers.arms);m.maxSingleSupport=Math.max(m.maxSingleSupport,this.timers.single);
    const walk=stand&&this.controller.sensors.metrics.alternations>=2;if(walk)m.walkDistance+=travel;
    this.certify('walk',walk&&m.walkDistance>.2,dt,time,2,context);
    this.last={p:s.p,parts:s.parts,stand,limbs:Object.fromEntries(['Lpalm','Rpalm','Lfoot','Rfoot'].map(n=>[n,this.pos(d,n)]))};
  }
  established(key){return this.data.episodes[key].count>=2;}
  candidates(d,target){
    const s=this.current||this.support(d),o=this.controller.sense(d),tasks=['recover','explore','rest'];
    if(o.standing&&s.feet===2)tasks.push('balance');
    if(this.established('stand')&&this.data.maxStanding>=5&&o.standing)tasks.push('wander','foot');
    // Floor exploration is allowed when another support can bear the body and a hand can reach.
    if((s.arms+s.legs>=3||s.trunk&&s.arms+s.legs>=1&&s.error<.08||o.standing)&&s.h[2]>.2&&target.hand<.38&&o.speed<.5)tasks.push('hand');
    if(tasks.includes('hand')&&this.established('reach'))tasks.push('push','grasp');
    if(tasks.includes('grasp')&&this.established('grip'))tasks.push('lift');
    return tasks;
  }
  intervene(time){this.excludedUntil=time+1;this.last=null;this.origin=null;this.rollOrigin=null;this.active={};for(const k of Object.keys(this.timers))this.timers[k]=0;}
  state(){return structuredClone(Object.fromEntries(['data','timers','active','offTimers','wasUpright','last','origin','lastSupport','supportChanges','walkOrigin','lastWeight','rollOrigin','excludedUntil','current'].map(k=>[k,this[k]])));}
  restore(s){for(const k of Object.keys(this.state()))if(Object.hasOwn(s,k))this[k]=structuredClone(s[k]);}
  dispose(){this.force.delete();}
}
