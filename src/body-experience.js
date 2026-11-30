import {clamp} from './controller.js';
export const OBJECTS=['ball','block','small_block'];
const distance=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]));
export class BodyExperience {
  constructor(mj,model,recovery){
    this.mj=mj;this.model=model;this.recovery=recovery;this.force=new mj.DoubleBuffer(6);
    this.body=Object.fromEntries(['pelvis','head','Lpalm','Rpalm','Lfinger','Rfinger','Lthumb','Rthumb','Lfoot','Rfoot',...OBJECTS].map(n=>[n,mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY.value,n)]));
    this.objectDof=OBJECTS.map(n=>model.jnt_dofadr[model.body_jntadr[this.body[n]]]);
    this.jointDof=recovery.joints.map(j=>model.jnt_dofadr[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT.value,j.name)]);
    this.reset();
  }
  reset(){this.metrics={seconds:0,standingSeconds:0,uprightTravel:0,footPlacements:0,alternations:0,handContactSeconds:0,footContactSeconds:0,objectTravel:[0,0,0],contactTravel:[0,0,0],footImpulses:[0,0,0],handImpulses:[0,0,0],kickCandidates:0,pushCandidates:0,holdEpisodes:0,maxGripSeconds:0,maxHoldSeconds:0,maxLift:0,events:[]};this.last=null;this.groundFeet=[false,false];this.lifted=[false,false];this.touchXY=[null,null];this.lastFoot=null;this.gripSeconds=0;this.holdSeconds=0;this.gripTimes=[0,0,0];this.holdTimes=[0,0,0];this.contactHistory=OBJECTS.map(()=>({foot:-100,hand:-100,start:null,noted:false}));this.externalUntil=0;this.contacts={hand:0,foot:0,floorFeet:0,floorHands:0,grip:false,held:false,force:0};}
  pos(d,n){return Array.from(d.xpos.slice(this.body[n]*3,this.body[n]*3+3));}
  scan(d){
    const result={hand:0,foot:0,floorFeet:0,floorHands:0,grip:false,held:false,force:0,objects:OBJECTS.map(()=>({hand:0,foot:0,handForce:0,footForce:0,floor:false,supported:false,fingers:{L:[],R:[]}})),feet:[false,false]};
    const v=d.contact;
    try{for(let i=0;i<d.ncon;i++){
      const c=v.get(i);try{
        const g=Array.from(c.geom),b=g.map(g=>this.model.geom_bodyid[g]);
        for(let k=0;k<OBJECTS.length;k++)if(b.includes(this.body[OBJECTS[k]])&&c.dist<=0){const other=b.find(id=>id!==this.body[OBJECTS[k]]),name=Object.keys(this.body).find(n=>this.body[n]===other)||'';if(!/palm|finger|thumb/.test(name))result.objects[k].supported=true;if(g.includes(this.recovery.floor))result.objects[k].floor=true;}
        this.mj.mj_contactForce(this.model,d,i,this.force);const f=this.force.GetView(),magnitude=Math.hypot(f[0],f[1],f[2]);if(magnitude<.02)continue;result.force+=magnitude;
        if(g.includes(this.recovery.floor)){
          for(let side=0;side<2;side++){const p=side===0?'L':'R';if(b.includes(this.body[p+'foot'])){result.feet[side]=true;}if(b.includes(this.body[p+'palm']))result.floorHands++;}
        }
        for(let k=0;k<OBJECTS.length;k++){
          if(!b.includes(this.body[OBJECTS[k]]))continue;const o=result.objects[k];if(g.includes(this.recovery.floor))o.floor=true;
          const other=b.find(id=>id!==this.body[OBJECTS[k]]),name=Object.keys(this.body).find(n=>this.body[n]===other)||'';
          if(/foot/.test(name)){o.foot++;o.footForce+=magnitude;result.foot++;}
          if(/palm|finger|thumb/.test(name)){o.hand++;o.handForce+=magnitude;result.hand++;}
          if(/finger|thumb/.test(name)){const center=this.pos(d,OBJECTS[k]),direction=Array.from(c.pos,(x,j)=>x-center[j]);o.fingers[name[0]].push({name,direction});}
        }
      }finally{c.delete();}
    }}finally{v.delete();}
    result.floorFeet=result.feet.filter(Boolean).length;
    for(const o of result.objects){o.grip=Object.values(o.fingers).some(points=>points.some(a=>points.some(b=>a.name!==b.name&&a.direction.reduce((s,x,i)=>s+x*b.direction[i],0)<-.2*Math.hypot(...a.direction)*Math.hypot(...b.direction))));o.held=o.grip&&!o.supported;}
    result.grip=result.objects.some(o=>o.grip);result.held=result.objects.some(o=>o.held);return result;
  }
  features(d){
    const p=this.pos(d,'pelvis'),relative=n=>this.pos(d,n).map((v,i)=>clamp((v-p[i])/2,-1,1));
    return [...this.recovery.context(d),clamp(p[0]/3,-1,1),clamp(p[1]/3,-1,1),...['Lpalm','Rpalm','Lfoot','Rfoot',...OBJECTS].flatMap(relative),...this.jointDof.map(a=>clamp(d.qvel[a]/6,-1,1)),...this.objectDof.flatMap(a=>Array.from(d.qvel.slice(a,a+3),v=>clamp(v/3,-1,1))),Math.min(1,this.contacts.hand/3),Math.min(1,this.contacts.foot/3),this.contacts.floorFeet/2,this.contacts.floorHands/2];
  }
  observe(d,dt){
    const r=this.recovery.sense(d),contacts=this.scan(d),objects=OBJECTS.map(n=>this.pos(d,n)),palms=['Lpalm','Rpalm'].map(n=>this.pos(d,n)),feet=['Lfoot','Rfoot'].map(n=>this.pos(d,n)),m=this.metrics;
    // External changes cannot certify contact, grasp, hold, gait or learning.
    // Keep fresh sensors for control, but start measurement history after quarantine.
    if(d.time<this.externalUntil){this.contacts=contacts;this.last=null;this.groundFeet=[false,false];this.lifted=[false,false];this.touchXY=[null,null];this.lastFoot=null;this.gripTimes=[0,0,0];this.holdTimes=[0,0,0];this.gripSeconds=0;this.holdSeconds=0;return this.features(d);}
    const upright=r.p[2]>.65&&r.h[2]>1.1&&r.u>.65&&contacts.floorFeet>0;
    m.seconds+=dt;if(upright)m.standingSeconds+=dt;
    if(this.last){
      if(upright)m.uprightTravel+=Math.hypot(r.p[0]-this.last.root[0],r.p[1]-this.last.root[1]);
      for(let i=0;i<2;i++){
        if(!contacts.feet[i]&&feet[i][2]>.16)this.lifted[i]=true;
        if(contacts.feet[i]&&!this.groundFeet[i]){if(this.lifted[i]&&upright&&this.touchXY[i]&&Math.hypot(feet[i][0]-this.touchXY[i][0],feet[i][1]-this.touchXY[i][1])>.04){m.footPlacements++;if(this.lastFoot!==null&&this.lastFoot!==i)m.alternations++;this.lastFoot=i;}this.touchXY[i]=feet[i].slice(0,2);this.lifted[i]=false;}
      }
      for(let k=0;k<OBJECTS.length;k++){
        const pos=objects[k],o=contacts.objects[k],h=this.contactHistory[k],movement=distance(pos,this.last.objects[k]);
        m.objectTravel[k]+=movement;
        if(d.time>=this.externalUntil){
          if(o.foot){if(d.time-h.foot>1){h.start=pos.slice();h.noted=false;}h.foot=d.time;m.footImpulses[k]+=o.footForce*dt;}
          if(o.hand){if(d.time-h.hand>1){h.start=pos.slice();h.noted=false;}h.hand=d.time;m.handImpulses[k]+=o.handForce*dt;}
          if(d.time-Math.max(h.foot,h.hand)<.6)m.contactTravel[k]+=movement;
          const velocity=Math.hypot((pos[0]-this.last.objects[k][0])/dt,(pos[1]-this.last.objects[k][1])/dt);
          if(!h.noted&&h.start&&Math.hypot(pos[0]-h.start[0],pos[1]-h.start[1])>.05&&velocity>.15){
            if(d.time-h.foot<.6&&d.time-h.hand>.6){m.kickCandidates++;this.event(d.time,'foot-impulse-and-motion',k);h.noted=true;}
            else if(d.time-h.hand<.6){m.pushCandidates++;this.event(d.time,'hand-impulse-and-motion',k);h.noted=true;}
          }
        }
      }
      for(let k=0;k<OBJECTS.length;k++){
        const p=objects[k],lifted=p[2]-[.09,.075,.035][k]>.08&&contacts.objects[k].held&&palms.some((palm,side)=>distance(p,palm)<.2&&distance(p.map((v,i)=>v-this.last.objects[k][i]),palm.map((v,i)=>v-this.last.palms[side][i]))/dt<.3),prior=this.holdTimes[k];
        this.gripTimes[k]=contacts.objects[k].grip?this.gripTimes[k]+dt:0;this.holdTimes[k]=lifted?this.holdTimes[k]+dt:0;
        if(this.holdTimes[k]>=.5&&prior<.5){m.holdEpisodes++;this.event(d.time,'opposed-grip-lift-hold',k);}if(lifted)m.maxLift=Math.max(m.maxLift,p[2]-[.09,.075,.035][k]);
      }
      this.gripSeconds=Math.max(...this.gripTimes);this.holdSeconds=Math.max(...this.holdTimes);m.maxGripSeconds=Math.max(m.maxGripSeconds,this.gripSeconds);m.maxHoldSeconds=Math.max(m.maxHoldSeconds,this.holdSeconds);
    }
    if(contacts.hand)m.handContactSeconds+=dt;if(contacts.foot)m.footContactSeconds+=dt;
    this.contacts=contacts;this.groundFeet=contacts.feet.slice();this.last={root:r.p,objects,palms};return this.features(d);
  }
  event(time,type,object){this.metrics.events.push({time,type,object});if(this.metrics.events.length>80)this.metrics.events.shift();}
  intervene(time){this.externalUntil=time+1;this.last=null;this.gripSeconds=0;this.holdSeconds=0;this.gripTimes=[0,0,0];this.holdTimes=[0,0,0];this.contactHistory=OBJECTS.map(()=>({foot:-100,hand:-100,start:null,noted:false}));}
  state(){return structuredClone({metrics:this.metrics,last:this.last,groundFeet:this.groundFeet,lifted:this.lifted,touchXY:this.touchXY,lastFoot:this.lastFoot,gripSeconds:this.gripSeconds,holdSeconds:this.holdSeconds,gripTimes:this.gripTimes,holdTimes:this.holdTimes,contactHistory:this.contactHistory,externalUntil:this.externalUntil,contacts:this.contacts});}
  restore(s){for(const k of Object.keys(this.state()))this[k]=structuredClone(s[k]);}
  dispose(){this.force.delete();}
}
