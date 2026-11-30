import {RNG,clamp} from './controller.js';

// Receding-horizon trajectory search. All rollouts use a separate MjData;
// they never set the live body's pose or apply a root force.
export class Recovery {
  constructor(mj,model,joints,seed=42){
    this.mj=mj;this.model=model;this.joints=joints;this.rng=new RNG(seed);
    this.scratch=new mj.MjData(model);this.spec=mj.mjtState.mjSTATE_INTEGRATION.value;
    this.buffer=new mj.DoubleBuffer(mj.mj_stateSize(model,this.spec));
    this.ids=Object.fromEntries(['pelvis','torso','head','Lpalm','Rpalm','Lfoot','Rfoot'].map(n=>[n,mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY.value,n)]));
    this.floor=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM.value,'floor');
    this.qadr=joints.map(j=>model.jnt_qposadr[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT.value,j.name)]);
    this.limits=joints.map(j=>{const k=mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT.value,j.name);return Array.from(model.jnt_range.slice(k*2,k*2+2));});
    this.duration=1.2;this.execute=.3;this.population=20;this.rounds=2;
    this.memory=[];this.records=[];this.trials=0;this.reuses=0;this.predictions=0;this.standingSeconds=0;this.bestStandingSeconds=0;this.recoveries=0;this.peakPelvis=0;this.peakHead=0;this.hadFallen=false;this.lastReward=0;this.mode='予測探索';this.previous=null;this.plan=null;this.elapsed=0;this.pending=null;this.invalid=false;
  }
  sense(d){
    const pos=n=>Array.from(d.xpos.slice(this.ids[n]*3,this.ids[n]*3+3));
    const p=pos('pelvis'),h=pos('head'),t=pos('torso'),l=pos('Lfoot'),r=pos('Rfoot');
    const m=d.xmat.slice(this.ids.pelvis*9,this.ids.pelvis*9+9),u=m[8];
    const speed=d.qvel[0]**2+d.qvel[1]**2+d.qvel[2]**2;
    const balance=Math.hypot(p[0]-(l[0]+r[0])/2,p[1]-(l[1]+r[1])/2);
    const feet=l[2]<.14&&r[2]<.14;
    return {p,h,t,l,r,u,forward:m[6],speed,balance,feet,standing:p[2]>.75&&h[2]>1.25&&u>.75&&feet&&balance<.25&&speed<.4};
  }
  score(d){
    const o=this.sense(d);
    // Dense intermediate progress: head/trunk lift remains valuable before standing.
    // Upright reward is height-gated, so rolling onto one's side isn't mistaken for standing.
    return 1.3*clamp(o.p[2],0,1.05)+1.6*clamp(o.h[2],0,1.65)+.5*clamp(o.t[2],0,1.3)
      +.55*clamp(o.u,0,1)*clamp(o.p[2]/.8,0,1)
      +.25*(o.feet?1:0)*clamp(o.p[2]/.8,0,1)
      -.9*clamp(o.balance,0,1)*clamp(o.h[2]/.7,0,1)-.09*Math.min(o.speed,8)
      -.015*Math.min(20,d.qvel[3]**2+d.qvel[4]**2+d.qvel[5]**2);
  }
  context(d){const o=this.sense(d);return [o.p[2],o.h[2],o.u,o.forward,...this.qadr.map(i=>d.qpos[i]/2),...Array.from(d.qvel.slice(0,6),v=>clamp(v,-3,3)/3)];}
  distance(a,b){return a.reduce((s,v,i)=>s+(v-b[i])**2,0)/a.length;}
  control(plan,time){
    const f=clamp(time/this.duration,0,.999999)*3,k=Math.floor(f),a=f-k;
    const from=k===0?plan.start:plan.knots[k-1],to=plan.knots[k];
    return to.map((v,i)=>from[i]+(v-from[i])*a);
  }
  mutate(base,scale,global=false){
    const knots=base.knots.map(row=>row.slice());
    for(let k=0;k<3;k++)for(let i=0;i<this.joints.length;i++){
      const name=this.joints[i].name,lim=this.limits[i];
      let delta=this.rng.signed()*scale*(lim[1]-lim[0]);
      if(/finger|thumb/.test(name))delta*=this.fingerScale??.2;
      else if(/neck|wrist/.test(name))delta*=.2;
      if(name[0]==='R'&&this.rng.next()<(this.symmetry??.8)){const j=this.joints.findIndex(v=>v.name==='L'+name.slice(1));const sign=/roll|yaw/.test(name)?-1:1;knots[k][i]=clamp(knots[k][j]*sign+this.rng.signed()*.06,...lim);}
      else knots[k][i]=clamp((global?(lim[0]+lim[1])/2:base.knots[k][i])+delta,...lim);
    }
    return {start:base.start.slice(),knots};
  }
  begin(d){
    this.mj.mj_getState(this.model,d,this.buffer,this.spec);this.source=Array.from(this.buffer.GetView());
    this.initialContext=this.context(d);this.initialScore=this.score(d);
    const start=Array.from(d.ctrl),pose=this.qadr.map(i=>d.qpos[i]);
    let base={start,knots:Array.from({length:3},()=>pose.slice())};
    if(this.previous)base={start,knots:[this.control(this.previous,.7),this.control(this.previous,1.1),this.previous.knots[2].slice()]};
    this.best=null;this.round=0;this.index=0;this.candidates=[base,{start,knots:Array.from({length:3},()=>pose.slice())}];
    if(this.memoryEnabled!==false){
      const near=this.memory.filter(m=>this.memoryEligible(m)).map(m=>({m,d:this.distance(m.context,this.initialContext)})).filter(v=>v.d<.12).sort((a,b)=>(b.m.gain-b.d)-(a.m.gain-a.d)).slice(0,3);
      for(const {m} of near){this.candidates.push({start,knots:structuredClone(m.knots)});this.reuses++;}
      // Transfer only the physically executed prefix. Cross-task rewards are not comparable;
      // select by bodily similarity and let the current task's rollout evaluate the proposal.
      const transfer=this.memory.filter(m=>(m.task??'recover')!==(this.task??'recover')&&m.executedDuration===this.execute&&m.executed?.length===6)
        .map(m=>({m,d:this.distance(m.context,this.initialContext)})).filter(v=>v.d<.08).sort((a,b)=>a.d-b.d).slice(0,2);
      for(const {m} of transfer){this.candidates.push(this.transferPrefix(m,base));this.reuses++;}
    }
    while(this.candidates.length<this.population)this.candidates.push(this.mutate(base,this.explorationScale??.38,this.candidates.length>this.population*.65));
    this.pending=true;this.mode='予測探索';
  }
  evaluate(plan){
    const {mj,model,scratch:d}=this;mj.mj_setState(model,d,this.source,this.spec);d.xfrc_applied.fill(0);mj.mj_forward(model,d);
    let sum=0,count=0,tail=0,tailCount=0;
    const n=Math.round(this.duration/.005);
    for(let i=0;i<n;i++){
      if(i%10===0)d.ctrl.set(this.control(plan,i*.005));mj.mj_step(model,d);
      if(i%20===19){const s=this.score(d);if(!Number.isFinite(s))return -1e6;sum+=s;count++;if(i>n*.7){tail+=s;tailCount++;}}
    }
    this.predictions++;
    return .3*sum/count+.7*tail/tailCount;
  }
  searchOne(){
    if(!this.pending)return true;
    const plan=this.candidates[this.index++],score=this.evaluate(plan);
    if(!this.best||score>this.best.score)this.best={plan,score};
    if(this.index===this.candidates.length){
      this.round++;
      if(this.round===this.rounds){this.plan=this.best.plan;this.predicted=this.best.score;this.pending=null;this.elapsed=0;this.invalid=false;this.mode='選択した運動を実行';return true;}
      this.index=0;this.candidates=[this.best.plan];while(this.candidates.length<this.population)this.candidates.push(this.mutate(this.best.plan,this.refineScale??.12));
    }
    return false;
  }
  advance(d,dt){
    this.elapsed+=dt;const o=this.sense(d);this.peakPelvis=Math.max(this.peakPelvis,o.p[2]);this.peakHead=Math.max(this.peakHead,o.h[2]);
    if(o.p[2]<.4)this.hadFallen=true;
    const support=this.groundSupport(d);
    this.standingSeconds=o.standing&&support.feet===2?this.standingSeconds+dt:0;this.bestStandingSeconds=Math.max(this.bestStandingSeconds,this.standingSeconds);
    if(this.hadFallen&&this.standingSeconds>=2){this.recoveries++;this.hadFallen=false;}
    if(this.elapsed+1e-8<this.execute)return false;
    const reward=this.score(d),gain=reward-this.initialScore;
    if(!this.invalid){
      this.trials++;this.lastReward=reward;this.records.push({time:d.time,reward,predicted:this.predicted});if(this.records.length>180)this.records.shift();
      if(gain>.015){this.memory.push({context:this.initialContext.slice(),knots:structuredClone(this.plan.knots),executed:this.executedPrefix(),executedDuration:this.execute,gain,task:this.task??'recover',target:this.targetContext?.slice()??null});if(this.memory.length>128)this.memory.shift();}
    }
    this.previous=structuredClone(this.plan);this.plan=null;return true;
  }
  state(){return {rng:this.rng.s,memory:structuredClone(this.memory),records:structuredClone(this.records),trials:this.trials,reuses:this.reuses,predictions:this.predictions,standingSeconds:this.standingSeconds,bestStandingSeconds:this.bestStandingSeconds,recoveries:this.recoveries,peakPelvis:this.peakPelvis,peakHead:this.peakHead,hadFallen:this.hadFallen,lastReward:this.lastReward,previous:structuredClone(this.previous),plan:structuredClone(this.plan),elapsed:this.elapsed,initialContext:this.initialContext?.slice(),initialScore:this.initialScore,predicted:this.predicted??null,invalid:this.invalid};}
  restore(s){for(const k of Object.keys(this.state()))if(k!=='rng')this[k]=structuredClone(s[k]);this.rng=new RNG(s.rng);this.pending=null;this.mode=this.plan?'選択した運動を実行':'予測探索';}
  groundSupport(d){
    const names=new Set(),v=d.contact;
    try{for(let i=0;i<d.ncon;i++){const c=v.get(i);try{const g=Array.from(c.geom);if(g.includes(this.floor)){const other=this.model.geom_bodyid[g.find(x=>x!==this.floor)];for(const n of ['Lpalm','Rpalm','Lfoot','Rfoot'])if(other===this.ids[n])names.add(n);}}finally{c.delete();}}}finally{v.delete();}
    return {feet:['Lfoot','Rfoot'].filter(n=>names.has(n)).length,hands:['Lpalm','Rpalm'].filter(n=>names.has(n)).length};
  }
  transferPrefix(m,base){
    // The original controller linearly interpolated its first knot over 0.4s;
    // stored samples cover 0..0.25s. Reconstruct a local displacement, not the
    // unexecuted later knots. The rest of the plan stays the current-task base.
    const knots=structuredClone(base.knots),first=m.executed[0],last=m.executed[5];
    knots[0]=base.start.map((v,i)=>clamp(v+(last[i]-first[i])*(this.duration/3)/.25,...this.limits[i]));
    return {start:base.start.slice(),knots};
  }
  memoryEligible(m){return (m.task??'recover')===(this.task??'recover');}
  executedPrefix(){return [0,.05,.1,.15,.2,.25].map(t=>this.control(this.plan,t));}
  dispose(){this.scratch.delete();this.buffer.delete();}
}
