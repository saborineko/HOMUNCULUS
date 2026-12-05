import {Recovery} from './recovery.js?v=10';
import {RNG,clamp} from './controller.js';
import {BodyExperience,OBJECTS} from './body-experience.js?v=10';
import {MLP,MotorArchive,Interests,ACTIVITIES} from './learning.js?v=10';
import {BodyDevelopment} from './body-development.js';
export {ACTIVITIES};
const mse=(a,b)=>a.reduce((s,v,i)=>s+(v-b[i])**2,0)/a.length;

export class Development extends Recovery {
  constructor(mj,model,joints,seed=42,options={}){
    super(mj,model,joints,seed);
    this.options={archive:true,neural:true,autonomy:true,composition:true,fast:true,learning:true,...options};
    this.sensors=new BodyExperience(mj,model,this);this.archive=new MotorArchive();this.interests=new Interests(seed+43);
    const d=this.scratch;mj.mj_forward(model,d);const dim=this.sensors.features(d).length;
    this.policy=new MLP(dim+Object.keys(ACTIVITIES).length+3,32,joints.length,seed+211);
    this.world=new MLP(dim+joints.length,32,dim,seed+97);
    this.task='recover';this.targetObject=0;this.targetPoint=[0,0];this.targetContext=null;this.activitySince=0;this.nextDecision=6;this.episodeBest=null;this.stagnation=0;
    this.currentFeature=null;this.segmentFeature=null;this.segmentObjects=null;this.applied=[];this.replay=[];this.replayRng=new RNG(seed+311);
    this.controlMode='teacher';this.activeSkillId=null;this.predecessor=null;this.predictionError=0;this.policyError=1;this.novelty=1;
    this.counts={teacherSegments:0,skillSegments:0,neuralSegments:0,neuralSteps:0,compositionProposals:0,transferProposals:0,directFailures:0,decisions:0};
    this.lifetimeSeconds=0;this.events=[];this.lastDecision=null;this.activityOutcomes=[];
    this.composites=[];this.pendingComposition=null;
    this.body=new BodyDevelopment(mj,model,this);this.foundation=true;this.strategy=0;this.strategySince=0;this.strategyEvents=[];this.segmentTransitions=[];this.segmentExcluded=false;
    this.balanceTarget=null;this.balanceDwell=0;this.balanceProbes=[];
  }
  attach(d){if(!this.currentFeature){this.sensors.contacts=this.sensors.scan(d);this.currentFeature=this.sensors.features(d);this.activitySince=d.time;this.nextDecision=d.time+6;this.targetPoint=this.sensors.pos(d,'pelvis').slice(0,2);}}
  policyInput(features=this.currentFeature){return [...features,...Object.keys(ACTIVITIES).map(k=>k===this.task?1:0),...OBJECTS.map((_,i)=>i===this.targetObject?1:0)];}
  target(d){
    const o=this.sense(d),object=this.sensors.pos(d,OBJECTS[this.targetObject]);
    const palms=['Lpalm','Rpalm'].map(n=>this.sensors.pos(d,n)),feet=['Lfoot','Rfoot'].map(n=>this.sensors.pos(d,n));
    return {object,distance:Math.hypot(object[0]-o.p[0],object[1]-o.p[1]),hand:Math.min(...palms.map(p=>Math.hypot(...p.map((v,i)=>v-object[i])))),foot:Math.min(...feet.map(p=>Math.hypot(...p.map((v,i)=>v-object[i])))),context:object.map((v,i)=>clamp(v-o.p[i],-2,2))};
  }
  score(d){
    const base=super.score(d);if(this.task==='recover'||this.foundation&&this.task==='explore'){
      if(!this.foundation||this.strategy===0)return base;
      const o=this.sense(d),s=this.body.support(d,false);
      if(this.strategy%4===1)return base+.45*s.arms*clamp((o.h[2]-.12)/.15,0,1)+.3*s.legs+.5*(s.clear?1:0)-.5*Math.min(s.error,.5);
      if(this.strategy%4===2){const travel=this.body.data.maxQuadruped>=1&&s.clear&&s.arms+s.legs>=3?clamp((o.p[0]-(this.segmentFeature?.[37]??0)*3)*Math.cos(this.strategy)+(o.p[1]-(this.segmentFeature?.[38]??0)*3)*Math.sin(this.strategy),-.2,.2):0;return .65*base+.8*s.arms+.6*s.legs+1.4*(s.clear?1:0)-Math.min(s.error,.6)-.15*Math.min(o.speed,4)+2*travel;}
      return .8*base+.8*Math.abs(o.forward-(this.rollStart??o.forward))+1.2*clamp(o.h[2]-.1,0,.7)+.25*s.arms;
    }
    const o=this.sense(d),posture=clamp((o.p[2]-.4)/.4,0,1)*clamp((o.h[2]-.8)/.5,0,1)*clamp(o.u,0,1);
    if(this.task==='balance'||this.task==='rest'){
      if(this.foundation&&this.task==='balance'&&this.balanceTarget){const s=this.body.support(d,false),error=Math.hypot(s.com[0]-this.balanceTarget[0],s.com[1]-this.balanceTarget[1]);return base-3*Math.min(error,.5)-.15*Math.min(o.speed,4)+(this.body.data.weightTransfers>=3&&s.feet===1&&s.arms===0&&s.error<.08&&o.p[2]>.75?.35:0);}
      return base-.02*Math.min(10,o.speed);
    }
    if(this.task==='wander'){const dist=Math.hypot(o.p[0]-this.targetPoint[0],o.p[1]-this.targetPoint[1]);return .8*base+2*posture*Math.exp(-dist);}
    const t=this.target(d),reach=2.4*Math.exp(-4*t.hand);
    if(this.task==='foot')return .8*base+posture*(2.6*Math.exp(-1.1*t.distance)+1.5*Math.exp(-3*t.foot));
    const protection=.35*base+.7*clamp(o.h[2]/.7,0,1)+.3*clamp(o.u,0,1);
    const source=this.segmentObjects?.[this.targetObject]||t.object;
    if(this.task==='push')return protection+reach+1.5*Math.min(.4,Math.hypot(t.object[0]-source[0],t.object[1]-source[1]))*Math.exp(-3*t.hand);
    if(this.task==='grasp'||this.task==='lift'){
      const sides=['L','R'].map(side=>{
        const finger=this.sensors.pos(d,side+'finger'),thumb=this.sensors.pos(d,side+'thumb');
        return Math.exp(-7*(Math.hypot(...finger.map((v,i)=>v-t.object[i]))+Math.hypot(...thumb.map((v,i)=>v-t.object[i]))));
      });
      const lift=this.task==='lift'?2*clamp(t.object[2]-[.09,.075,.035][this.targetObject],0,.5)*Math.exp(-3*t.hand):0;
      return protection+reach+1.2*Math.max(...sides)+lift;
    }
    if(this.task==='explore')return protection+.4*Math.min(1,Math.hypot(d.qvel[0],d.qvel[1]));
    return protection+reach;
  }
  control(plan,time){
    if(!plan.samples)return super.control(plan,time);
    const stored=plan.samples[Math.min(plan.samples.length-1,Math.floor((time+1e-8)/.05))];
    if(plan.source!=='neural')return stored.slice();
    const predicted=this.policy.predict(this.policyInput());
    if(mse(predicted,stored.map(v=>v/2.5))>.004)return stored.slice();
    return stored.map((v,i)=>clamp(v+.25*clamp(predicted[i]*2.5-v,-.12,.12),...this.limits[i]));
  }
  executedPrefix(){return this.applied.length===6?structuredClone(this.applied):super.executedPrefix();}
  samplePlan(samples,source='proposal',anchor=null){const last=samples.at(-1);return {start:samples[0].slice(),knots:[last.slice(),last.slice(),last.slice()],samples:structuredClone(samples),source,anchor};}
  evaluate(plan){this.predictionSteps=(this.predictionSteps||0)+Math.round(this.duration/.005);return super.evaluate(plan);}
  mutate(base,scale,global=false){
    if(!this.foundation||this.strategy===0||this.rng.next()<.3)return super.mutate(base,scale,global);
    // Correlated joint-group perturbations, not stored poses or gait phases.
    // Failed bodily exploration can try one limb without disturbing every support.
    const group=['Larm','Rarm','Lleg','Rleg','axis'][Math.floor(this.rng.next()*5)];
    const knots=base.knots.map(k=>k.slice());
    for(let i=0;i<this.joints.length;i++){
      const name=this.joints[i].name,part=/shoulder|elbow|wrist/.test(name)?name[0]+'arm':/hip|knee|ankle/.test(name)?name[0]+'leg':'axis';
      if(part!==group||/finger|thumb|neck/.test(name))continue;
      const delta=this.rng.signed()*scale*(this.limits[i][1]-this.limits[i][0]);
      for(let k=0;k<3;k++)knots[k][i]=clamp((global?(this.limits[i][0]+this.limits[i][1])/2:base.knots[k][i])+delta*(.7+.15*k),...this.limits[i]);
    }
    return {start:base.start.slice(),knots};
  }
  begin(d){
    this.attach(d);this.memoryEnabled=this.options.archive;this.elapsed=0;this.invalid=false;
    if(this.foundation&&!this.body.candidates(d,this.target(d)).includes(this.task)){this.task='recover';this.previous=null;}
    if(this.foundation&&this.task==='balance'&&this.standingSeconds>=8){
      const s=this.body.current||this.body.support(d);
      if(!this.balanceTarget||this.balanceDwell>=.5){const center=s.com;this.balanceTarget=[0,1].map(k=>{const lo=Math.min(...s.points.map(p=>p[k]))+.025,hi=Math.max(...s.points.map(p=>p[k]))-.025;return lo<hi?clamp(center[k]+this.rng.signed()*(k===0?.025:.04),lo,hi):center[k];});this.balanceDwell=0;this.balanceProbes.push({time:d.time,target:this.balanceTarget.slice()});if(this.balanceProbes.length>80)this.balanceProbes.shift();}
    }else if(this.task!=='balance'){this.balanceTarget=null;this.balanceDwell=0;}
    this.segmentFeature=this.currentFeature.slice();this.segmentObjects=OBJECTS.map(n=>this.sensors.pos(d,n));this.applied=[];
    this.segmentTransitions=[];this.segmentExcluded=d.time<this.sensors.externalUntil;
    if(this.foundation){this.symmetry=this.strategy===0?.8:this.strategy%2?.15:.4;this.explorationScale=this.strategy===0?.38:this.strategy%3===1?.25:.55;this.refineScale=this.strategy===0?.12:.16;this.duration=this.searchProbe?.horizon??(this.strategy===0?1.2:this.strategy%4===3?2.4:this.strategy%4===2?.6:1.2);this.execute=this.searchProbe?.execution??.3;this.population=Math.round(80*this.execute/this.duration);if(this.searchProbe?.symmetry!==undefined)this.symmetry=this.searchProbe.symmetry;this.fingerScale=this.searchProbe?.fingers??.2;}
    if(this.balanceTarget&&!this.searchProbe)this.symmetry=.15;
    this.targetContext=this.target(d).context;this.initialContext=this.context(d);this.initialScore=this.score(d);this.activeSkillId=null;
    const trusted=this.options.archive&&this.options.fast?this.archive.trusted(this.currentFeature,this.task):null;
    const recoverProgress=trusted&&trusted.to[0]>trusted.from[0]+.025&&trusted.to[1]>trusted.from[1]+.025;
    if(trusted&&this.predictionError<.06&&this.sense(d).speed<2&&(this.task!=='recover'||recoverProgress)){
      const learned=this.options.neural&&this.policy.samples>=24&&this.policyError<.0003&&mse(this.policy.predict(this.policyInput()),trusted.samples[0].map(v=>v/2.5))<.0002;
      this.plan=this.samplePlan(trusted.samples,learned?'neural':'skill',trusted.id);this.plan.direct=true;this.activeSkillId=trusted.id;trusted.uses++;
      this.pending=null;this.elapsed=0;this.invalid=false;this.controlMode=this.plan.source;this.mode=learned?'神経出力と再現記憶で実行':'再現を確認した運動を実行';return;
    }
    this.controlMode='teacher';super.begin(d);this.mode='物理予測で探索';
    const proposals=[];
    if(this.options.archive){
      const near=this.archive.near(this.currentFeature).filter(({e})=>e.failures===0).slice(0,3);
      for(const {e} of near){proposals.push(this.samplePlan(e.samples,'proposal',e.id));if(e.task!==this.task){this.counts.transferProposals++;}}
      if(this.options.composition)for(const {e} of near.slice(0,2)){
        const next=this.archive.near(e.to).find(v=>v.e.id!==e.id&&v.d<.012)?.e;
        if(next){const plan=this.samplePlan([...e.samples,...next.samples],'composition',e.id);plan.continuation=next.id;proposals.push(plan);this.counts.compositionProposals++;}
      }
      if(this.options.composition)for(const m of this.composites.filter(m=>this.archive.distance(m.from,this.currentFeature)<.012).slice(-2))proposals.push(this.samplePlan(m.samples,'composition-replay'));
    }
    if(this.options.neural&&this.policy.samples>120&&this.policyError<.015){const target=this.policy.predict(this.policyInput()).map((v,i)=>clamp(v*2.5,...this.limits[i]));proposals.push(this.samplePlan(Array.from({length:6},()=>target.slice()),'neural-proposal'));}
    proposals.slice(0,6).forEach((p,i)=>this.candidates[this.candidates.length-1-i]=p);
  }
  select(d,reason){
    const o=this.sense(d),stalled=this.stagnation>=6;
    const allowed=this.foundation?this.body.candidates(d,this.target(d)):null;
    const support=this.body.current||this.body.support(d);
    if(this.foundation&&stalled&&!o.standing&&['recover','explore'].includes(this.task)){const desired=o.h[2]<.2?3:support.clear&&support.arms+support.legs>=3?2:support.arms===0?1:(this.strategy+1)%4;this.strategy++;while(this.strategy%4!==desired)this.strategy++;this.strategySince=d.time;this.rollStart=o.forward;this.previous=null;this.stagnation=0;this.episodeBest=null;this.strategyEvents.push({time:d.time,strategy:this.strategy,reason:'支持・頭の接地・停滞から基礎探索方法を変更'});if(this.strategyEvents.length>80)this.strategyEvents.shift();}
    const bodyReady=this.body.established('stand')&&o.standing||this.body.established('crawl')&&support.clear&&support.arms+support.legs>=2||this.body.established('quadruped')&&support.clear&&support.arms+support.legs>=3;
    // Before independently repeated stable support, stay with bodily learning.
    // Stagnation changes search distribution/support objective, never unlocks lift.
    if(this.foundation&&!bodyReady&&this.interests.energy>.2){
      const task=o.standing?'balance':'recover';if(this.task!==task){const from=this.task;this.task=task;this.events.push({time:d.time,from,to:task,reason:'実際の支持状態に対応',candidates:[]});if(this.events.length>80)this.events.shift();this.counts.decisions++;}
      this.lastDecision={time:d.time,from:this.task,to:this.task,reason:'基礎身体能力を実測・探索を継続',candidates:allowed.map(task=>({task,score:0,novelty:0,learningProgress:0,experience:this.interests.stats[task].visits}))};this.nextDecision=d.time+3;return;
    }
    const choice=this.interests.choose({standing:o.p[2]>.65&&o.h[2]>1.1&&o.u>.65,seated:o.h[2]>.4&&o.p[2]<.55,unsafe:o.h[2]<.18||o.speed>2,time:d.time,current:this.task,stalled,enabled:this.options.autonomy,allowed});
    if(choice.task===this.task&&!stalled){this.nextDecision=d.time+3;return;}
    if(stalled){this.interests.stats[this.task].failures++;this.interests.stats[this.task].cooldown=d.time+8;}
    const from=this.task;this.task=choice.task;this.targetObject=Math.floor(this.interests.rng.next()*OBJECTS.length);
    const p=o.p;this.targetPoint=[clamp(p[0]+this.interests.rng.signed()*.9,-2,2),clamp(p[1]+this.interests.rng.signed()*.9,-2,2)];
    this.activitySince=d.time;this.nextDecision=d.time+(this.task==='rest'?3:6);this.episodeBest=null;this.stagnation=0;this.previous=null;
    this.lastDecision={time:d.time,from,to:this.task,target:this.targetObject,reason:reason+' / '+choice.reason,candidates:choice.candidates};
    this.interests.record(this.lastDecision);this.events.push(this.lastDecision);if(this.events.length>80)this.events.shift();this.counts.decisions++;
  }
  advance(d,dt){
    this.attach(d);const before=this.currentFeature.slice(),action=Array.from(d.ctrl),policyInput=this.policyInput(before);
    this.applied.push(action);const next=this.sensors.observe(d,dt);this.currentFeature=next;this.lifetimeSeconds+=dt;
    this.body.observe(d,dt,this.sensors.externalUntil);this.segmentExcluded||=d.time<this.sensors.externalUntil;
    if(this.balanceTarget){const s=this.body.current;this.balanceDwell=this.standingSeconds>0&&Math.hypot(s.com[0]-this.balanceTarget[0],s.com[1]-this.balanceTarget[1])<.025?this.balanceDwell+dt:0;}
    if(this.plan?.source==='neural'&&mse(action,this.plan.samples[Math.min(5,this.applied.length-1)])>1e-12)this.counts.neuralSteps++;
    const normalized=action.map(v=>v/2.5),delta=next.map((v,i)=>clamp((v-before[i])*3,-1,1));
    if(this.options.neural&&!this.segmentExcluded){
      this.predictionError=.9*this.predictionError+.1*mse(this.world.predict([...before,...normalized]),delta);
      const actionError=mse(this.policy.predict(policyInput),normalized);this.policyError=this.policy.samples===0?actionError:.97*this.policyError+.03*actionError;
      if(this.options.learning)this.segmentTransitions.push({x:policyInput,y:normalized,world:[...before,...normalized],delta});
    }
    const o=this.sense(d),safe=Number.isFinite(o.speed)&&o.speed<15&&o.h[2]>.09&&!(this.segmentFeature?.[0]>.7&&(o.p[2]<.6||o.h[2]<1||o.u<.5));
    if(!safe||this.segmentExcluded)this.invalid=true;
    const balanceRisk=this.segmentFeature?.[0]>.7&&(o.h[2]<this.segmentFeature[1]-.04||o.u<.85||Math.hypot(...Array.from(d.qvel.slice(3,6)))>.6||this.body.current.error>.03);
    const interrupted=this.plan?.direct&&(!safe||balanceRisk||this.archive.distance(this.segmentFeature,next)>.18),normalDuration=this.execute;
    if(interrupted){this.invalid=true;this.counts.directFailures++;this.execute=this.elapsed+dt;}
    const source=this.plan?.source||'teacher',anchorId=this.activeSkillId??this.plan?.anchor,anchor=anchorId?this.archive.entries.find(e=>e.id===anchorId):null,continuation=this.plan?.continuation;
    const ended=super.advance(d,dt),executedDuration=this.execute;this.execute=normalDuration;
    if(!ended)return false;
    const gain=this.score(d)-this.initialScore,effort=this.applied.flat().reduce((s,v)=>s+v*v,0)/(this.applied.length*this.joints.length);
    const eligible=safe&&!this.invalid&&!this.segmentExcluded&&this.applied.length===6;
    if(eligible&&this.options.learning&&this.options.neural)for(const item of this.segmentTransitions){this.world.train(item.world,item.delta);this.policy.train(item.x,item.y);this.replay.push(item);if(this.replay.length>128)this.replay.shift();const sample=this.replay[Math.floor(this.replayRng.next()*this.replay.length)];this.policy.train(sample.x,sample.y);this.world.train(sample.world,sample.delta);}
    if(!safe)this.interests.stats[this.task].failures++;
    if(eligible&&this.options.learning&&this.options.archive&&this.options.composition){
      const pending=this.pendingComposition,expected=pending?this.archive.entries.find(e=>e.id===pending.nextId):null;
      if(pending&&expected&&safe&&mse(this.applied.flat(),expected.samples.flat())<.003&&this.archive.distance(this.segmentFeature,expected.from)<.018){
        this.composites.push({from:pending.from,to:next.slice(),samples:[...pending.samples,...structuredClone(this.applied)],tasks:[pending.task,this.task],observed:true});if(this.composites.length>64)this.composites.shift();this.archive.compositions++;
      }
      this.pendingComposition=source==='composition'&&continuation?{from:this.segmentFeature.slice(),samples:structuredClone(this.applied),task:this.task,nextId:continuation}:null;
    }
    this.novelty=this.interests.novelty(next);
    if(this.options.learning&&!this.segmentExcluded){this.interests.update(this.task,eligible?gain:0,this.predictionError,effort,executedDuration,this.novelty);if(this.options.archive&&eligible){const e=this.archive.observe({from:this.segmentFeature,to:next,samples:this.applied,task:this.task,safe:true,gain,source,anchor,predecessor:this.predecessor});if(e)this.predecessor=e.id;}}
    if(!eligible)this.pendingComposition=null;
    this.counts[source==='neural'?'neuralSegments':source==='skill'?'skillSegments':'teacherSegments']++;
    if(this.invalid&&anchor){anchor.failures++;this.previous=null;}
    const value=this.task==='recover'?1.5*o.p[2]+o.h[2]:this.score(d);this.episodeBest??=value;
    if(value>this.episodeBest+.05){this.episodeBest=value;this.stagnation=0;}else this.stagnation+=this.execute;
    // Maintaining a real support state is an outcome, not a failure to increase a score.
    if(['balance','rest'].includes(this.task)&&this.standingSeconds>=2)this.stagnation=0;
    this.activityOutcomes.push({time:d.time,task:this.task,gain,error:this.predictionError,source,safe,status:this.segmentExcluded?'external':this.invalid?'interrupted':safe?'normal':'unsafe'});if(this.activityOutcomes.length>160)this.activityOutcomes.shift();
    const due=d.time>=this.nextDecision||this.stagnation>=6||!safe;
    // Keep an improving recovery long enough to measure standing; abandon stalled ones.
    if(interrupted||due&&!(this.task==='recover'&&this.stagnation<6&&this.standingSeconds>0&&this.standingSeconds<2))this.select(d,interrupted?'再現中の身体変化を検出・探索へ戻る':this.stagnation>=6?'実測の進展が止まったため再選択':'活動を評価して再選択');
    return true;
  }
  onIntervention(d){this.sensors.intervene(d.time);this.body.intervene(d.time);this.segmentExcluded=true;this.segmentTransitions=[];this.currentFeature=this.sensors.features(d);this.plan=null;this.pending=null;this.previous=null;this.applied=[];this.segmentFeature=null;this.segmentObjects=null;this.stagnation=0;this.episodeBest=null;this.nextDecision=d.time+3;}
  state(){return {...super.state(),bodyDevelopment:this.body.state(),balanceTarget:this.balanceTarget?.slice()??null,balanceDwell:this.balanceDwell,balanceProbes:structuredClone(this.balanceProbes),predictionSteps:this.predictionSteps??0,searchDuration:this.duration,searchPopulation:this.population,foundation:this.foundation,strategy:this.strategy,strategySince:this.strategySince,rollStart:this.rollStart??null,strategyEvents:structuredClone(this.strategyEvents),segmentTransitions:structuredClone(this.segmentTransitions),segmentExcluded:this.segmentExcluded,development:1,options:{...this.options},task:this.task,targetObject:this.targetObject,targetPoint:this.targetPoint.slice(),targetContext:this.targetContext?.slice()??null,activitySince:this.activitySince,nextDecision:this.nextDecision,episodeBest:this.episodeBest,stagnation:this.stagnation,currentFeature:this.currentFeature?.slice()??null,segmentFeature:this.segmentFeature?.slice()??null,segmentObjects:structuredClone(this.segmentObjects),applied:structuredClone(this.applied),replay:structuredClone(this.replay),replayRng:this.replayRng.s,controlMode:this.controlMode,activeSkillId:this.activeSkillId,predecessor:this.predecessor,predictionError:this.predictionError,policyError:this.policyError,novelty:this.novelty,counts:{...this.counts},lifetimeSeconds:this.lifetimeSeconds,events:structuredClone(this.events),lastDecision:structuredClone(this.lastDecision),activityOutcomes:structuredClone(this.activityOutcomes),composites:structuredClone(this.composites),pendingComposition:structuredClone(this.pendingComposition),archive:this.archive.state(),interests:this.interests.state(),policy:this.policy.state(),world:this.world.state(),sensors:this.sensors.state()};}
  restore(s){
    const base=Recovery.prototype.state.call(this);for(const k of Object.keys(base))if(k!=='rng')this[k]=structuredClone(s[k]??base[k]);this.rng=new RNG(s.rng);this.pending=null;
    if(s.development===1){
      const modules=['archive','interests','policy','world','sensors'];for(const name of modules)this[name].restore(s[name]);
      const own=['options','task','targetObject','targetPoint','targetContext','activitySince','nextDecision','episodeBest','stagnation','currentFeature','segmentFeature','segmentObjects','applied','replay','controlMode','activeSkillId','predecessor','predictionError','policyError','novelty','counts','lifetimeSeconds','events','lastDecision','activityOutcomes','composites','pendingComposition'];for(const k of own)this[k]=structuredClone(s[k]);this.replayRng=new RNG(s.replayRng);
    }else{
      this.task=Object.hasOwn(ACTIVITIES,s.task)?s.task:({approach:'wander',touch:'foot',complete:'balance'})[s.task]||'recover';this.plan=null;this.previous=null;this.elapsed=0;this.currentFeature=null;
    }
    this.predictionSteps=s.predictionSteps??0;if(s.searchDuration)this.duration=s.searchDuration;if(s.searchPopulation)this.population=s.searchPopulation;if(s.bodyDevelopment)this.body.restore(s.bodyDevelopment);for(const k of ['balanceTarget','balanceDwell','balanceProbes','foundation','strategy','strategySince','rollStart','strategyEvents','segmentTransitions','segmentExcluded'])if(Object.hasOwn(s,k))this[k]=structuredClone(s[k]);this.memoryEnabled=this.options.archive;this.mode=this.plan?.direct?'再現運動を再開':'物理予測で探索';
  }
  dispose(){this.body.dispose();this.sensors.dispose();super.dispose();}
}
