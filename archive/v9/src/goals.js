import {Recovery} from './recovery.js?v=8';
import {clamp} from './controller.js';

export const GOALS={recover:'起き上がる',approach:'ボールに近づく',touch:'足でボールに触れる',complete:'接触を達成・姿勢を保つ'};
export class Goals extends Recovery {
  constructor(mj,model,joints,seed=42){
    super(mj,model,joints,seed);this.task='recover';this.autoNext=true;this.nearSeconds=0;this.fallenSeconds=0;this.footContactSeconds=0;this.contactAchieved=false;this.approachAchieved=false;this.events=[];this.targetContext=null;this.initialDistance=null;this.closestDistance=null;this.ballBody=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY.value,'ball');this.ballGeom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM.value,'ball_geom');this.footGeoms=['Lfoot_geom','Rfoot_geom'].map(n=>mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM.value,n));
  }
  target(d){
    const ball=Array.from(d.xpos.slice(this.ballBody*3,this.ballBody*3+3)),o=this.sense(d);
    const distance=Math.hypot(ball[0]-o.p[0],ball[1]-o.p[1]);
    let gap=Infinity;
    for(const g of this.footGeoms){
      const p=d.geom_xpos.slice(g*3,g*3+3),m=d.geom_xmat.slice(g*9,g*9+9),size=this.model.geom_size.slice(g*3,g*3+3),v=ball.map((x,i)=>x-p[i]);
      const local=[0,1,2].map(i=>m[i]*v[0]+m[3+i]*v[1]+m[6+i]*v[2]);
      const outside=local.map((x,i)=>Math.max(0,Math.abs(x)-size[i]));gap=Math.min(gap,Math.max(0,Math.hypot(...outside)-.09));
    }
    const pelvis=this.ids.pelvis,m=d.xmat.slice(pelvis*9,pelvis*9+9),delta=ball.map((x,i)=>x-o.p[i]);
    return {ball,distance,gap,context:[m[0]*delta[0]+m[3]*delta[1],m[1]*delta[0]+m[4]*delta[1]]};
  }
  score(d){
    const base=super.score(d);if(this.task==='recover'||this.task==='complete')return base;
    const o=this.sense(d),target=this.target(d),upright=clamp((o.p[2]-.4)/.4,0,1)*clamp((o.h[2]-.8)/.5,0,1)*clamp(o.u,0,1);
    const direction=target.ball.map((x,i)=>(x-o.p[i])/Math.max(.1,target.distance));
    const desiredSpeed=clamp(target.distance-.35,0,.22),tracking=(d.qvel[0]-direction[0]*desiredSpeed)**2+(d.qvel[1]-direction[1]*desiredSpeed)**2;
    return .8*base+upright*(2.6*Math.exp(-1.1*target.distance)+1.5*Math.exp(-2*target.gap)+(this.task==='touch'?1.4*Math.exp(-7*target.gap):0))-.7*Math.min(tracking,3)-1.2*(1-upright);
  }
  begin(d){
    this.symmetry=this.task==='recover'?.8:.2;this.explorationScale=this.task==='recover'?.38:.10;this.refineScale=this.task==='recover'?.12:.05;
    this.targetContext=this.task==='recover'?null:this.target(d).context;
    super.begin(d);
  }
  memoryEligible(m){return super.memoryEligible(m)&&(this.task==='recover'||m.target&&this.distance(m.target,this.targetContext)<.16);}
  contact(d){
    let touch=false;const v=d.contact;
    try{for(let i=0;i<d.ncon;i++){const c=v.get(i);try{const g=Array.from(c.geom);if(g.includes(this.ballGeom)&&g.some(x=>this.footGeoms.includes(x)))touch=true;}finally{c.delete();}}}finally{v.delete();}return touch;
  }
  setTask(task,d,reason){
    if(task===this.task)return;
    this.events.push({time:d.time,from:this.task,to:task,reason});if(this.events.length>60)this.events.shift();this.task=task;
    this.previous=null;this.nearSeconds=0;this.fallenSeconds=0;this.targetContext=null;this.needsReplan=true;
  }
  advance(d,dt){
    const ended=super.advance(d,dt),o=this.sense(d),target=this.target(d);
    if(this.task!=='recover'){
      this.initialDistance??=target.distance;this.closestDistance=this.closestDistance===null?target.distance:Math.min(this.closestDistance,target.distance);
      this.fallenSeconds=o.p[2]<.45||o.h[2]<.85||o.u<.25?this.fallenSeconds+dt:0;
      const standing=o.p[2]>.65&&o.h[2]>1.1&&o.u>.65&&this.groundSupport(d).feet>=1;
      this.nearSeconds=standing&&target.distance<.6&&target.gap<.32?this.nearSeconds+dt:0;
      if(standing&&this.contact(d)){this.footContactSeconds+=dt;this.contactAchieved=true;}
    }
    if(ended){
      if(!this.autoNext)this.setTask('recover',d,'自動進行を停止');
      else if(this.task==='recover'&&this.standingSeconds>=2){this.setTask(this.contactAchieved?'complete':'approach',d,'両足接地の立位を2秒維持');this.initialDistance??=target.distance;}
      else if(this.task!=='recover'&&this.fallenSeconds>=.2)this.setTask('recover',d,'転倒を検出・回復へ戻る');
      else if(this.task==='approach'&&this.contactAchieved){this.approachAchieved=true;this.setTask('complete',d,'立位で足とボールが実接触・接近も達成');}
      else if(this.task==='approach'&&this.nearSeconds>=.45){this.approachAchieved=true;this.setTask('touch',d,'立位でボールに接近');}
      else if(this.task==='touch'&&this.contactAchieved)this.setTask('complete',d,'足とボールの実接触');
      if(this.needsReplan){this.previous=null;this.needsReplan=false;}
    }
    return ended;
  }
  onIntervention(d,isBall){
    if(isBall){this.contactAchieved=false;this.approachAchieved=false;this.footContactSeconds=0;this.initialDistance=null;this.closestDistance=null;this.setTask(this.task==='recover'?'recover':'approach',d,'ボールを手動で移動');}
    this.nearSeconds=0;this.fallenSeconds=0;
  }
  state(){return {...super.state(),task:this.task,autoNext:this.autoNext,nearSeconds:this.nearSeconds,fallenSeconds:this.fallenSeconds,footContactSeconds:this.footContactSeconds,contactAchieved:this.contactAchieved,approachAchieved:this.approachAchieved,events:structuredClone(this.events),targetContext:this.targetContext?.slice()??null,initialDistance:this.initialDistance,closestDistance:this.closestDistance};}
  restore(s){super.restore(s);this.needsReplan=false;}
}
