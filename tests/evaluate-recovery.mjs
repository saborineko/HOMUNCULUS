import fs from 'node:fs';
import load from '../vendor/mujoco/mujoco.js';
import {XML,joints} from '../src/model.js';
import {Recovery} from '../src/recovery.js';
import {Goals} from '../src/goals.js';
const mj=await load(),model=mj.MjModel.from_xml_string(XML);
export function prepare(d,side='supine'){
  mj.mj_resetData(model,d);d.qpos[2]=.2;const a=side==='prone'?Math.PI/2:-Math.PI/2;d.qpos.set([Math.cos(a/2),0,Math.sin(a/2),0],3);d.ctrl.fill(0);mj.mj_forward(model,d);for(let i=0;i<100;i++)mj.mj_step(model,d);
}
const results=[];
for(const pose of (process.env.POSES||'supine').split(',')){
  const d=new mj.MjData(model);prepare(d,pose);const seed=Number(process.env.SEED||42);const Controller=process.env.CURRICULUM?Goals:Recovery;const c=new Controller(mj,model,joints,seed);c.memoryEnabled=process.env.MEMORY!=='off';const start=c.sense(d);let maxScore=0;const log=[];
  const end=Number(process.env.SECONDS||12)+d.time;
  while(d.time<end){
    if(!c.plan){c.begin(d);while(!c.searchOne()){};}
    for(let i=0;i<60;i++){if(i%10===0)d.ctrl.set(c.control(c.plan,c.elapsed));mj.mj_step(model,d);if(i%10===9)c.advance(d,.05);}
    const o=c.sense(d);maxScore=Math.max(maxScore,c.score(d));if(c.trials%10===0){const v={t:+d.time.toFixed(2),pelvis:+o.p[2].toFixed(3),head:+o.h[2].toFixed(3),score:+c.score(d).toFixed(3),task:c.task,distance:c.target?.(d).distance};log.push(v);console.log(pose,v);}
  }
  results.push({pose,seed,memoryEnabled:c.memoryEnabled,start,final:c.sense(d),maxScore,trials:c.trials,memory:c.memory.length,predictions:c.predictions,peakPelvis:c.peakPelvis,peakHead:c.peakHead,bestStandingSeconds:c.bestStandingSeconds,recoveries:c.recoveries,task:c.task,initialDistance:c.initialDistance,closestDistance:c.closestDistance,contactAchieved:c.contactAchieved,events:c.events,log});c.dispose();d.delete();
}
fs.mkdirSync('work',{recursive:true});fs.writeFileSync(process.env.RESULT||'work/recovery-evaluation.json',JSON.stringify(results,null,2));console.log(JSON.stringify(results));model.delete();
