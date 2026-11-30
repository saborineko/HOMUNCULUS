import fs from 'node:fs';
import {performance} from 'node:perf_hooks';
import {createHash} from 'node:crypto';
import {execFileSync} from 'node:child_process';
import {create,segment,physics,restorePhysics} from './dev-runtime.mjs';
const modes={full:{},'memory-off':{archive:false},'neural-off':{neural:false},'composition-off':{composition:false},frozen:{archive:false,neural:false,learning:false}};
const configurations=[{pose:'supine',seed:42,layout:0},{pose:'prone',seed:7,layout:1},{pose:'side',seed:123,layout:-1},{pose:'supine',seed:7,layout:1},{pose:'standing',seed:42,layout:-1},{pose:'standing',seed:123,layout:1}];
const selected=(process.env.CASES||'0,1,2,3,4,5').split(',').map(Number),results=[];
const source={commit:execFileSync('git',['rev-parse','HEAD']).toString().trim(),sha256:Object.fromEntries(['model','development','body-experience','learning','recovery'].map(n=>[n,createHash('sha256').update(fs.readFileSync('src/'+n+'.js')).digest('hex')]))};
for(const mode of (process.env.MODES||'full,memory-off').split(','))for(const index of selected){
  const cfg=configurations[index],w=create({...cfg,options:modes[mode]}),c=w.controller,start=performance.now(),initial=physics(w),root=c.sense(w.data).p.slice();
  const seconds=Number(process.env.SECONDS||9),segments=Math.ceil(seconds/.3),log=[];
  for(let n=0;n<segments;n++){
    segment(w);
    if(n%10===9){const o=c.sense(w.data),item={time:+w.data.time.toFixed(2),task:c.task,mode:c.controlMode,pelvis:+o.p[2].toFixed(3),head:+o.h[2].toFixed(3),predictions:c.predictions,direct:c.archive.direct};log.push(item);console.log(mode,index,JSON.stringify(item));}
  }
  const sense=c.sense(w.data),m=c.sensors.metrics;
  const result={mode,index,...cfg,physicalSeconds:segments*.3,wallSeconds:(performance.now()-start)/1000,finite:Array.from(w.data.qpos).every(Number.isFinite),recoveries:c.recoveries,standingAtEnd:sense.standing,bestStandingSeconds:c.bestStandingSeconds,uprightSeconds:m.standingSeconds,rootDisplacement:Math.hypot(sense.p[0]-root[0],sense.p[1]-root[1]),uprightTravel:m.uprightTravel,footPlacements:m.footPlacements,alternations:m.alternations,handContactSeconds:m.handContactSeconds,footContactSeconds:m.footContactSeconds,objectTravel:m.objectTravel,contactTravel:m.contactTravel,footImpulses:m.footImpulses,handImpulses:m.handImpulses,kickCandidates:m.kickCandidates,pushCandidates:m.pushCandidates,maxGripSeconds:m.maxGripSeconds,maxHoldSeconds:m.maxHoldSeconds,maxLift:m.maxLift,archiveEntries:c.archive.entries.length,confirmedPrefixes:c.archive.entries.filter(e=>e.reproductions>=2&&e.failures===0).length,counts:c.counts,transfers:c.archive.transfers,compositions:c.archive.compositions,policySamples:c.policy.samples,policyError:c.policyError,worldError:c.predictionError,predictions:c.predictions,activities:c.events.map(e=>({time:e.time,from:e.from,to:e.to,reason:e.reason})),log};
  results.push(result);fs.mkdirSync('work',{recursive:true});fs.writeFileSync(process.env.RESULT||'work/development-matrix.json',JSON.stringify({source,protocol:{timestep:.005,control:.05,horizon:1.2,candidates:20,rounds:2,matched:'same initial pose/seed/layout/physical duration and maximum teacher budget; saved rollouts are not reinvested',reset:'only between evaluation conditions; no live autonomous body resets'},results},null,2));
  console.log('RESULT',JSON.stringify(result));w.dispose();
}
