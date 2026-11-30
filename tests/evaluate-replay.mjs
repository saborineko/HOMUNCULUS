import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {execFileSync} from 'node:child_process';
import {create,segment,physics,restorePhysics} from './dev-runtime.mjs';
const w=create({pose:'standing'}),c=w.controller,initial=physics(w),logs=[];
c.task='balance';c.nextDecision=1e9;c.options.fast=false;
for(let i=0;i<6;i++){
  restorePhysics(w,initial);c.task='balance';c.nextDecision=1e9;const before=c.predictions;segment(w);logs.push({episode:i+1,teacherRollouts:c.predictions-before,policyLoss:c.policyError,worldError:c.predictionError,entries:c.archive.entries.length,trusted:c.archive.entries.filter(e=>e.reproductions>=2&&e.failures===0).length});
}
const trained=c.state(),comparisons=[];
for(const [name,options] of [['trained-full',{archive:true,neural:true,fast:true}],['trained-neural-off',{archive:true,neural:false,fast:true}],['trained-memory-off',{archive:false,neural:true,fast:true}],['trained-no-fast',{archive:true,neural:true,fast:false}]]){
  c.restore(trained);restorePhysics(w,initial);c.options={...c.options,...options,learning:false};c.task='balance';c.nextDecision=1e9;
  const before=c.predictions,previousCounts={...c.counts};for(let i=0;i<4;i++)segment(w);
  comparisons.push({name,predictions:c.predictions-before,skillSegments:c.counts.skillSegments-previousCounts.skillSegments,neuralSegments:c.counts.neuralSegments-previousCounts.neuralSegments,neuralSteps:c.counts.neuralSteps-previousCounts.neuralSteps,teacherSegments:c.counts.teacherSegments-previousCounts.teacherSegments,pose:Array.from(w.data.qpos),standing:c.sense(w.data).standing,bodyHeight:c.sense(w.data).p[2],error:c.predictionError});
}
// Transfer tests retain the same bodily state but change the activity label/target.
c.restore(trained);restorePhysics(w,initial);c.options.fast=true;c.options.learning=false;c.task='hand';c.nextDecision=1e9;const before=c.predictions;for(let i=0;i<3;i++)segment(w);
const transfer={task:'hand',predictions:c.predictions-before,sourceActivity:trained.archive.entries[0]?.task,replayedFromOtherActivity:c.archive.entries.some(e=>e.uses>0&&e.task==='balance'),handContactSeconds:c.sensors.metrics.handContactSeconds,note:'replay availability is not evidence of successful hand manipulation'};
const source={commit:execFileSync('git',['rev-parse','HEAD']).toString().trim(),sha256:Object.fromEntries(['development','body-experience','learning','recovery','model'].map(n=>[n,createHash('sha256').update(fs.readFileSync('src/'+n+'.js')).digest('hex')]))};
const neuralDifference=Math.max(...comparisons[0].pose.map((v,i)=>Math.abs(v-comparisons[1].pose[i])));
fs.mkdirSync('work',{recursive:true});fs.writeFileSync('work/development-replay.json',JSON.stringify({source,protocol:'six actual MuJoCo teacher episodes from the same controlled standing checkpoint, then frozen comparisons; checkpoint resets only in this evaluator',logs,comparisons,neuralDifference,transfer},null,2));console.log(JSON.stringify({logs,comparisons:comparisons.map(({pose,...v})=>v),neuralDifference,transfer}));w.dispose();
