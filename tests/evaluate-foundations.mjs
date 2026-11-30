import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {execFileSync} from 'node:child_process';
import {create,segment,Development} from './dev-runtime.mjs';
import {Development as V9} from '../archive/v9/src/development.js';
import {BodyDevelopment} from '../src/body-development.js';
const cases=[{pose:'supine',seed:42,layout:0},{pose:'prone',seed:7,layout:1},{pose:'side',seed:123,layout:-1},{pose:'supine',seed:7,layout:1},{pose:'standing',seed:42,layout:-1},{pose:'standing',seed:123,layout:1},{pose:'prone',seed:291,layout:-2},{pose:'side',seed:819,layout:2}];
const source={commit:execFileSync('git',['rev-parse','HEAD']).toString().trim(),sha256:Object.fromEntries(['development','learning','body-experience','body-development','recovery','model'].map(n=>[n,createHash('sha256').update(fs.readFileSync('src/'+n+'.js')).digest('hex')]))};
const results=[];
for(const mode of (process.env.MODES||'full,memory-off,v9').split(','))for(const index of (process.env.CASES||'0,1,2,3,6,7').split(',').map(Number)){
  const w=create({...cases[index],Controller:mode==='v9'?V9:Development,options:mode==='memory-off'?{archive:false}:mode.startsWith('ex')?{archive:false,neural:false,learning:false}:{}}),c=w.controller;
  if(mode==='h06')c.searchProbe={horizon:.6};if(mode==='h24')c.searchProbe={horizon:2.4};if(mode==='asymmetric')c.searchProbe={symmetry:.1};if(mode==='fingers')c.searchProbe={fingers:1};
  if(mode.startsWith('ex'))c.searchProbe={execution:Number(mode.slice(2)),horizon:1.2};
  const diagnostic=mode==='v9'?new BodyDevelopment(c.mj,w.model,c):c.body;
  const start=c.sense(w.data).p.slice(),seconds=Number(process.env.SECONDS||12),series=[];let maxForce=0;
  const initialTime=w.data.time;let nextLog=3;
  for(let i=0;w.data.time-initialTime<seconds-1e-7;i++){
    segment(w,mode==='v9'?(d,dt)=>diagnostic.observe(d,dt,c.sensors.externalUntil):null);
    maxForce=Math.max(maxForce,...Array.from(w.data.xfrc_applied,Math.abs));
    if(w.data.time-initialTime>=nextLog-1e-7){nextLog+=3;const o=c.sense(w.data),s=diagnostic.current;const row={time:w.data.time,task:c.task,strategy:c.strategy??null,pelvis:o.p[2],head:o.h[2],standing:c.standingSeconds,bestStanding:c.bestStandingSeconds,arms:s?.arms,legs:s?.legs,clear:s?.clear,predictions:c.predictions};series.push(row);console.log(mode,index,JSON.stringify(row));}
  }
  const o=c.sense(w.data),m=c.sensors.metrics;
  const r={mode,index,...cases[index],seconds,finite:Array.from(w.data.qpos).every(Number.isFinite),maxRootForce:maxForce,recoveries:c.recoveries,bestStanding:c.bestStandingSeconds,standing:o.standing,netTravel:Math.hypot(o.p[0]-start[0],o.p[1]-start[1]),alternations:m.alternations,objectMetrics:structuredClone(m),body:structuredClone(diagnostic.data),strategies:structuredClone(c.strategyEvents||[]),activityChanges:c.counts.decisions,events:structuredClone(c.events),predictions:c.predictions,predictionSteps:c.predictionSteps??c.predictions*240,counts:{...c.counts},reproductions:c.archive.entries.filter(e=>e.reproductions>=2&&!e.failures).length,series};
  results.push(r);fs.mkdirSync('work',{recursive:true});fs.writeFileSync(process.env.RESULT||'work/foundation-results.json',JSON.stringify({source,protocol:{seconds,physicsStep:.005,controlStep:.05,population:20,rounds:2,horizon:1.2,execution:.3,baselineMeasurement:'same read-only bodily diagnostics every .05s for all variants',resets:'between cases only; no autonomous resets',comparability:'same initial seed/pose/layout, physical duration and max search budget; RNG streams diverge after different proposals'},results},null,2));
  console.log('RESULT',mode,index,'recovery',r.recoveries,'stand',r.bestStanding,'quad',r.body.maxQuadruped,'crawl',r.body.crawlDistance,'strategy',c.strategy);
  if(mode==='v9')diagnostic.dispose();w.dispose();
}
