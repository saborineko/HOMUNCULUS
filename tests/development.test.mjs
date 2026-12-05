import test from 'node:test';
import assert from 'node:assert/strict';
import {MLP,MotorArchive,Interests} from '../src/learning.js';
import {mj,create,segment,physics,restorePhysics} from './dev-runtime.mjs';
test('persistent networks learn actual mapping and retain predictions',()=>{
  const n=new MLP(2,12,1,7),examples=Array.from({length:20},(_,i)=>{const x=[i/20,(i%3)/3];return {x,y:[x[0]*.4-x[1]*.2]};});
  const error=()=>examples.reduce((s,e)=>s+(n.predict(e.x)[0]-e.y[0])**2,0)/examples.length,initial=error();for(let epoch=0;epoch<300;epoch++)for(const e of examples)n.train(e.x,e.y);
  assert.ok(error()<initial*.1);const copy=new MLP(2,12,1);copy.restore(n.state());assert.deepEqual(copy.predict([.35,.1]),n.predict([.35,.1]));
});
test('archive confidence needs repeated live outcomes and separates body states',()=>{
  const a=new MotorArchive(),from=Array(20).fill(0),to=from.slice(),samples=Array.from({length:6},()=>Array(27).fill(.1));
  const data={from,to,samples,task:'hand',safe:true,gain:.03,source:'teacher'};a.observe(data);assert.equal(a.entries[0].reproductions,0);assert.equal(a.trusted(from),undefined);a.observe(data);assert.equal(a.entries[0].reproductions,1);assert.equal(a.trusted(from),undefined);a.observe(data);assert.ok(a.trusted(from));const fallen=from.slice();fallen[0]=1;assert.equal(a.trusted(fallen),undefined);
  assert.equal(a.trusted(from,'balance'),undefined);assert.ok(a.trusted(from,'hand'));a.observe({...data,task:'push',gain:0});a.observe({...data,task:'push',gain:0});assert.equal(a.trusted(from,'push'),undefined);
});
test('MuJoCo teacher experience makes a cheap sensorimotor replay path available',()=>{
  const w=create({pose:'standing'});try{
    const c=w.controller,start=physics(w);c.task='balance';c.nextDecision=1e9;c.options.fast=false;
    for(let i=0;i<4;i++){restorePhysics(w,start);c.task='balance';c.nextDecision=1e9;segment(w);}
    assert.ok(c.archive.entries.some(e=>e.reproductions>=2));assert.ok(c.policy.samples>=24);assert.ok(c.world.samples>0);
    restorePhysics(w,start);c.task='balance';c.nextDecision=1e9;c.options.fast=true;const before=c.predictions;c.begin(w.data);assert.equal(c.pending,null);assert.ok(c.plan.direct);segment(w);assert.equal(c.predictions,before);assert.ok(c.counts.skillSegments+c.counts.neuralSegments>0);
    assert.ok(Array.from(w.data.qpos).every(Number.isFinite));const s=c.state();c.restore(s);assert.deepEqual(c.state(),s);
  }finally{w.dispose();}
});
test('interest changes with experience, rests, abandons, and does not end at contact',()=>{
  const i=new Interests(5);for(let k=0;k<80;k++)i.update('foot',0,.2,.2,.3);i.stats.foot.cooldown=100;i.energy=.1;
  assert.equal(i.choose({standing:true,seated:false,unsafe:false,time:3,current:'foot',stalled:true}).task,'rest');i.energy=1;
  assert.notEqual(i.choose({standing:true,seated:false,unsafe:false,time:3,current:'foot',stalled:true}).task,'foot');
});
test('only an actually executed two-prefix chain is admitted as a composite',()=>{
  const w=create({pose:'standing'});try{
    const c=w.controller,start=physics(w);c.task='balance';c.nextDecision=1e9;c.options.fast=false;
    const wrist=c.joints.findIndex(j=>j.name==='Lwrist');
    const forcePrefix=value=>{c.begin(w.data);const a=Array(c.joints.length).fill(0);a[wrist]=value;c.plan=c.samplePlan(Array.from({length:6},()=>a.slice()),'test-fixture');c.pending=null;segment(w);};
    forcePrefix(.35);forcePrefix(-.35);assert.ok(c.archive.entries.length>=2);
    const a=c.archive.entries[0],b=c.archive.entries[1];restorePhysics(w,start);c.task='balance';c.nextDecision=1e9;c.begin(w.data);
    const combined=c.samplePlan([...a.samples,...b.samples],'composition',a.id);combined.continuation=b.id;const before=c.composites.length;assert.ok(Number.isFinite(c.evaluate(combined)));assert.equal(c.composites.length,before);
    c.plan=combined;c.pending=null;segment(w);assert.equal(c.composites.length,before);
    c.begin(w.data);c.plan=c.samplePlan(b.samples,'proposal',b.id);c.pending=null;segment(w);assert.equal(c.composites.length,before+1);assert.equal(c.composites.at(-1).samples.length,12);assert.equal(c.composites.at(-1).observed,true);
  }finally{w.dispose();}
});
test('opposed physical finger contacts are distinguished from persistent learned holding',()=>{
  const w=create({pose:'standing'});try{
    const c=w.controller,d=w.data;assert.equal(c.sensors.scan(d).grip,false);
    const p=c.sensors.pos(d,'Lpalm'),body=c.sensors.body.small_block,qa=w.model.jnt_qposadr[w.model.body_jntadr[body]];d.qpos.set([p[0],p[1],p[2]-.095],qa);mj.mj_forward(w.model,d);
    const contact=c.sensors.scan(d);assert.equal(contact.objects[2].grip,true);assert.equal(contact.objects[2].floor,false);assert.equal(c.sensors.metrics.maxHoldSeconds,0);
    c.sensors.intervene(d.time);assert.equal(c.sensors.holdSeconds,0);
  }finally{w.dispose();}
});

test('unacquired body states cannot unlock manipulation; a stall changes bodily search instead',()=>{
  for(const pose of ['supine','prone','side']){const w=create({pose});try{const c=w.controller;c.task='lift';c.stagnation=9;c.select(w.data,'fixture stall');assert.equal(c.task,'recover');assert.ok(c.strategy>0);const allowed=c.body.candidates(w.data,c.target(w.data));assert.ok(!allowed.includes('lift')&&!allowed.includes('grasp')&&!allowed.includes('wander'));assert.equal(c.body.established('crawl'),false);}finally{w.dispose();}}
});

test('an interrupted direct prefix cannot train networks or receive positive progress',()=>{
  const w=create({pose:'supine'});try{const c=w.controller;c.begin(w.data);c.plan=c.samplePlan(Array.from({length:6},()=>Array.from(w.data.ctrl)),'skill');c.plan.direct=true;c.pending=null;c.segmentFeature[0]=1;
    const before=c.policy.samples;for(let i=0;i<10;i++)mj.mj_step(w.model,w.data);assert.equal(c.advance(w.data,.05),true);
    assert.equal(c.policy.samples,before);assert.equal(c.archive.entries.length,0);assert.equal(c.activityOutcomes.at(-1).status,'interrupted');assert.equal(c.interests.stats.recover.progress,0);assert.equal(c.pendingComposition,null);
  }finally{w.dispose();}
});

test('external quarantine excludes contact/grasp/hold and neural/archive credit',()=>{
  const w=create({pose:'standing'});try{
    const c=w.controller,d=w.data,p=c.sensors.pos(d,'Lpalm'),qa=w.model.jnt_qposadr[w.model.body_jntadr[c.sensors.body.small_block]];
    d.qpos.set([p[0],p[1],p[2]-.095],qa);mj.mj_forward(w.model,d);assert.ok(c.sensors.scan(d).grip);
    c.onIntervention(d);for(let i=0;i<5;i++)c.sensors.observe(d,.05);
    assert.equal(c.sensors.metrics.maxGripSeconds,0);assert.equal(c.sensors.metrics.maxHoldSeconds,0);assert.equal(c.sensors.metrics.handContactSeconds,0);
    const samples=c.policy.samples,entries=c.archive.entries.length,visits=c.interests.stats.recover.visits;segment(w);
    assert.equal(c.policy.samples,samples);assert.equal(c.archive.entries.length,entries);assert.equal(c.interests.stats.recover.visits,visits);assert.equal(c.activityOutcomes.at(-1).status,'external');assert.equal(c.body.data.episodes.grip.count,0);
  }finally{w.dispose();}
});

test('support bouts need persistence and independent re-entry; lying motion is not crawling',()=>{
  const w=create({pose:'standing'});try{
    const b=w.controller.body;for(let i=0;i<100;i++)b.observe(w.data,.05);assert.equal(b.data.episodes.stand.count,1);assert.ok(b.data.maxStanding>=4.9);assert.equal(b.data.episodes.crawl.count,0);
    b.certify('stand',false,.05,6,3,'test');for(let i=0;i<70;i++)b.certify('stand',true,.05,7+i*.05,3,'test');assert.equal(b.data.episodes.stand.count,1);
    b.certify('stand',false,1,12,3,'test');for(let i=0;i<61;i++)b.certify('stand',true,.05,13+i*.05,3,'test');assert.equal(b.data.episodes.stand.count,2);
  }finally{w.dispose();}
  const low=create({pose:'supine'});try{for(let i=0;i<30;i++)low.controller.body.observe(low.data,.05);assert.equal(low.controller.body.data.quadrupedSeconds,0);assert.equal(low.controller.body.data.crawlDistance,0);}finally{low.dispose();}
});
