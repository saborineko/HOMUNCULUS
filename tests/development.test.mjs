import test from 'node:test';
import assert from 'node:assert/strict';
import {MLP,MotorArchive,Interests} from '../src/learning.js';
import {create,segment,physics,restorePhysics} from './dev-runtime.mjs';
test('persistent networks learn actual mapping and retain predictions',()=>{
  const n=new MLP(2,12,1,7),examples=Array.from({length:20},(_,i)=>{const x=[i/20,(i%3)/3];return {x,y:[x[0]*.4-x[1]*.2]};});
  const error=()=>examples.reduce((s,e)=>s+(n.predict(e.x)[0]-e.y[0])**2,0)/examples.length,initial=error();for(let epoch=0;epoch<300;epoch++)for(const e of examples)n.train(e.x,e.y);
  assert.ok(error()<initial*.1);const copy=new MLP(2,12,1);copy.restore(n.state());assert.deepEqual(copy.predict([.35,.1]),n.predict([.35,.1]));
});
test('archive confidence needs repeated live outcomes and separates body states',()=>{
  const a=new MotorArchive(),from=Array(20).fill(0),to=from.slice(),samples=Array.from({length:6},()=>Array(27).fill(.1));
  const data={from,to,samples,task:'hand',safe:true,gain:.03,source:'teacher'};a.observe(data);assert.equal(a.trusted(from),undefined);a.observe(data);assert.ok(a.trusted(from));const fallen=from.slice();fallen[0]=1;assert.equal(a.trusted(fallen),undefined);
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
