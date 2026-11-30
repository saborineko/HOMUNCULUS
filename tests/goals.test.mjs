import test from 'node:test';
import assert from 'node:assert/strict';
import load from '../vendor/mujoco/mujoco.js';
import {XML,joints} from '../src/model.js';
import {Goals} from '../src/goals.js';
const mj=await load(),model=mj.MjModel.from_xml_string(XML);
// Deliberately constructed physics fixtures verify goal logic, not acquired motor ability.
function fixture(){const d=new mj.MjData(model);d.qpos[2]=.94;d.qvel.fill(0);mj.mj_forward(model,d);return {d,c:new Goals(mj,model,joints)};}
function tick(c,d){if(!c.plan){c.plan={start:Array.from(d.ctrl),knots:Array.from({length:3},()=>Array.from(d.ctrl))};c.elapsed=0;c.initialContext=c.context(d);c.initialScore=c.score(d);c.targetContext=c.target(d).context;c.predicted=c.initialScore;}d.time+=.05;return c.advance(d,.05);}
test('real standing advances, proximity alone never counts as contact, falls return to recovery',()=>{
  const {d,c}=fixture();try{
    assert.equal(c.groundSupport(d).feet,2);c.hadFallen=true;
    for(let i=0;i<42;i++)tick(c,d);assert.equal(c.task,'approach');assert.equal(c.recoveries,1);
    for(let i=0;i<18;i++)tick(c,d);assert.equal(c.task,'touch');assert.equal(c.contactAchieved,false);
    // Actual model contacts, not a predicted distance, are needed for completion.
    assert.equal(c.contact(d),false);c.score(c.scratch);assert.equal(c.contactAchieved,false);
    d.qpos[2]=.2;d.qpos.set([Math.SQRT1_2,0,-Math.SQRT1_2,0],3);mj.mj_forward(model,d);
    for(let i=0;i<6;i++)tick(c,d);assert.equal(c.task,'recover');assert.equal(c.contactAchieved,false);
  }finally{c.dispose();d.delete();}
});
test('standing foot-ball contact completes goal; manual ball move invalidates it',()=>{
  const {d,c}=fixture();try{
    c.task='touch';const g=c.footGeoms[0],p=Array.from(d.geom_xpos.slice(g*3,g*3+3));const qa=model.jnt_qposadr[model.body_jntadr[c.ballBody]];d.qpos.set([p[0]+.22,p[1],.09],qa);mj.mj_forward(model,d);assert.equal(c.contact(d),true);
    for(let i=0;i<6;i++)tick(c,d);assert.equal(c.task,'complete');assert.equal(c.contactAchieved,true);
    c.onIntervention(d,true);assert.equal(c.task,'approach');assert.equal(c.contactAchieved,false);assert.equal(c.footContactSeconds,0);
  }finally{c.dispose();d.delete();}
});
test('motor memory separates goals and ball direction; automatic progress can be disabled',()=>{
  const {d,c}=fixture();try{
    c.task='approach';c.begin(d);const context=c.targetContext.slice();assert.equal(c.memoryEligible({task:'recover'}),false);assert.equal(c.memoryEligible({task:'approach',target:context}),true);assert.equal(c.memoryEligible({task:'approach',target:[-10,10]}),false);
    c.pending=null;c.task='recover';c.autoNext=false;c.hadFallen=true;for(let i=0;i<48;i++)tick(c,d);assert.equal(c.task,'recover');assert.equal(c.recoveries,1);
    const s=c.state(),copy=new Goals(mj,model,joints);try{copy.restore(s);assert.deepEqual(copy.state(),s);}finally{copy.dispose();}
  }finally{c.dispose();d.delete();}
});
test('cross-goal reuse proposes only executed movement and can be disabled',()=>{
  const {d,c}=fixture();try{
    c.task='approach';c.begin(d);
    const base=structuredClone(c.candidates[0]),i=0,lim=c.limits[i];
    const delta=base.start[i]<(lim[0]+lim[1])/2?.025:-.025;
    const executed=Array.from({length:6},(_,k)=>base.start.map((v,j)=>j===i?v+delta*k/5:v));
    c.memory=[{task:'recover',context:c.context(d),gain:99,executedDuration:.3,executed,
      knots:Array.from({length:3},()=>c.limits.map(x=>x[1]))}];
    c.reuses=0;c.begin(d);
    assert.equal(c.reuses,1);
    const candidate=c.candidates[2];
    assert.ok(Math.abs(c.control(candidate,.25)[i]-(base.start[i]+delta))<1e-9);
    assert.deepEqual(candidate.knots.slice(1),base.knots.slice(1));
    assert.equal(c.candidates.length,c.population);
    c.memoryEnabled=false;c.reuses=0;c.begin(d);
    assert.equal(c.reuses,0);assert.equal(c.candidates.length,c.population);
  }finally{c.dispose();d.delete();}
});
test.after(()=>model.delete());
