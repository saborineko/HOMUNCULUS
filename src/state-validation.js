import {ACTIVITIES} from './learning.js?v=9';
// Validate fully before applying a file to the live physical or learning state.
export function validateState(s,{modelId,engine,physicsSize,joints,featureSize=100,contextSize=37}){
  const arr=(v,n,bound=100)=>Array.isArray(v)&&v.length===n&&v.every(x=>Number.isFinite(x)&&Math.abs(x)<=bound);
  const num=v=>Number.isFinite(v),count=v=>Number.isInteger(v)&&v>=0;
  if(s?.version!==9||s.model!==modelId||s.engine!==engine||!arr(s.physics,physicsSize,1e8)||!count(s.controlTick)||s.controlTick>9||!count(s.steps))throw Error('物理状態の保存が不正です');
  const e=s.explorer,n=joints,controls=v=>arr(v,n,3),samples=v=>Array.isArray(v)&&[6,12].includes(v.length)&&v.every(controls);
  if(!e||!Object.hasOwn(ACTIVITIES,e.task)||!Array.isArray(e.memory)||e.memory.length>128||!Array.isArray(e.records)||e.records.length>180||!count(e.rng)||e.rng>4294967295||!num(e.elapsed)||e.elapsed<0||e.elapsed>.301)throw Error('運動探索の保存が不正です');
  const plan=p=>p===null||p&&controls(p.start)&&Array.isArray(p.knots)&&p.knots.length===3&&p.knots.every(controls)&&(p.samples===undefined||samples(p.samples));
  if(!plan(e.plan)||!plan(e.previous)||!e.memory.every(m=>arr(m.context,contextSize)&&samples(m.executed)&&m.executed.length===6&&m.executedDuration===.3&&num(m.gain)&&Array.isArray(m.knots)&&m.knots.length===3&&m.knots.every(controls)))throw Error('運動記憶の保存が不正です');
  if(!['trials','reuses','predictions','standingSeconds','bestStandingSeconds','recoveries','peakPelvis','peakHead','lastReward','initialScore'].every(k=>num(e[k]))||!arr(e.initialContext,contextSize)||typeof e.hadFallen!=='boolean'||typeof e.invalid!=='boolean'||!e.records.every(v=>num(v.time)&&num(v.reward)))throw Error('実行履歴の保存が不正です');
  if(e.development!==1){ // Validated v7/v8 physical and executed-prefix state, converted by the loader.
    if(e.development!==undefined)throw Error('未対応の発達モデル');return;
  }
  const f=v=>v===null||arr(v,featureSize),activity=v=>Object.hasOwn(ACTIVITIES,v);
  if(!f(e.currentFeature)||!f(e.segmentFeature)||!Array.isArray(e.applied)||e.applied.length>6||!e.applied.every(controls)||!arr(e.targetPoint,2,3)||!count(e.targetObject)||e.targetObject>2||!count(e.replayRng)||!['activitySince','nextDecision','stagnation','predictionError','policyError','novelty','lifetimeSeconds'].every(k=>num(e[k])))throw Error('発達状態が不正です');
  if(!e.options||!['archive','neural','autonomy','composition','fast','learning'].every(k=>typeof e.options[k]==='boolean')||!e.counts||!Object.values(e.counts).every(count))throw Error('学習設定が不正です');
  const network=(m,input,output)=>m&&m.input===input&&m.hidden===32&&m.output===output&&arr(m.w1,32*(input+1),10)&&arr(m.w2,output*33,10)&&count(m.samples)&&num(m.loss);
  if(!network(e.policy,featureSize+Object.keys(ACTIVITIES).length+3,n)||!network(e.world,featureSize+n,featureSize))throw Error('神経モデルの保存が不正です');
  if(!e.archive||!Array.isArray(e.archive.entries)||e.archive.entries.length>256||!count(e.archive.nextId)||!e.archive.entries.every(v=>count(v.id)&&arr(v.from,featureSize)&&arr(v.to,featureSize)&&samples(v.samples)&&v.samples.length===6&&typeof v.task==='string'&&['observations','reproductions','failures','uses'].every(k=>count(v[k]))&&num(v.error)&&num(v.gain)))throw Error('経験アーカイブが不正です');
  if(!Array.isArray(e.composites)||e.composites.length>64||!e.composites.every(v=>arr(v.from,featureSize)&&arr(v.to,featureSize)&&samples(v.samples)&&v.samples.length===12&&v.observed===true))throw Error('結合した運動記憶が不正です');
  if(!Array.isArray(e.replay)||e.replay.length>128||!e.replay.every(v=>arr(v.x,featureSize+Object.keys(ACTIVITIES).length+3)&&arr(v.y,n)&&arr(v.world,featureSize+n)&&arr(v.delta,featureSize)))throw Error('学習用の経験が不正です');
  if(!e.interests?.stats||!Object.entries(e.interests.stats).every(([k,v])=>activity(k)&&count(v.visits)&&['progress','error','oldError','failures','cooldown'].every(k=>num(v[k])))||!num(e.interests.energy)||!num(e.interests.fatigue)||!count(e.interests.rng)||!Array.isArray(e.interests.history)||e.interests.history.length>100)throw Error('興味と身体状態の保存が不正です');
  if(!Array.isArray(e.events)||e.events.length>80||!e.events.every(v=>num(v.time)&&activity(v.from)&&activity(v.to)&&typeof v.reason==='string')||!Array.isArray(e.activityOutcomes)||e.activityOutcomes.length>160||!e.sensors?.metrics)throw Error('経験履歴が不正です');
  let nodes=0;const finiteTree=v=>{if(++nodes>250000)throw Error('保存データが大きすぎます');if(typeof v==='number'&&!Number.isFinite(v))throw Error('保存に非数値があります');if(v&&typeof v==='object')for(const [k,x] of Object.entries(v)){if(['__proto__','constructor','prototype'].includes(k))throw Error('保存キーが不正です');finiteTree(x);}};finiteTree(e);
}
