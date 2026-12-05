import {RNG,clamp} from './controller.js';

// Small persistent online learners. Targets always come from actual live steps.
export class MLP {
  constructor(input,hidden,output,seed=123){
    this.input=input;this.hidden=hidden;this.output=output;this.samples=0;this.loss=0;this.initialLoss=null;this.rng=new RNG(seed);
    this.w1=Array.from({length:hidden*(input+1)},()=>this.rng.signed()*.08);
    this.w2=Array.from({length:output*(hidden+1)},()=>this.rng.signed()*.04);
  }
  forward(x){
    const h=Array(this.hidden),y=Array(this.output);
    for(let j=0;j<this.hidden;j++){let s=this.w1[j*(this.input+1)+this.input];for(let i=0;i<this.input;i++)s+=this.w1[j*(this.input+1)+i]*x[i];h[j]=Math.tanh(s);}
    for(let j=0;j<this.output;j++){let s=this.w2[j*(this.hidden+1)+this.hidden];for(let i=0;i<this.hidden;i++)s+=this.w2[j*(this.hidden+1)+i]*h[i];y[j]=s;}
    return {h,y};
  }
  predict(x){return this.forward(x).y;}
  train(x,target,rate=.012){
    const {h,y}=this.forward(x),delta=y.map((v,i)=>clamp(v-target[i],-1,1));
    const loss=y.reduce((s,v,i)=>s+(v-target[i])**2,0)/y.length;
    const back=h.map((v,k)=>clamp(delta.reduce((s,d,j)=>s+d*this.w2[j*(this.hidden+1)+k],0)*(1-v*v)/Math.sqrt(this.output),-.5,.5));
    for(let j=0;j<this.output;j++){for(let i=0;i<this.hidden;i++)this.w2[j*(this.hidden+1)+i]=clamp(this.w2[j*(this.hidden+1)+i]-rate*delta[j]*h[i],-3,3);this.w2[j*(this.hidden+1)+this.hidden]-=rate*delta[j];}
    for(let j=0;j<this.hidden;j++){for(let i=0;i<this.input;i++)this.w1[j*(this.input+1)+i]=clamp(this.w1[j*(this.input+1)+i]-rate*back[j]*x[i],-3,3);this.w1[j*(this.input+1)+this.input]-=rate*back[j];}
    this.samples++;this.initialLoss??=loss;this.loss=this.samples===1?loss:.97*this.loss+.03*loss;return loss;
  }
  state(){return {input:this.input,hidden:this.hidden,output:this.output,w1:this.w1.slice(),w2:this.w2.slice(),samples:this.samples,loss:this.loss,initialLoss:this.initialLoss};}
  restore(s){if(s.input!==this.input||s.hidden!==this.hidden||s.output!==this.output||s.w1.length!==this.w1.length||s.w2.length!==this.w2.length||![...s.w1,...s.w2,s.samples,s.loss].every(Number.isFinite))throw Error('神経モデルの保存が不正');for(const k of Object.keys(this.state()))this[k]=structuredClone(s[k]);}
}

export class MotorArchive {
  constructor(){this.entries=[];this.nextId=1;this.direct=0;this.failures=0;this.transfers=0;this.effectiveTransfers=0;this.compositions=0;}
  distance(a,b){const n=Math.min(4,a.length),body=a.slice(0,n).reduce((s,v,i)=>s+(v-b[i])**2,0)/n,rest=a.slice(n).reduce((s,v,i)=>s+(v-b[i+n])**2,0)/Math.max(1,a.length-n);return .6*body+.4*rest;}
  near(from){return this.entries.map(e=>({e,d:this.distance(e.from,from)})).filter(v=>v.d<.018).sort((a,b)=>a.d-b.d);}
  observe({from,to,samples,task,safe,gain,source,anchor,predecessor}){
    if(samples.length!==6)return null;
    // An initial observation has no independent endpoint to reproduce. Only a later
    // close start and close actual motor sequence may count as a repetition.
    const flat=samples.flat(),nearest=this.near(from).find(({e,d})=>d<.003&&e.samples.flat().reduce((s,v,i)=>s+(v-flat[i])**2,0)/flat.length<.0001);
    let entry=nearest?.e;
    if(!entry){entry={id:this.nextId++,from:from.slice(),to:to.slice(),samples:structuredClone(samples),task,outcomes:{},observations:0,reproductions:0,failures:0,error:0,gain:0,uses:0,predecessor:predecessor??null};this.entries.push(entry);if(this.entries.length>256){let index=this.entries.findIndex(e=>e.reproductions<2);if(index<0){let value=Infinity;for(let i=0;i<this.entries.length;i++){const e=this.entries[i],utility=e.uses+e.reproductions*.5+(e.from[0]>.75&&e.from[1]>1.25?10:0);if(utility<value){value=utility;index=i;}}}this.entries.splice(index,1);}}
    const error=this.distance(entry.to,to);entry.observations++;entry.error=.8*entry.error+.2*error;entry.gain=.8*entry.gain+.2*gain;
    const outcome=entry.outcomes[task]??={n:0,gain:0,safe:0};outcome.n++;outcome.gain+=(gain-outcome.gain)/outcome.n;if(safe)outcome.safe++;
    if(nearest){if(safe&&error<.006&&gain>-.15)entry.reproductions++;else entry.failures++;}else if(!safe)entry.failures++;
    if(source==='skill'||source==='neural'){this.direct++;if(!safe||error>.04)this.failures++;}
    if(anchor&&anchor.task!==task){this.transfers++;if(safe&&gain>.015)this.effectiveTransfers++;}
    return entry;
  }
  trusted(from,task=null){return this.near(from).filter(({e,d})=>{const outcome=task?e.outcomes[task]:null,effective=!task||outcome&&outcome.n>=2&&outcome.safe===outcome.n&&outcome.gain>(['balance','rest','recover'].includes(task)?-.1:.015);const bodyClose=from.slice(0,4).every((v,i)=>Math.abs(v-e.from[i])<.03),velocityClose=from.length<37||from.slice(31,37).every((v,i)=>Math.abs(v-e.from[i+31])<.05);return effective&&bodyClose&&velocityClose&&d<.001&&e.reproductions>=2&&e.failures===0&&e.error<.001;})[0]?.e;}
  state(){return structuredClone({...this});}
  restore(s){if(!Array.isArray(s.entries)||s.entries.length>256)throw Error('運動アーカイブが不正');for(const k of Object.keys(this.state()))this[k]=structuredClone(s[k]);}
}

export const ACTIVITIES={recover:'身体を起こす',balance:'姿勢を保つ',wander:'移動を試す',foot:'足で触れる',hand:'手で触れる',push:'手足で物を動かす',grasp:'指で挟む',lift:'持ち上げる',explore:'別の運動を試す',rest:'休む'};
export class Interests {
  constructor(seed=811){this.rng=new RNG(seed);this.stats=Object.fromEntries(Object.keys(ACTIVITIES).map(k=>[k,{visits:0,progress:0,error:0,oldError:0,novelty:1,failures:0,cooldown:0}]));this.history=[];this.energy=1;this.fatigue=0;this.visited={};this.selections=0;}
  update(task,gain,error,effort,dt,novelty=1){
    const s=this.stats[task];s.visits++;s.progress=.9*s.progress+.1*clamp(gain,0,1);s.oldError=s.visits===1?error:.99*s.oldError+.01*error;s.error=s.visits===1?error:.8*s.error+.2*error;
    s.novelty=.9*s.novelty+.1*novelty;
    this.fatigue=clamp(this.fatigue+dt*(effort*.025-(task==='rest'?.07:.008)),0,1);this.energy=clamp(this.energy+dt*(task==='rest'?.06:-.006-effort*.008),0,1);
  }
  novelty(features){const key=features.slice(0,8).map(v=>Math.round(v*5)).join(',');const n=this.visited[key]||0;this.visited[key]=n+1;if(Object.keys(this.visited).length>512)delete this.visited[Object.keys(this.visited)[0]];return 1/Math.sqrt(1+n);}
  choose({standing,seated,unsafe,time,current,stalled,enabled=true,allowed=null}){
    const candidates=allowed||Object.keys(ACTIVITIES).filter(k=>!(k==='foot'||k==='wander')||standing);
    if(unsafe)return {task:'recover',reason:'身体の不安定さを検出（設計した安全優先則）',candidates:[]};
    if(this.energy<.2)return {task:'rest',reason:'設計したエネルギー指標が低下',candidates:[]};
    const ranked=candidates.map(task=>{
      const s=this.stats[task],progress=clamp((s.oldError-s.error)/Math.max(.0001,s.oldError),0,1);
      let score=1/Math.sqrt(1+s.visits*.08)+progress*2+s.progress*.7+s.novelty*.4+Math.min(.3,s.error)*.15-.4*s.failures/(1+s.visits)+this.rng.next()*.2;
      if(task==='recover')score+=standing?-.8:seated?.1:.8;
      if(task==='rest')score+=this.fatigue*1.5-(this.energy>.7?.7:0);
      if(s.cooldown>time)score-=2;if(task===current)score-=.3;if(stalled&&task===current)score-=3;
      if(!enabled)score=task==='recover'?10:0;
      return {task,score,novelty:1/Math.sqrt(1+s.visits*.08),learningProgress:progress,experience:s.visits};
    }).sort((a,b)=>b.score-a.score);
    this.selections++;const selected=ranked[0];return {task:selected.task,reason:'経験回数・予測誤差の減少・活動の変化・身体状態から選択',candidates:ranked};
  }
  record(event){this.history.push(structuredClone(event));if(this.history.length>100)this.history.shift();}
  state(){const s=structuredClone({...this});s.rng=this.rng.s;return s;}
  restore(s){if(!s.stats||Object.keys(s.stats).some(k=>!Object.hasOwn(ACTIVITIES,k)))throw Error('興味の保存が不正');for(const k of Object.keys(this.state()))if(k!=='rng')this[k]=structuredClone(s[k]);this.rng=new RNG(s.rng);}
}
