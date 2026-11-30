import {create,mj} from './dev-runtime.mjs';
const rows=[];
for(const axis of [0,1])for(const sign of [-1,1])for(const gain of [0,-1,1]){
  const w=create({pose:'standing'}),d=w.data,c=w.controller;d.qvel[axis]=sign*.25;let best=0,timer=0,fall=false;
  for(let i=0;i<800;i++){
    if(i%10===0){const o=c.sense(d),s=c.body.support(d,false),a=Array(d.ctrl.length).fill(0),center=[0,1].map(k=>s.points.length?s.points.reduce((v,p)=>v+p[k],0)/s.points.length:o.p[k]);
      const dx=s.com[0]-center[0],dy=s.com[1]-center[1];
      const pitch=clamp(gain*(1.5*dx+.35*d.qvel[0]+.12*d.qvel[4]),-.25,.25),roll=clamp(-gain*(1.5*dy+.35*d.qvel[1]-.12*d.qvel[3]),-.25,.25);
      for(const side of ['L','R']){a[c.joints.findIndex(j=>j.name===side+'ankle_pitch')]=pitch;a[c.joints.findIndex(j=>j.name===side+'ankle_roll')]=roll;}d.ctrl.set(a);
    }
    mj.mj_step(w.model,d);const o=c.sense(d);timer=o.standing?timer+.005:0;best=Math.max(best,timer);if(o.p[2]<.6)fall=true;
  }
  rows.push({axis,sign,gain,best,fall,height:c.sense(d).p[2]});w.dispose();
}
console.log(JSON.stringify(rows,null,2));
function clamp(v,l,h){return Math.max(l,Math.min(h,v));}
