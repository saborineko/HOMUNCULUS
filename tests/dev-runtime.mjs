import load from '../vendor/mujoco/mujoco.js';
import {XML,joints} from '../src/model.js';
import {Development} from '../src/development.js';
export {joints,Development};
export const mj=await load();
export function create({pose='supine',seed=42,layout=0,options={},Controller=Development}={}){
  const model=mj.MjModel.from_xml_string(XML),data=new mj.MjData(model);
  if(pose==='standing')data.qpos[2]=.98;
  else{data.qpos[2]=.2;const axis=pose==='side'?[1,0,0]:[0,1,0],angle=pose==='prone'?Math.PI/2:-Math.PI/2;data.qpos.set([Math.cos(angle/2),...axis.map(v=>v*Math.sin(angle/2))],3);}
  for(const [k,name] of ['ball','block','small_block'].entries()){
    const body=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY.value,name),qa=model.jnt_qposadr[model.body_jntadr[body]];data.qpos[qa]+=layout*.18;data.qpos[qa+1]+=layout*(k%2?.13:-.13);
  }
  mj.mj_forward(model,data);for(let i=0;i<100;i++)mj.mj_step(model,data);
  const controller=new Controller(mj,model,joints,seed,options);controller.attach(data);
  return {model,data,controller,dispose(){controller.dispose();data.delete();model.delete();}};
}
export function segment(w,afterControl=null){
  const {model,data:d,controller:c}=w;if(!c.plan){c.begin(d);while(c.pending)c.searchOne();}
  d.ctrl.set(c.control(c.plan,0));
  for(let i=0;i<Math.round(c.execute/.005);i++){d.xfrc_applied.fill(0);mj.mj_step(model,d);if(i%10===9){const done=c.advance(d,.05);if(afterControl)afterControl(d,.05);if(done)break;d.ctrl.set(c.control(c.plan,c.elapsed));}}
}
export function physics(w){const c=w.controller;mj.mj_getState(w.model,w.data,c.buffer,c.spec);return Array.from(c.buffer.GetView());}
export function restorePhysics(w,s){mj.mj_setState(w.model,w.data,s,w.controller.spec);mj.mj_forward(w.model,w.data);w.controller.plan=null;w.controller.pending=null;w.controller.previous=null;w.controller.currentFeature=null;w.controller.sensors.intervene(w.data.time);w.controller.sensors.externalUntil=w.data.time;w.controller.body.intervene(w.data.time);w.controller.body.excludedUntil=w.data.time;}
