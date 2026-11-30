import loadMujoco from '../../../vendor/mujoco/mujoco.js';
import * as THREE from 'three';
import {OrbitControls} from '../../../vendor/three/OrbitControls.js';
import {XML,MODEL_ID,joints} from './model.js';
import {Explorer,clamp} from './controller.js';
import {openStore,readStore,writeStore} from './storage.js';

const $=id=>document.getElementById(id);
let mj,model,data,buffer,stateSpec,db,renderer,scene,camera,orbit,meshes=[],explorer,bodyIds={},jointIds=[],rest=[],limits=[],qadr=[],vadr=[];
let paused=new URLSearchParams(location.search).has('test')&&new URLSearchParams(location.search).has('paused'),failed=false,acc=0,last=0,steps=0,uiLast=0,controlTick=0,obs,output=[],contacts=[],assistEnabled=true,saveBlocked=false,saving=false;
const DT=.005,CONTROL_DT=.05,objectNames=['ball','block','small_block'];
const matrix=new THREE.Matrix4();
function support(){return assistEnabled?clamp(1-data.time/180,0,1):0;}
function bodyPos(name){return Array.from(data.xpos.slice(bodyIds[name]*3,bodyIds[name]*3+3));}
function observe(){
  const root=bodyPos('pelvis'),mat=data.xmat.slice(bodyIds.pelvis*9,bodyIds.pelvis*9+9);
  let handContacts=0,footObjectContacts=0,objectContacts=0;contacts=[];
  const cv=data.contact;
  try{for(let i=0;i<data.ncon;i++){
    const c=cv.get(i);
    try{
    const g=Array.from(c.geom),b=g.map(i=>model.geom_bodyid[i]);
    const names=b.map(id=>Object.keys(bodyIds).find(n=>bodyIds[n]===id)||'body');
    const obj=b.some(id=>objectNames.some(n=>bodyIds[n]===id));
    const human=b.some(id=>id>0&&!objectNames.some(n=>bodyIds[n]===id));
    if(obj&&human){objectContacts++;if(names.some(n=>/palm|finger|thumb/.test(n)))handContacts++;if(names.some(n=>/foot/.test(n)))footObjectContacts++;}
    contacts.push({g,b,pos:Array.from(c.pos),names});
    }finally{c.delete();}
  }}finally{cv.delete();}
  return {root,upright:mat[8],time:data.time,objects:objectNames.map(bodyPos),handContacts,footObjectContacts,objectContacts,speed:Array.from(data.qvel).reduce((s,v)=>s+v*v,0)};
}
function context(){
  const r=obs.root;
  return [clamp(r[2],0,2),obs.upright,clamp(data.qvel[0],-2,2)/2,clamp(data.qvel[1],-2,2)/2,support(),...qadr.filter((_,i)=>/waist|hip|knee|shoulder_pitch/.test(joints[i].name)).map(i=>data.qpos[i]/2),...['Lpalm','Rpalm'].flatMap(n=>{const p=bodyPos(n);let o=obs.objects.reduce((a,b)=>Math.hypot(...a.map((v,i)=>v-p[i]))<Math.hypot(...b.map((v,i)=>v-p[i]))?a:b);return o.map((v,i)=>clamp(v-p[i],-2,2)/2);}),Math.min(1,obs.objectContacts/4)];
}
function setupModel(){
  model=mj.MjModel.from_xml_string(XML);data=new mj.MjData(model);
  const bid=n=>mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY.value,n);
  for(const n of ['pelvis','torso','head','Lupperarm','Rupperarm','Lforearm','Rforearm','Lpalm','Rpalm','Lfinger','Rfinger','Lthumb','Rthumb','Lfoot','Rfoot',...objectNames])bodyIds[n]=bid(n);
  jointIds=joints.map(j=>mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT.value,j.name));
  qadr=jointIds.map(i=>model.jnt_qposadr[i]);vadr=jointIds.map(i=>model.jnt_dofadr[i]);
  limits=jointIds.map(i=>Array.from(model.jnt_range.slice(i*2,i*2+2)));
  rest=joints.map(j=>j.name.includes('knee')?.25:j.name.includes('hip_pitch')||j.name.includes('ankle_pitch')?-.125:j.name.includes('elbow')?-.2:j.name.includes('finger')?-.2:j.name.includes('thumb')?.2:0);
  stateSpec=mj.mjtState.mjSTATE_INTEGRATION.value;buffer=new mj.DoubleBuffer(mj.mj_stateSize(model,stateSpec));
  resetPhysics();
}
function resetPhysics(){
  mj.mj_resetData(model,data);qadr.forEach((a,i)=>data.qpos[a]=rest[i]);data.ctrl.set(rest);data.qpos[2]=.98;
  mj.mj_forward(model,data);explorer=new Explorer(joints.length);controlTick=0;steps=0;acc=0;obs=observe();explorer.begin(context(),obs);output=explorer.output(rest,limits);data.ctrl.set(output);
}
function step(){
  data.xfrc_applied.fill(0);
  const a=support(),id=bodyIds.pelvis,r=bodyPos('pelvis'),m=data.xmat.slice(id*9,id*9+9);
  if(a>0){
    const totalMass=Array.from(model.body_mass).reduce((s,v)=>s+v,0)-.61;
    const f=data.xfrc_applied;
    f[id*6]=a*clamp(-150*r[0]-65*data.qvel[0],-180,180);
    f[id*6+1]=a*clamp(-150*r[1]-65*data.qvel[1],-180,180);
    f[id*6+2]=a*clamp(totalMass*9.81+800*(.98-r[2])-100*data.qvel[2],0,650);
    f[id*6+3]=a*clamp(110*m[5]-18*data.qvel[3],-100,100);
    f[id*6+4]=a*clamp(-110*m[2]-18*data.qvel[4],-100,100);
    f[id*6+5]=a*clamp(-12*data.qvel[5],-40,40);
  }
  mj.mj_step(model,data);steps++;controlTick++;
  if(controlTick>=10){
    controlTick=0;obs=observe();
    if(!Array.from(data.qpos).every(Number.isFinite)||!Number.isFinite(obs.speed)||obs.speed>1e8)throw Error('物理状態が不安定です。保存は上書きせず停止しました。');
    const effort=output.reduce((s,v,i)=>s+(v-rest[i])**2,0)/output.length;
    explorer.observe(CONTROL_DT,obs,context(),effort);output=explorer.output(rest,limits);data.ctrl.set(output);
  }
}
function snapshot(){
  mj.mj_getState(model,data,buffer,stateSpec);
  return {version:6,model:MODEL_ID,engine:mj.mj_versionString(),savedAt:Date.now(),physics:Array.from(buffer.GetView()),explorer:explorer.state(),controlTick,steps,assistEnabled};
}
function validate(s){
  const finiteArray=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(Number.isFinite);
  const e=s?.explorer,p=e?.primitive;
  if(s?.version!==6||s.model!==MODEL_ID||s.engine!==mj.mj_versionString()||!finiteArray(s.physics,buffer.GetView().length)||!e||e.n!==joints.length||!Array.isArray(e.memory)||e.memory.length>160||!Number.isInteger(e.rng)||!Number.isInteger(s.controlTick)||s.controlTick<0||s.controlTick>9||typeof s.assistEnabled!=='boolean')throw Error('この版で読めない保存です。v5 の保存は v5 で開いてください。');
  const primitive=x=>x&&['offset','amp','phase'].every(k=>finiteArray(x[k],joints.length))&&Number.isFinite(x.frequency)&&x.frequency>0&&x.frequency<5;
  if(!primitive(p)||!finiteArray(e.context,context().length)||!Array.isArray(e.origin)||e.origin.length!==3||!e.origin.every(a=>finiteArray(a,3))||!finiteArray(e.startXY,2)||!Array.isArray(e.records)||e.records.length>180||!e.records.every(r=>Number.isFinite(r.time)&&Number.isFinite(r.reward))||!['elapsed','sum','samples','trials','reuses','lastReward'].every(k=>Number.isFinite(e[k]))||e.elapsed<0||e.elapsed>1.21||e.choice!==null&&(!Number.isInteger(e.choice)||!e.memory[e.choice])||!e.memory.every(m=>finiteArray(m.context,context().length)&&primitive(m.primitive)&&Number.isFinite(m.reward)&&Number.isFinite(m.visits)))throw Error('保存の運動記憶が不正です');
}
function restore(s){
  validate(s);mj.mj_setState(model,data,s.physics,stateSpec);mj.mj_forward(model,data);
  explorer.restore(s.explorer);controlTick=s.controlTick;steps=s.steps;assistEnabled=s.assistEnabled;$('assist').checked=assistEnabled;
  output=Array.from(data.ctrl);obs=observe();acc=0;
}
async function persist(){
  if(!db||saveBlocked||failed||saving)return;
  saving=true;try{await writeStore(db,snapshot());$('storage').textContent=`自動保存済み · ${data.time.toFixed(1)} 秒 / IndexedDB`;}catch(e){$('storage').textContent='保存できません。書き出しでバックアップしてください: '+e.message;}finally{saving=false;}
}
function createScene(){
  renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.setClearColor(0x0d1822);renderer.shadowMap.enabled=true;renderer.shadowMap.type=THREE.PCFSoftShadowMap;
  $('world').append(renderer.domElement);scene=new THREE.Scene();scene.fog=new THREE.Fog(0x0d1822,7,18);
  camera=new THREE.PerspectiveCamera(42,1,.02,40);camera.up.set(0,0,1);camera.position.set(3.6,-4.6,2.8);
  orbit=new OrbitControls(camera,renderer.domElement);orbit.target.set(.15,0,.8);orbit.enableDamping=true;orbit.maxPolarAngle=Math.PI*.49;orbit.minDistance=1;orbit.maxDistance=12;
  scene.add(new THREE.HemisphereLight(0xc6e4ee,0x3f4b3b,2.3));const light=new THREE.DirectionalLight(0xffe2bc,3.1);light.position.set(2,-3,7);light.castShadow=true;light.shadow.mapSize.set(2048,2048);light.shadow.camera.left=-4;light.shadow.camera.right=4;light.shadow.camera.top=4;light.shadow.camera.bottom=-4;light.shadow.normalBias=.025;scene.add(light);
  const grid=new THREE.GridHelper(12,48,0x4a646c,0x253c48);grid.rotation.x=Math.PI/2;grid.position.z=.002;scene.add(grid);
  for(let i=0;i<model.ngeom;i++){
    const s=model.geom_size.slice(i*3,i*3+3),type=model.geom_type[i];let geometry;
    if(type===0)geometry=new THREE.PlaneGeometry(12,12);
    else if(type===2)geometry=new THREE.SphereGeometry(s[0],24,16);
    else if(type===3){geometry=new THREE.CapsuleGeometry(s[0],s[1]*2,6,16);geometry.rotateX(Math.PI/2);}
    else if(type===6)geometry=new THREE.BoxGeometry(...Array.from(s,v=>v*2));
    else throw Error('非対応の形状 '+type);
    const c=model.geom_rgba.slice(i*4,i*4+4),mesh=new THREE.Mesh(geometry,new THREE.MeshStandardMaterial({color:new THREE.Color(c[0],c[1],c[2]),roughness:.6,metalness:.08}));
    mesh.castShadow=type!==0;mesh.receiveShadow=true;meshes.push(mesh);scene.add(mesh);
    if(type===0)mesh.position.z=-.003;
  }
  new ResizeObserver(()=>{const w=$('world').clientWidth,h=$('world').clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe($('world'));
}
function draw(){
  for(let i=0;i<meshes.length;i++){
    if(model.geom_type[i]===0)continue;
    const p=data.geom_xpos.slice(i*3,i*3+3),r=data.geom_xmat.slice(i*9,i*9+9);meshes[i].position.fromArray(p);
    matrix.set(r[0],r[1],r[2],0,r[3],r[4],r[5],0,r[6],r[7],r[8],0,0,0,0,1);meshes[i].quaternion.setFromRotationMatrix(matrix);
    meshes[i].material.emissive.setHex(contacts.some(c=>c.g.includes(i))?0x302419:0);
  }
  orbit.update();renderer.render(scene,camera);
}
function chart(id,values,color,min,max){
  const c=$(id),dpr=Math.min(devicePixelRatio,2),w=c.clientWidth,h=id==='motors'?95:85;c.style.height=h+'px';c.width=w*dpr;c.height=h*dpr;const ctx=c.getContext('2d');ctx.scale(dpr,dpr);ctx.strokeStyle='#344b59';ctx.beginPath();ctx.moveTo(0,h/2);ctx.lineTo(w,h/2);ctx.stroke();ctx.fillStyle=color;ctx.strokeStyle=color;
  if(id==='motors'){values.forEach((v,i)=>{const x=i*w/values.length,y=h/2-v*(h*.35);ctx.fillRect(x+1,Math.min(y,h/2),w/values.length-3,Math.max(1,Math.abs(y-h/2)));});}
  else if(values.length>1){ctx.beginPath();values.forEach((v,i)=>{const x=i*w/(values.length-1),y=h-8-(v-min)/(max-min)*(h-16);i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();}
}
function ui(){
  const a=support();$('metrics').innerHTML=[['物理時間',data.time.toFixed(1)+' s'],['実接触',data.ncon],['骨盤の高さ',obs.root[2].toFixed(2)+' m'],['物体との接触',obs.objectContacts]].map(([k,v])=>`<div class="metric"><b>${v}</b><span>${k}</span></div>`).join('');
  $('support').textContent=(a*100).toFixed(0)+'%';$('supportbar').style.width=a*100+'%';$('phase').textContent=a>0?'補助つき探索':'補助なし探索';$('action').textContent=explorer.mode;
  $('touch').textContent=`手と物体 ${obs.handContacts} / 足と物体 ${obs.footObjectContacts} · 接触箇所が琥珀色に点灯`;
  $('learning').textContent=`完了試行 ${explorer.trials} · 運動記憶 ${explorer.memory.length}/160 · 再利用選択 ${explorer.reuses} · 前回評価 ${explorer.lastReward.toFixed(3)}`;
  chart('motors',output.map((v,i)=>v-rest[i]),'#8fcebd',-1,1);chart('history',explorer.records.map(r=>r.reward),'#dcb277',-.1,1.3);
}
function fail(e){failed=true;paused=true;saveBlocked=true;$('fatal').hidden=false;$('fatal').textContent='起動・実行できません: '+e.message+'。v5 は上のリンクから引き続き利用できます。';$('engine').textContent='停止 / エラー';$('status').textContent=e.message;console.error(e);}
function frame(t){
  if(failed)return;
  try{const elapsed=last?Math.min(.1,(t-last)/1000):0;last=t;if(!paused){acc=Math.min(acc+elapsed*Number($('speed').value),.5);const until=performance.now()+12;while(acc>=DT&&performance.now()<until){step();acc-=DT;}}draw();if(t-uiLast>180){uiLast=t;ui();}requestAnimationFrame(frame);}catch(e){fail(e);}
}
function intervene(kind){
  const n=$('object').value,id=bodyIds[n],j=model.body_jntadr[id],qa=model.jnt_qposadr[j],va=model.jnt_dofadr[j];
  if(kind==='impulse')data.qvel[va]+=.8;
  else{const p=bodyPos(kind==='hand'?'Lpalm':'Lfoot');data.qpos.set([p[0]+(kind==='hand'?.13:.3),p[1],Math.max(.12,p[2])],qa);data.qpos.set([1,0,0,0],qa+3);data.qvel.fill(0,va,va+6);}
  mj.mj_forward(model,data);obs=observe();explorer.begin(context(),obs);explorer.invalid=true;
  $('intervention').textContent='外部介入: '+n+' · 現在の試行は評価対象から除外';
}
async function boot(){
  mj=await loadMujoco({locateFile:path=>new URL('../../../vendor/mujoco/'+path,import.meta.url).href});setupModel();createScene();
  try{db=await openStore();const s=await readStore(db);if(s){restore(s);$('storage').textContent=`前回の個体を復元 · ${data.time.toFixed(1)} 秒`;}else $('storage').textContent='新しい v6 個体 · v5 の保存は保持';}
  catch(e){saveBlocked=true;$('storage').textContent='自動復元・保存を停止: '+e.message+'。書き出し可。保存を再開するには新規個体を選択。';}
  $('engine').textContent=`MuJoCo ${mj.mj_versionString()} · WASM / Three.js`;$('status').textContent=paused?'一時停止中':'実際の物理演算を実行中 · API利用・外部通信なし';
  document.querySelectorAll('button').forEach(b=>b.disabled=false);$('pause').textContent=paused?'再開':'一時停止';
  $('pause').onclick=()=>{paused=!paused;acc=0;$('pause').textContent=paused?'再開':'一時停止';$('status').textContent=paused?'一時停止中':'物理演算を実行中';if(paused)void persist();};
  $('assist').onchange=()=>{assistEnabled=$('assist').checked;explorer.invalid=true;};
  $('save').onclick=()=>void persist();
  $('reset').onclick=async()=>{if(!confirm('v6 の現在の個体を新規個体に置き換えます。残す場合は先に書き出してください。v5 の保存は保持されます。'))return;resetPhysics();saveBlocked=false;await persist();};
  $('export').onclick=()=>{const u=URL.createObjectURL(new Blob([JSON.stringify(snapshot())],{type:'application/json'})),a=document.createElement('a');a.href=u;a.download='homunculus06-state.json';a.click();setTimeout(()=>URL.revokeObjectURL(u),1000);};
  $('import').onclick=()=>$('file').click();
  $('file').onchange=async()=>{try{const f=$('file').files[0];if(!f)return;if(f.size>5e6)throw Error('ファイルが大きすぎます');const s=JSON.parse(await f.text());validate(s);restore(s);saveBlocked=false;await persist();$('status').textContent='保存ファイルを復元しました';}catch(e){$('status').textContent='読込失敗: '+e.message;}$('file').value='';};
  $('tohand').onclick=()=>intervene('hand');$('tofeet').onclick=()=>intervene('feet');$('impulse').onclick=()=>intervene('impulse');
  setInterval(()=>void persist(),5000);document.addEventListener('visibilitychange',()=>{acc=0;last=0;if(document.hidden)void persist();});window.addEventListener('pagehide',()=>void persist());
  // Read-only diagnostics and deterministic smoke hooks; enabled only by explicit test URL.
  if(new URLSearchParams(location.search).has('test'))window.homunculus={mj,model,data,get explorer(){return explorer;},snapshot,restore,persist,observe,intervene,step,setPaused(v){paused=v;acc=0;},get support(){return support();},get steps(){return steps;}};
  requestAnimationFrame(frame);
}
boot().catch(fail);

