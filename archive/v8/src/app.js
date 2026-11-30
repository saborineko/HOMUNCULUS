import loadMujoco from '../../../vendor/mujoco/mujoco.js';
import * as THREE from 'three';
import {OrbitControls} from '../../../vendor/three/OrbitControls.js';
import {XML,MODEL_ID,joints} from './model.js?v=8';
import {clamp} from './controller.js';
import {Goals,GOALS} from './goals.js?v=8';
import {openStore,readStore,writeStore,readV7} from './storage.js?v=8';

const $=id=>document.getElementById(id);
let mj,model,data,buffer,stateSpec,db,renderer,scene,camera,orbit,targetRing,meshes=[],explorer,bodyIds={},jointIds=[],rest=[],limits=[],qadr=[],vadr=[];
let paused=new URLSearchParams(location.search).has('test')&&new URLSearchParams(location.search).has('paused'),failed=false,acc=0,last=0,steps=0,uiLast=0,controlTick=0,obs,output=[],contacts=[],saveBlocked=false,saving=false;
const DT=.005,CONTROL_DT=.05,objectNames=['ball','block','small_block'];
const matrix=new THREE.Matrix4();
function support(){return 0;}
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
  return explorer.context(data);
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
function resetPhysics(pose='supine',retain=false){
  const previous=retain&&explorer?explorer.state():null;
  const autoNext=explorer?.autoNext??true;
  if(explorer)explorer.dispose();
  mj.mj_resetData(model,data);data.qpos[2]=.2;
  const a=pose==='prone'?Math.PI/2:-Math.PI/2;data.qpos.set([Math.cos(a/2),0,Math.sin(a/2),0],3);data.ctrl.fill(0);
  mj.mj_forward(model,data);for(let i=0;i<100;i++)mj.mj_step(model,data);
  explorer=new Goals(mj,model,joints);
  explorer.autoNext=autoNext;$('autonext').checked=autoNext;
  if(previous){explorer.memory=previous.memory;explorer.trials=previous.trials;explorer.reuses=previous.reuses;explorer.recoveries=previous.recoveries;explorer.bestStandingSeconds=previous.bestStandingSeconds;explorer.rng.s=previous.rng;}
  controlTick=0;steps=100;acc=0;obs=observe();output=Array.from(data.ctrl);explorer.begin(data);
}
function step(){
  if(!explorer.plan){if(!explorer.pending)explorer.begin(data);while(!explorer.searchOne()){};output=explorer.control(explorer.plan,0);data.ctrl.set(output);}
  data.xfrc_applied.fill(0);
  mj.mj_step(model,data);steps++;controlTick++;
  if(controlTick>=10){
    controlTick=0;obs=observe();
    if(!Array.from(data.qpos).every(Number.isFinite)||!Number.isFinite(obs.speed)||obs.speed>1e8)throw Error('物理状態が不安定です。保存は上書きせず停止しました。');
    explorer.advance(data,CONTROL_DT);if(explorer.plan){output=explorer.control(explorer.plan,explorer.elapsed);data.ctrl.set(output);}
  }
}
function snapshot(){
  mj.mj_getState(model,data,buffer,stateSpec);
  return {version:8,model:MODEL_ID,engine:mj.mj_versionString(),savedAt:Date.now(),physics:Array.from(buffer.GetView()),explorer:explorer.state(),controlTick,steps};
}
function validate(s){
  const finiteArray=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(Number.isFinite);
  const e=s?.explorer;
  if(s?.version!==8||s.model!==MODEL_ID||s.engine!==mj.mj_versionString()||!finiteArray(s.physics,buffer.GetView().length)||!e||!Array.isArray(e.memory)||e.memory.length>128||!Number.isInteger(e.rng)||!Number.isInteger(s.steps)||s.steps<0||!Number.isInteger(s.controlTick)||s.controlTick>9||s.controlTick<0)throw Error('この版で読めない保存です。以前の保存は各旧版で開いてください。');
  const knots=k=>Array.isArray(k)&&k.length===3&&k.every(row=>finiteArray(row,joints.length)&&row.every((v,i)=>v>=limits[i][0]-.01&&v<=limits[i][1]+.01));
  const plan=p=>p===null||p&&finiteArray(p.start,joints.length)&&knots(p.knots);
  if(!plan(e.plan)||!plan(e.previous)||!finiteArray(e.initialContext,context().length)||!Array.isArray(e.records)||e.records.length>180||!e.records.every(r=>Number.isFinite(r.time)&&Number.isFinite(r.reward))||!['elapsed','initialScore','trials','reuses','predictions','standingSeconds','bestStandingSeconds','recoveries','peakPelvis','peakHead','lastReward'].every(k=>Number.isFinite(e[k]))||typeof e.hadFallen!=='boolean'||typeof e.invalid!=='boolean'||e.elapsed<0||e.elapsed>.301||!e.memory.every(m=>finiteArray(m.context,context().length)&&knots(m.knots)&&Number.isFinite(m.gain)&&m.executedDuration===.3&&Array.isArray(m.executed)&&m.executed.length===6&&m.executed.every(row=>finiteArray(row,joints.length))))throw Error('保存の運動記憶が不正です');
  const optionalDistance=v=>v===null||Number.isFinite(v)&&v>=0;
  if(!Object.hasOwn(GOALS,e.task)||typeof e.autoNext!=='boolean'||typeof e.contactAchieved!=='boolean'||typeof e.approachAchieved!=='boolean'||!['nearSeconds','fallenSeconds','footContactSeconds'].every(k=>Number.isFinite(e[k])&&e[k]>=0)||!optionalDistance(e.initialDistance)||!optionalDistance(e.closestDistance)||e.targetContext!==null&&!finiteArray(e.targetContext,2)||!Array.isArray(e.events)||e.events.length>60||!e.events.every(v=>Number.isFinite(v.time)&&Object.hasOwn(GOALS,v.from)&&Object.hasOwn(GOALS,v.to)&&typeof v.reason==='string'&&v.reason.length<200)||!e.memory.every(m=>Object.hasOwn(GOALS,m.task??'recover')&&(m.target==null||finiteArray(m.target,2))))throw Error('保存の目標状態が不正です');
}
function upgradeV7(s){
  if(s?.version!==7)return s;
  const defaults=new Goals(mj,model,joints);let goalState;
  try{goalState=defaults.state();}finally{defaults.dispose();}
  return {...s,version:8,explorer:{...goalState,...s.explorer,task:'recover',autoNext:true,nearSeconds:0,fallenSeconds:0,footContactSeconds:0,contactAchieved:false,approachAchieved:false,events:[],targetContext:null,initialDistance:null,closestDistance:null}};
}
function restore(s){
  s=upgradeV7(s);
  validate(s);mj.mj_setState(model,data,s.physics,stateSpec);mj.mj_forward(model,data);
  explorer.restore(s.explorer);controlTick=s.controlTick;steps=s.steps;$('autonext').checked=explorer.autoNext;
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
  targetRing=new THREE.Mesh(new THREE.RingGeometry(.14,.17,36),new THREE.MeshBasicMaterial({color:0xe8be78,side:THREE.DoubleSide,transparent:true,opacity:.8}));scene.add(targetRing);
  for(let i=0;i<model.ngeom;i++){
    const s=model.geom_size.slice(i*3,i*3+3),type=model.geom_type[i];let geometry;
    if(type===0)geometry=new THREE.PlaneGeometry(12,12);
    else if(type===2)geometry=new THREE.SphereGeometry(s[0],24,16);
    else if(type===3){geometry=new THREE.CapsuleGeometry(s[0],s[1]*2,6,16);geometry.rotateX(Math.PI/2);}
    else if(type===6)geometry=new THREE.BoxGeometry(...Array.from(s,v=>v*2));
    else throw Error('非対応の形状 '+type);
    const c=model.geom_rgba.slice(i*4,i*4+4),mesh=new THREE.Mesh(geometry,new THREE.MeshStandardMaterial({color:new THREE.Color(c[0],c[1],c[2]),roughness:.6,metalness:.08,transparent:c[3]<1,opacity:c[3],depthWrite:c[3]===1}));
    mesh.castShadow=type!==0&&c[3]===1;mesh.receiveShadow=c[3]===1;meshes.push(mesh);scene.add(mesh);
    if(c[3]<1&&c[3]>.1){const edge=new THREE.LineSegments(new THREE.EdgesGeometry(geometry),new THREE.LineBasicMaterial({color:0x4a7179,transparent:true,opacity:.25}));mesh.add(edge);}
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
  const ball=bodyPos('ball');targetRing.position.set(ball[0],ball[1],.004);
  orbit.update();renderer.render(scene,camera);
}
function chart(id,values,color,min,max){
  const c=$(id),dpr=Math.min(devicePixelRatio,2),w=c.clientWidth,h=id==='motors'?95:85;c.style.height=h+'px';c.width=w*dpr;c.height=h*dpr;const ctx=c.getContext('2d');ctx.scale(dpr,dpr);ctx.strokeStyle='#344b59';ctx.beginPath();ctx.moveTo(0,h/2);ctx.lineTo(w,h/2);ctx.stroke();ctx.fillStyle=color;ctx.strokeStyle=color;
  if(id==='motors'){values.forEach((v,i)=>{const x=i*w/values.length,y=h/2-v*(h*.35);ctx.fillRect(x+1,Math.min(y,h/2),w/values.length-3,Math.max(1,Math.abs(y-h/2)));});}
  else if(values.length>1){ctx.beginPath();values.forEach((v,i)=>{const x=i*w/(values.length-1),y=h-8-(v-min)/(max-min)*(h-16);i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();}
}
function ui(){
  $('metrics').innerHTML=[['物理時間',data.time.toFixed(1)+' s'],['実接触',data.ncon],['骨盤の高さ',obs.root[2].toFixed(2)+' m'],['立位の最長維持',explorer.bestStandingSeconds.toFixed(1)+' s']].map(([k,v])=>`<div class="metric"><b>${v}</b><span>${k}</span></div>`).join('');
  const ground=explorer.groundSupport(data);$('phase').textContent=explorer.standingSeconds>0?'立位を計測中':obs.root[2]>.45?'身体を持ち上げ中':'床からの回復を探索';$('action').textContent=explorer.pending?`予測 ${explorer.round*explorer.population+explorer.index}/${explorer.population*explorer.rounds}`:explorer.mode;
  $('support').textContent=`外力補助 0% · 手の接地 ${ground.hands} / 足の接地 ${ground.feet}`;
  $('touch').textContent=`手と物体 ${obs.handContacts} / 足と物体 ${obs.footObjectContacts} · 接触箇所が琥珀色に点灯`;
  $('learning').textContent=`実行 ${explorer.trials} · 記憶 ${explorer.memory.length}/128 · 記憶候補 ${explorer.reuses} · 予測 ${explorer.predictions} · 回復達成 ${explorer.recoveries}`;
  $('recovery').textContent=`実測の最高: 腰 ${explorer.peakPelvis.toFixed(2)} m / 頭 ${explorer.peakHead.toFixed(2)} m。回復達成＝転倒後に両足接地の立位を2秒維持。`;
  $('goal').textContent=GOALS[explorer.task];
  const t=explorer.target(data);$('target').textContent=`ボールまで ${t.distance.toFixed(2)} m · 足との隙間 ${t.gap.toFixed(2)} m · 実接触 ${explorer.footContactSeconds.toFixed(2)} s`;
  $('goals').innerHTML=[['recover','立位を2秒維持',explorer.recoveries>0],['approach','ボールに近づく',explorer.approachAchieved],['touch','足で触れる',explorer.contactAchieved]].map(([key,label,done])=>`<li class="${explorer.task===key?'active':''}"><span>${done?'✓':'○'}</span>${label}${explorer.task===key?' ← 現在':''}</li>`).join('');
  $('goalhistory').textContent=explorer.events.slice(-2).map(e=>`${e.time.toFixed(1)}s ${e.reason}`).join(' / ');
  chart('motors',output.map((v,i)=>v-rest[i]),'#8fcebd',-1,1);chart('history',explorer.records.map(r=>r.reward),'#dcb277',0,6);
}
function fail(e){failed=true;paused=true;saveBlocked=true;$('fatal').hidden=false;$('fatal').textContent='起動・実行できません: '+e.message+'。v5 は上のリンクから引き続き利用できます。';$('engine').textContent='停止 / エラー';$('status').textContent=e.message;console.error(e);}
function frame(t){
  if(failed)return;
  try{const elapsed=last?Math.min(.1,(t-last)/1000):0;last=t;if(!paused){const until=performance.now()+12;if(!explorer.plan){acc=0;if(!explorer.pending)explorer.begin(data);do{explorer.searchOne();}while(explorer.pending&&performance.now()<until);if(explorer.plan){output=explorer.control(explorer.plan,0);data.ctrl.set(output);}}else{acc=Math.min(acc+elapsed*Number($('speed').value),.5);while(acc>=DT&&performance.now()<until&&explorer.plan){step();acc-=DT;}}}draw();if(t-uiLast>180){uiLast=t;ui();}requestAnimationFrame(frame);}catch(e){fail(e);}
}
function intervene(kind){
  const n=$('object').value,id=bodyIds[n],j=model.body_jntadr[id],qa=model.jnt_qposadr[j],va=model.jnt_dofadr[j];
  if(kind==='impulse')data.qvel[va]+=.8;
  else{
    const oldQ=Array.from(data.qpos.slice(qa,qa+7)),oldV=Array.from(data.qvel.slice(va,va+6));
    const p=kind==='home'?[.2,.2,.12]:bodyPos(kind==='hand'?'Lpalm':'Lfoot');let placed=false;
    // Try collision-free placements, never spawn an object inside a limb.
    for(let radius=.24;radius<=1.5&&!placed;radius+=.14)for(let k=0;k<12&&!placed;k++){
      const angle=k*Math.PI/6;data.qpos.set([clamp(p[0]+Math.cos(angle)*radius,-2.1,2.1),clamp(p[1]+Math.sin(angle)*radius,-2.1,2.1),clamp(p[2],.15,2.6)],qa);data.qpos.set([1,0,0,0],qa+3);data.qvel.fill(0,va,va+6);mj.mj_forward(model,data);
      const cv=data.contact;let overlap=false;try{for(let i=0;i<data.ncon;i++){const c=cv.get(i);try{if(Array.from(c.geom).some(g=>model.geom_bodyid[g]===id)&&c.dist<.005)overlap=true;}finally{c.delete();}}}finally{cv.delete();}placed=!overlap;
    }
    if(!placed){data.qpos.set(oldQ,qa);data.qvel.set(oldV,va);mj.mj_forward(model,data);$('intervention').textContent='安全に置ける場所がありません。元の位置を保持しました。';return;}
  }
  mj.mj_forward(model,data);obs=observe();explorer.plan=null;explorer.pending=null;explorer.previous=null;explorer.onIntervention(data,n==='ball');explorer.begin(data);
  $('intervention').textContent='外部介入: '+n+' · 現在の試行は評価対象から除外';
}
async function boot(){
  mj=await loadMujoco({locateFile:path=>new URL('../../../vendor/mujoco/'+path,import.meta.url).href});setupModel();createScene();
  try{db=await openStore();const saved=await readStore(db),legacy=saved?null:await readV7(),s=saved||legacy;if(s){restore(s);$('storage').textContent=`${legacy?'v7 の個体を引き継ぎ（元の保存は保持）':'前回の個体を復元'} · ${data.time.toFixed(1)} 秒`;}else $('storage').textContent='新しい v8 個体 · 旧版の保存は保持';}
  catch(e){saveBlocked=true;$('storage').textContent='自動復元・保存を停止: '+e.message+'。書き出し可。保存を再開するには新規個体を選択。';}
  $('engine').textContent=`MuJoCo ${mj.mj_versionString()} · WASM / Three.js`;$('status').textContent=paused?'一時停止中':'実際の物理演算を実行中 · API利用・外部通信なし';
  document.querySelectorAll('button').forEach(b=>b.disabled=false);$('pause').textContent=paused?'再開':'一時停止';
  $('pause').onclick=()=>{paused=!paused;acc=0;$('pause').textContent=paused?'再開':'一時停止';$('status').textContent=paused?'一時停止中':'物理演算を実行中';if(paused)void persist();};
  $('save').onclick=()=>void persist();
  $('reset').onclick=async()=>{if(!confirm('v8 の現在の個体を新規個体に置き換えます。先に書き出すと残せます。旧版の保存は保持します。'))return;resetPhysics();saveBlocked=false;await persist();};
  $('autonext').onchange=()=>{explorer.autoNext=$('autonext').checked;if(!explorer.autoNext)explorer.setTask('recover',data,'自動進行を手動で停止');explorer.plan=null;explorer.pending=null;explorer.previous=null;void persist();};
  $('retry').onclick=()=>{resetPhysics($('pose').value,true);$('status').textContent='手動で寝姿勢へ戻しました。運動記憶は保持。';void persist();};
  $('export').onclick=()=>{const u=URL.createObjectURL(new Blob([JSON.stringify(snapshot())],{type:'application/json'})),a=document.createElement('a');a.href=u;a.download='homunculus08-state.json';a.click();setTimeout(()=>URL.revokeObjectURL(u),1000);};
  $('import').onclick=()=>$('file').click();
  $('file').onchange=async()=>{try{const f=$('file').files[0];if(!f)return;if(f.size>5e6)throw Error('ファイルが大きすぎます');const s=upgradeV7(JSON.parse(await f.text()));validate(s);restore(s);saveBlocked=false;await persist();$('status').textContent='保存ファイルを復元しました';}catch(e){$('status').textContent='読込失敗: '+e.message;}$('file').value='';};
  $('tohand').onclick=()=>intervene('hand');$('tofeet').onclick=()=>intervene('feet');$('impulse').onclick=()=>intervene('impulse');$('objecthome').onclick=()=>intervene('home');
  $('overview').onclick=()=>{camera.position.set(6,-7,6);orbit.target.set(0,0,.7);orbit.update();};
  setInterval(()=>void persist(),5000);document.addEventListener('visibilitychange',()=>{acc=0;last=0;if(document.hidden)void persist();});window.addEventListener('pagehide',()=>void persist());
  // Read-only diagnostics and deterministic smoke hooks; enabled only by explicit test URL.
  if(new URLSearchParams(location.search).has('test'))window.homunculus={mj,model,data,get explorer(){return explorer;},snapshot,restore,persist,observe,intervene,step,resetPhysics,setPaused(v){paused=v;acc=0;},get support(){return support();},get steps(){return steps;}};
  requestAnimationFrame(frame);
}
boot().catch(fail);

