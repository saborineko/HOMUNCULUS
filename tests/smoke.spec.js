import {test,expect} from '@playwright/test';
import fs from 'node:fs/promises';
test('lifetime controller uses real WASM, accumulates experience and restores all learning state',async({page})=>{
  const errors=[],requests=[],wasm=[];page.on('pageerror',e=>errors.push(e.message));page.on('request',r=>requests.push(r.url()));page.on('response',r=>{if(r.url().endsWith('.wasm'))wasm.push({status:r.status(),type:r.headers()['content-type']});});
  await page.goto('./?test');await page.waitForFunction(()=>window.homunculus?.data.time>.6);
  await expect(page.locator('#engine')).toContainText('MuJoCo 4.0.1');expect(wasm[0]).toEqual({status:200,type:'application/wasm'});
  await page.locator('#pause').click();const frozen=await page.evaluate(()=>homunculus.data.time);await page.waitForTimeout(150);expect(await page.evaluate(()=>homunculus.data.time)).toBe(frozen);
  const report=await page.evaluate(()=>{
    const h=homunculus;localStorage.setItem('HOMUNCULUS.v5.autosave','v5-sentinel');h.resetPhysics('supine');
    const start=h.explorer.sense(h.data);let maxRootForce=0;
    for(let i=0;i<1800;i++){h.step();maxRootForce=Math.max(maxRootForce,...Array.from(h.data.xfrc_applied,Math.abs));}
    const e=h.explorer,end=e.sense(h.data),support=e.groundSupport(h.data);
    const s=h.snapshot();h.restore(s);const exact=JSON.stringify(s.physics)===JSON.stringify(h.snapshot().physics);
    for(let i=0;i<60;i++)h.step();const next=Array.from(h.data.qpos);h.restore(s);for(let i=0;i<60;i++)h.step();const delta=Math.max(...next.map((v,i)=>Math.abs(v-h.data.qpos[i])));h.restore(s);
    let rejected=false;try{h.restore({...s,physics:[NaN]});}catch{rejected=true;}
    return {start,end,support,maxRootForce,time:h.data.time,trials:e.trials,memory:e.memory.length,archive:e.archive.entries.length,policySamples:e.policy.samples,counts:e.counts,metrics:e.sensors.metrics,predictions:e.predictions,reuses:e.reuses,recoveries:e.recoveries,bestStandingSeconds:e.bestStandingSeconds,peakHead:e.peakHead,task:e.task,events:e.events,exact,delta,rejected,finite:Array.from(h.data.qpos).every(Number.isFinite)};
  });
  expect(report.start.p[2]).toBeLessThan(.2);expect(report.start.h[2]).toBeLessThan(.2);expect(report.maxRootForce).toBe(0);expect(report.recoveries).toBeGreaterThanOrEqual(1);expect(report.bestStandingSeconds).toBeGreaterThanOrEqual(2);expect(report.memory).toBeGreaterThan(0);expect(report.predictions).toBeGreaterThan(100);expect(report.exact).toBe(true);expect(report.delta).toBeLessThan(1e-7);expect(report.rejected&&report.finite).toBe(true);
  expect(report.archive).toBeGreaterThan(0);expect(report.policySamples).toBeGreaterThan(100);expect(report.events.length).toBeGreaterThan(0);expect(report.task).not.toBe('complete');
  await page.evaluate(()=>homunculus.persist());const saved=await page.evaluate(()=>homunculus.snapshot());
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);const restored=await page.evaluate(()=>homunculus.snapshot());expect(restored.physics).toEqual(saved.physics);expect(restored.explorer).toEqual(saved.explorer);expect(await page.evaluate(()=>localStorage.getItem('HOMUNCULUS.v5.autosave'))).toBe('v5-sentinel');
  await page.waitForTimeout(200);await page.screenshot({path:'test-results/recovered-desktop.png',fullPage:true});
  await page.setViewportSize({width:390,height:844});await page.screenshot({path:'test-results/mobile.png',fullPage:true});expect(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth)).toBe(true);expect(errors).toEqual([]);expect(requests.every(u=>new URL(u).origin===new URL(page.url()).origin)).toBe(true);
  await fs.writeFile('test-results/recovery-browser.json',JSON.stringify({report,wasm,errors,sameOrigin:true},null,2));
});
test('objects stay in physical enclosure, placements do not overlap the body',async({page})=>{
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);
  const report=await page.evaluate(()=>{
    const h=homunculus,{mj,model,data:d}=h,body=n=>mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY.value,n);
    let overlaps=0,maxSpeed=0;
    for(const n of ['ball','block','small_block']){
      document.getElementById('object').value=n;
      for(const kind of ['hand','feet','home']){h.intervene(kind);const v=d.contact;try{for(let i=0;i<d.ncon;i++){const c=v.get(i);try{if(Array.from(c.geom).some(g=>model.geom_bodyid[g]===body(n))&&c.dist<0)overlaps++;}finally{c.delete();}}}finally{v.delete();}}
      const j=model.body_jntadr[body(n)],v=model.jnt_dofadr[j];d.qvel.set([15,12,18,0,0,0],v);
    }
    // Stress only the physical enclosure, with no controller or position wrapping.
    let escaped=false;
    for(let i=0;i<2000;i++){
      mj.mj_step(model,d);
      if(i%10===0)for(const n of ['ball','block','small_block']){const p=Array.from(d.xpos.slice(body(n)*3,body(n)*3+3));if(Math.abs(p[0])>2.72||Math.abs(p[1])>2.72||p[2]>3.13||p[2]<-.05)escaped=true;}
    }
    h.intervene('home');return {overlaps,escaped,finite:Array.from(d.qpos).every(Number.isFinite)};
  });expect(report.overlaps).toBe(0);expect(report.escaped).toBe(false);expect(report.finite).toBe(true);
  await page.locator('#overview').click();await page.screenshot({path:'test-results/arena.png',fullPage:true});await fs.writeFile('test-results/objects.json',JSON.stringify(report,null,2));
});
test('periodic autosave, file restore, invalid record protection, and v6 storage isolation',async({page})=>{
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);
  await page.evaluate(async()=>{const r=indexedDB.open('HOMUNCULUS.v6.mujoco',1);await new Promise((res,rej)=>{r.onupgradeneeded=()=>r.result.createObjectStore('states');r.onerror=rej;r.onsuccess=res;});const db=r.result;await new Promise((res,rej)=>{const tx=db.transaction('states','readwrite');tx.objectStore('states').put({version:6,sentinel:'keep'},'autosave');tx.oncomplete=res;tx.onerror=rej;});db.close();});
  await expect(page.locator('#storage')).toContainText('自動保存済み',{timeout:8000});const saved=await page.evaluate(()=>homunculus.snapshot());
  await page.locator('#file').setInputFiles({name:'state.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(saved))});await expect(page.locator('#status')).toHaveText('保存ファイルを復元しました');expect((await page.evaluate(()=>homunculus.snapshot())).physics).toEqual(saved.physics);
  const malformed=structuredClone(saved);malformed.explorer.sensors.last={root:[0,0,0],objects:[],palms:[]};await page.locator('#file').setInputFiles({name:'invalid-sensors.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(malformed))});await expect(page.locator('#status')).toContainText('読込失敗');expect((await page.evaluate(()=>homunculus.snapshot())).physics).toEqual(saved.physics);
  await page.locator('#file').setInputFiles({name:'old.json',mimeType:'application/json',buffer:Buffer.from('{"version":6}')});await expect(page.locator('#status')).toContainText('読込失敗');
  await page.evaluate(async()=>{const {openStore,writeStore}=await import('./src/storage.js');const db=await openStore();await writeStore(db,{version:999,preserve:'invalid sentinel'});db.close();});
  await page.reload();await page.waitForFunction(()=>window.homunculus);await expect(page.locator('#storage')).toContainText('自動復元・保存を停止');await page.evaluate(()=>homunculus.persist());
  const records=await page.evaluate(async()=>{const {openStore,readStore}=await import('./src/storage.js');const db=await openStore(),v7=await readStore(db);db.close();const r=indexedDB.open('HOMUNCULUS.v6.mujoco',1);await new Promise(res=>r.onsuccess=res);const v6=await readStore(r.result);r.result.close();return {v7,v6};});expect(records).toEqual({v7:{version:999,preserve:'invalid sentinel'},v6:{version:6,sentinel:'keep'}});
});
test('old versions remain usable',async({page})=>{
  const errors=[];page.on('pageerror',e=>errors.push(e.message));await page.goto('./v5.html');await expect(page).toHaveTitle(/HOMUNCULUS 05/);await expect(page.locator('#status')).not.toHaveText('初期化');
  await page.goto('./v6.html?test&paused');await page.waitForFunction(()=>window.homunculus);await expect(page).toHaveTitle(/HOMUNCULUS 06/);expect(await page.evaluate(()=>homunculus.snapshot().version)).toBe(6);expect(errors).toEqual([]);
  await page.goto('./v7.html?test&paused');await page.waitForFunction(()=>window.homunculus);await expect(page).toHaveTitle(/HOMUNCULUS 07/);expect(await page.evaluate(()=>homunculus.snapshot().version)).toBe(7);expect(errors).toEqual([]);
  await page.goto('./v8.html?test&paused');await page.waitForFunction(()=>window.homunculus);await expect(page).toHaveTitle(/HOMUNCULUS 08/);expect(await page.evaluate(()=>homunculus.snapshot().version)).toBe(8);expect(errors).toEqual([]);
  await page.goto('./v9.html?test&paused');await page.waitForFunction(()=>window.homunculus);await expect(page).toHaveTitle(/HOMUNCULUS 09/);expect(await page.evaluate(()=>homunculus.snapshot().version)).toBe(9);expect(errors).toEqual([]);
});
test('v7 individual and motor memories migrate without modifying the original save',async({page})=>{
  await page.goto('./v7.html?test&paused');await page.waitForFunction(()=>window.homunculus);
  const legacy=await page.evaluate(async()=>{for(let i=0;i<360;i++)homunculus.step();await homunculus.persist();return homunculus.snapshot();});
  const original=await page.evaluate(async()=>{const {readV7}=await import('./src/storage.js?v=8');return readV7();});
  expect(legacy.explorer.memory.length).toBeGreaterThan(0);
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);await expect(page.locator('#storage')).toContainText('v7 の個体を引き継ぎ');
  const migrated=await page.evaluate(()=>homunculus.snapshot());expect(migrated.version).toBe(10);expect(migrated.physics).toEqual(legacy.physics);expect(migrated.explorer.memory).toEqual(legacy.explorer.memory);expect(migrated.explorer.trials).toBe(legacy.explorer.trials);expect(migrated.explorer.development).toBe(1);
  const untouched=await page.evaluate(async()=>{const {readV7}=await import('./src/storage.js?v=8');return readV7();});expect(untouched).toEqual(original);
  await page.evaluate(()=>homunculus.persist());await page.reload();await page.waitForFunction(()=>window.homunculus);expect((await page.evaluate(()=>homunculus.snapshot())).physics).toEqual(legacy.physics);await expect(page.locator('#storage')).toContainText('前回の個体を復元');
  const learned=await page.evaluate(()=>homunculus.explorer.policy.samples);await page.getByText('記憶を残して身体だけ再試行',{exact:true}).click();await page.locator('#retry').click();expect(await page.evaluate(()=>homunculus.explorer.policy.samples)).toBe(learned);
});
test('v8 migration preserves the original individual and initializes a continuing learner',async({page})=>{
  await page.goto('./v8.html?test&paused');await page.waitForFunction(()=>window.homunculus);await page.evaluate(()=>homunculus.persist());const old=await page.evaluate(()=>homunculus.snapshot());
  const original=await page.evaluate(async()=>{const {readV8}=await import('./src/storage.js?v=9');return readV8();});
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);await expect(page.locator('#storage')).toContainText('v8 の個体を引き継ぎ');const s=await page.evaluate(()=>homunculus.snapshot());expect(s.physics).toEqual(old.physics);expect(s.explorer.memory).toEqual(old.explorer.memory);expect(s.explorer.development).toBe(1);
  const preserved=await page.evaluate(async()=>{const {readV8}=await import('./src/storage.js?v=9');return readV8();});expect(preserved).toEqual(original);
});

test('v9 migration preserves physics, weights and the original save while revalidating confidence',async({page})=>{
  await page.goto('./v9.html?test&paused');await page.waitForFunction(()=>window.homunculus);await page.evaluate(async()=>{for(let i=0;i<120;i++)homunculus.step();await homunculus.persist();});const old=await page.evaluate(()=>homunculus.snapshot());
  const original=await page.evaluate(async()=>{const {readV9}=await import('./src/storage.js');return readV9();});
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);await expect(page.locator('#storage')).toContainText('v9 の個体を引き継ぎ');const s=await page.evaluate(()=>homunculus.snapshot());expect(s.version).toBe(10);expect(s.physics).toEqual(old.physics);expect(s.explorer.policy).toEqual(old.explorer.policy);expect(s.explorer.world).toEqual(old.explorer.world);expect(s.explorer.archive.entries.map(e=>e.samples)).toEqual(old.explorer.archive.entries.map(e=>e.samples));expect(s.explorer.archive.entries.every(e=>e.reproductions===0)).toBe(true);expect(s.explorer.bodyDevelopment.data.episodes.stand.count).toBe(0);
  const preserved=await page.evaluate(async()=>{const {readV9}=await import('./src/storage.js');return readV9();});expect(preserved).toEqual(original);
  await page.evaluate(()=>homunculus.persist());await page.reload();await page.waitForFunction(()=>window.homunculus);expect((await page.evaluate(()=>homunculus.snapshot())).explorer).toEqual(s.explorer);
});
