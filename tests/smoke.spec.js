import {test,expect} from '@playwright/test';
import fs from 'node:fs/promises';
test('official WASM, contact dynamics, exploration, complete resume, and v5 isolation',async({page})=>{
  const errors=[],requests=[],wasm=[];page.on('pageerror',e=>errors.push(e.message));page.on('request',r=>requests.push(r.url()));page.on('response',r=>{if(r.url().endsWith('.wasm'))wasm.push({status:r.status(),type:r.headers()['content-type']});});
  await page.goto('./?test');
  await page.waitForFunction(()=>window.homunculus?.data.time>.1);
  await expect(page.locator('#engine')).toContainText('MuJoCo 4.0.1');
  expect(wasm).toEqual([{status:200,type:'application/wasm'}]);
  await page.evaluate(()=>localStorage.setItem('HOMUNCULUS.v5.autosave','v5-isolation-sentinel'));
  await page.locator('#pause').click();
  const frozen=await page.evaluate(()=>homunculus.data.time);await page.waitForTimeout(300);expect(await page.evaluate(()=>homunculus.data.time)).toBe(frozen);
  const report=await page.evaluate(()=>{
    const h=homunculus,before=Array.from(h.data.qpos);for(let i=0;i<8000;i++)h.step();
    const after=Array.from(h.data.qpos),s=h.snapshot();h.restore(s);const exact=JSON.stringify(s.physics)===JSON.stringify(h.snapshot().physics);
    for(let i=0;i<240;i++)h.step();const next=Array.from(h.data.qpos);h.restore(s);for(let i=0;i<240;i++)h.step();const delta=Math.max(...next.map((v,i)=>Math.abs(v-h.data.qpos[i])));
    const orig=h.snapshot();let rejected=false;try{h.restore({...orig,physics:[NaN]});}catch{rejected=true;}
    const noMutation=JSON.stringify(orig.physics)===JSON.stringify(h.snapshot().physics);
    document.getElementById('object').value='ball';h.intervene('hand');const contact=h.observe();let objectContacts=contact.objectContacts;
    for(let i=0;i<400;i++){h.step();if(i%10===0)objectContacts=Math.max(objectContacts,h.observe().objectContacts);}
    return {version:h.mj.mj_versionString(),nq:h.model.nq,nu:h.model.nu,time:h.data.time,contacts:h.data.ncon,objectContacts,movement:Math.max(...after.map((v,i)=>Math.abs(v-before[i]))),trials:h.explorer.trials,memory:h.explorer.memory.length,reuses:h.explorer.reuses,exact,delta,rejected,noMutation,support:h.support,finite:Array.from(h.data.qpos).every(Number.isFinite)};
  });
  expect(report.nu).toBe(27);expect(report.movement).toBeGreaterThan(.01);expect(report.contacts).toBeGreaterThan(0);expect(report.objectContacts).toBeGreaterThan(0);expect(report.trials).toBeGreaterThan(20);expect(report.memory).toBeGreaterThan(5);expect(report.reuses).toBeGreaterThan(0);expect(report.exact).toBe(true);expect(report.delta).toBeLessThan(1e-7);expect(report.rejected&&report.noMutation&&report.finite).toBe(true);
  await page.evaluate(()=>homunculus.persist());
  const saved=await page.evaluate(()=>homunculus.snapshot());
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);
  const restored=await page.evaluate(()=>homunculus.snapshot());expect(restored.physics).toEqual(saved.physics);expect(restored.explorer).toEqual(saved.explorer);expect(await page.evaluate(()=>localStorage.getItem('HOMUNCULUS.v5.autosave'))).toBe('v5-isolation-sentinel');
  await expect(page.locator('#storage')).toContainText('前回の個体を復元');
  await page.screenshot({path:'test-results/desktop.png',fullPage:true});
  const longRun=await page.evaluate(()=>{const h=homunculus;while(h.data.time<190)h.step();return {time:h.data.time,support:h.support,finite:Array.from(h.data.qpos).every(Number.isFinite),trials:h.explorer.trials,memory:h.explorer.memory.length,contacts:h.data.ncon};});
  expect(longRun.support).toBe(0);expect(longRun.finite).toBe(true);expect(longRun.memory).toBeLessThanOrEqual(160);
  await page.locator('#speed').selectOption('8');await page.locator('#pause').click();const t=await page.evaluate(()=>homunculus.data.time);await expect.poll(()=>page.evaluate(()=>homunculus.data.time)).toBeGreaterThan(t+.2);await page.locator('#pause').click();
  await page.setViewportSize({width:390,height:844});await page.screenshot({path:'test-results/mobile.png',fullPage:true});expect(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth)).toBe(true);
  expect(errors).toEqual([]);expect(requests.every(u=>new URL(u).origin===new URL(page.url()).origin)).toBe(true);
  await fs.writeFile('test-results/evidence.json',JSON.stringify({report,longRun,wasm,errors,sameOriginRequests:true,restore:'exact complete integration state and motor memory',v5:'legacy localStorage sentinel unchanged'},null,2));
});
test('v5 archive still runs',async({page})=>{
  const errors=[];page.on('pageerror',e=>errors.push(e.message));await page.goto('./v5.html');await expect(page).toHaveTitle(/HOMUNCULUS 05/);await expect(page.locator('#status')).not.toHaveText('初期化');expect(errors).toEqual([]);
});
test('automatic interval save, file restore and corrupt-store quarantine',async({page})=>{
  await page.goto('./?test&paused');await page.waitForFunction(()=>window.homunculus);
  await page.evaluate(()=>{for(let i=0;i<650;i++)homunculus.step();});
  await expect(page.locator('#storage')).toContainText('自動保存済み',{timeout:8000});
  const saved=await page.evaluate(()=>homunculus.snapshot());
  await page.evaluate(()=>{for(let i=0;i<300;i++)homunculus.step();});
  await page.locator('#file').setInputFiles({name:'state.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(saved))});
  await expect(page.locator('#status')).toHaveText('保存ファイルを復元しました');expect((await page.evaluate(()=>homunculus.snapshot())).physics).toEqual(saved.physics);
  await page.locator('#file').setInputFiles({name:'wrong.json',mimeType:'application/json',buffer:Buffer.from('{"version":5}')});
  await expect(page.locator('#status')).toContainText('読込失敗');expect((await page.evaluate(()=>homunculus.snapshot())).physics).toEqual(saved.physics);
  await page.evaluate(async()=>{const {openStore,writeStore}=await import('./src/storage.js');const db=await openStore();await writeStore(db,{version:999,preserve:'corrupt sentinel'});db.close();});
  await page.reload();await page.waitForFunction(()=>window.homunculus);await expect(page.locator('#storage')).toContainText('自動復元・保存を停止');
  await page.evaluate(()=>homunculus.persist());
  const record=await page.evaluate(async()=>{const {openStore,readStore}=await import('./src/storage.js');const db=await openStore();const s=await readStore(db);db.close();return s;});
  expect(record).toEqual({version:999,preserve:'corrupt sentinel'});
});
