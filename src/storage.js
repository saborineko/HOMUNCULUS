export const DB_NAME='HOMUNCULUS.v10.body';
export function openStore(){return new Promise((resolve,reject)=>{
  const r=indexedDB.open(DB_NAME,1);
  r.onupgradeneeded=()=>r.result.createObjectStore('states');
  r.onsuccess=()=>{const db=r.result;db.onversionchange=()=>db.close();resolve(db);};r.onerror=()=>reject(r.error);r.onblocked=()=>reject(Error('別のタブが保存を使用中'));
});}
export function readStore(db){return new Promise((resolve,reject)=>{const r=db.transaction('states').objectStore('states').get('autosave');r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});}
export function writeStore(db,value){return new Promise((resolve,reject)=>{const tx=db.transaction('states','readwrite');tx.objectStore('states').put(value,'autosave');tx.oncomplete=resolve;tx.onerror=()=>reject(tx.error);tx.onabort=()=>reject(tx.error||Error('保存中断'));});}
async function readNamed(name){
  if(!indexedDB.databases)return undefined;
  const names=await indexedDB.databases();if(!names.some(d=>d.name===name))return undefined;
  const db=await new Promise((resolve,reject)=>{const r=indexedDB.open(name,1);r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});
  try{return await readStore(db);}finally{db.close();}
}
export const readV7=()=>readNamed('HOMUNCULUS.v7.recovery');
export const readV8=()=>readNamed('HOMUNCULUS.v8.goals');

export const readV9=()=>readNamed('HOMUNCULUS.v9.lifetime');
