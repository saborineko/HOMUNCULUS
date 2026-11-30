export const DB_NAME='HOMUNCULUS.v8.goals';
export function openStore(){return new Promise((resolve,reject)=>{
  const r=indexedDB.open(DB_NAME,1);
  r.onupgradeneeded=()=>r.result.createObjectStore('states');
  r.onsuccess=()=>{const db=r.result;db.onversionchange=()=>db.close();resolve(db);};r.onerror=()=>reject(r.error);r.onblocked=()=>reject(Error('別のタブが保存を使用中'));
});}
export function readStore(db){return new Promise((resolve,reject)=>{const r=db.transaction('states').objectStore('states').get('autosave');r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});}
export function writeStore(db,value){return new Promise((resolve,reject)=>{const tx=db.transaction('states','readwrite');tx.objectStore('states').put(value,'autosave');tx.oncomplete=resolve;tx.onerror=()=>reject(tx.error);tx.onabort=()=>reject(tx.error||Error('保存中断'));});}
export async function readV7(){
  if(!indexedDB.databases)return undefined;
  const names=await indexedDB.databases();if(!names.some(d=>d.name==='HOMUNCULUS.v7.recovery'))return undefined;
  const db=await new Promise((resolve,reject)=>{const r=indexedDB.open('HOMUNCULUS.v7.recovery',1);r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});
  try{return await readStore(db);}finally{db.close();}
}
