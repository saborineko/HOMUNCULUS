export const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
export class RNG {
  constructor(seed=42){this.s=seed>>>0||1;}
  next(){let x=this.s;x^=x<<13;x^=x>>>17;x^=x<<5;this.s=x>>>0;return this.s/4294967296;}
  signed(){return 2*this.next()-1;}
}
export class Explorer {
  constructor(n){this.rng=new RNG();this.n=n;this.memory=[];this.records=[];this.trials=0;this.reuses=0;this.choice=null;this.mode='探索';this.elapsed=0;this.sum=0;this.samples=0;this.invalid=false;this.lastReward=0;}
  distance(a,b){return a.reduce((s,x,i)=>s+(x-b[i])**2,0)/a.length;}
  begin(context,obs){
    this.context=context.slice();this.origin=obs.objects.map(p=>p.slice());this.startXY=obs.root.slice(0,2);this.elapsed=0;this.sum=0;this.samples=0;this.objectTouch=false;this.invalid=false;
    const near=this.memory.map((m,i)=>({i,d:this.distance(context,m.context),m})).sort((a,b)=>a.d-b.d).slice(0,10);
    const eligible=near.filter(v=>v.d<.18).sort((a,b)=>(b.m.reward-.7*b.d)-(a.m.reward-.7*a.d));
    this.choice=null;
    if(eligible.length&&this.rng.next()<.65){
      const picked=eligible[Math.floor(this.rng.next()*Math.min(3,eligible.length))];
      this.primitive=structuredClone(picked.m.primitive);this.choice=picked.i;this.reuses++;picked.m.visits++;
      if(this.rng.next()<.5){this.mode='記憶の変異';this.primitive.offset=this.primitive.offset.map(x=>clamp(x+this.rng.signed()*.14,-.7,.7));this.choice=null;}else this.mode='記憶の再利用';
    }else{
      this.mode='新しい運動の探索';this.primitive={offset:Array.from({length:this.n},()=>this.rng.signed()*.55),amp:Array.from({length:this.n},()=>this.rng.next()*.25),phase:Array.from({length:this.n},()=>this.rng.next()*Math.PI*2),frequency:.3+this.rng.next()*.9};
    }
  }
  output(rest,limits){return rest.map((v,i)=>clamp(v+this.primitive.offset[i]+this.primitive.amp[i]*Math.sin(this.elapsed*this.primitive.frequency*2*Math.PI+this.primitive.phase[i]),limits[i][0],limits[i][1]));}
  observe(dt,obs,context,effort){
    this.elapsed+=dt;this.samples++;
    this.objectTouch ||= obs.objectContacts>0;
    // Explicit designer objective, gradually shifts weight from supported posture to interaction.
    const develop=clamp(obs.time/180,0,1);
    const posture=.65*clamp(obs.root[2]/1.02,0,1)+.35*clamp(obs.upright,0,1);
    const interaction=Math.min(1,obs.handContacts*.25+obs.footObjectContacts*.15);
    this.sum+=posture*(1-.35*develop)+develop*.25*interaction-.025*effort-.001*Math.min(50,obs.speed);
    if(this.elapsed<1.2)return false;
    const moved=this.objectTouch?Math.min(.4,obs.objects.reduce((s,p,i)=>s+Math.hypot(p[0]-this.origin[i][0],p[1]-this.origin[i][1]),0)):0;
    const travel=Math.min(.3,Math.hypot(obs.root[0]-this.startXY[0],obs.root[1]-this.startXY[1]));
    const reward=this.sum/this.samples+develop*(moved*.6+travel*.15);
    if(!this.invalid&&obs.time>2){
      this.trials++;this.lastReward=reward;
      if(this.choice!==null){const m=this.memory[this.choice];m.reward=.75*m.reward+.25*reward;}
      else{
        this.memory.push({context:this.context.slice(),primitive:structuredClone(this.primitive),reward,visits:1});
        if(this.memory.length>160){ // Evict the weakest entry among the oldest half, retaining recent diversity.
          let k=0;for(let i=1;i<80;i++)if(this.memory[i].reward<this.memory[k].reward)k=i;this.memory.splice(k,1);
        }
      }
      this.records.push({time:obs.time,reward,mode:this.mode});if(this.records.length>180)this.records.shift();
    }
    this.begin(context,obs);return true;
  }
  state(){const o=structuredClone({...this});o.rng=this.rng.s;return o;}
  restore(o){Object.assign(this,structuredClone(o));this.rng=new RNG(o.rng);}
}
