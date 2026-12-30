const path=require('path');const dir=path.join(__dirname,'../../simulation/')+'/';
const M=require(dir+'model.js');M.fold=require(dir+'sequence_model.js');
const {Simulation}=require(dir+'physics.js');const fs=require('fs');
const seed=process.argv[2]?+process.argv[2]:0;
const s=new Simulation(M,seed?{realism:true,seed,factors:{scatter:0.25}}:{});const c=s.ctl;const rows=[];let pend=null;
const est=c.estimate.bind(c),cmd=c.command.bind(c);
c.estimate=(th,x,v)=>{rows.push([th[0],th[1],th[2],x,v]);return est(th,x,v);};
let depth=0;c.command=()=>{depth++;const r=cmd();depth--;if(depth>0)return r;rows[rows.length-1].push(r,['IDLE','SWING','BALANCE','BRAKE','SETTLE','FOLD','HOLD'].indexOf(c.mode),pend===null?0:pend);pend=null;return r;};
let up=0,st=false;
while(s.t<30&&!s.failure){s.step();if(c.mode==='BALANCE'&&!st){up+=.004;if(up>3){pend=1;/* event applied before next estimate */ c.startFold(true);st=true;}}}
fs.writeFileSync(path.join(__dirname,'rec.txt'),rows.length+'\n'+rows.map(r=>r.map(v=>v.toPrecision(17)).join(' ')).join('\n'));
console.log('steps',rows.length,'final mode',c.mode,c.pose,s.failure||'');
