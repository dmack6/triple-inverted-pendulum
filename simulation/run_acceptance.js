'use strict';
// node run_acceptance.js [out.json]  - runs the acceptance gate over the review test matrix.
const fs=require('fs'),path=require('path');
global.window=global;
eval(fs.readFileSync(path.join(__dirname,'model.js'),'utf8').replace('const TIP_MODEL','global.TIP_MODEL'));
const {evaluate}=require('./acceptance.js');
const cases=[['nominal',{}],['mass -10%',{mass:0.9}],['mass +10%',{mass:1.1}],['mass +20%',{mass:1.2}],
 ['joint friction 150%',{friction:1.5}],['joint friction 200%',{friction:2}],['joint friction 300%',{friction:3}]];
for(const l of [1,2,3,4,5,6,7,8]) cases.push([`drive lag ${l} ms`,{lag:l/1000}]);
for(const d of [0,1,2,3,3.5,4]) cases.push([`sensor delay ${d} ms`,{sensorDelay:d/1000}]);
cases.push(['drive lag 3 ms, no compensation',{lead:0}]);
const out={scope:'Browser-simulator physics, 30 s runs; pass = last 10 s continuously in BALANCE with every link peak <= 5 deg and RMS <= 3 deg. Default drive lag 3 ms with LAG_COMP_S 3 ms. Software evidence only.',results:[]};
for(const [name,o] of cases){const r=evaluate(TIP_MODEL,o);out.results.push({name,...r});
 console.log((r.ok?'PASS ':'FAIL ')+name.padEnd(34)+(r.failure||r.reason||'')+'  peak '+r.peak_deg.map(x=>x.toFixed(2)).join('/')+'  rms '+r.rms_deg.map(x=>x.toFixed(2)).join('/'));}
if(process.argv[2]) fs.writeFileSync(process.argv[2],JSON.stringify(out,null,1));
