'use strict';
const {Simulation,wrap}=require('./physics.js');
// Prototype acceptance: 30 s total, final 10 s continuously balancing,
// peak absolute error <=5 degrees and RMS <=3 degrees for EACH link.
// This is a quantitative software gate, not an assertion of hardware validation.
function evaluate(m,opts={}){
 const s=new Simulation(m,opts),peak=[0,0,0],sum=[0,0,0];let n=0,continuous=true;
 for(let k=0;k<7500&&!s.failure;k++){
  s.step();if(s.t>=20){n++;continuous&&=s.ctl.mode==='BALANCE';
   for(let j=0;j<3;j++){const e=wrap(s.s[2+2*j])*180/Math.PI;peak[j]=Math.max(peak[j],Math.abs(e));sum[j]+=e*e;}}
 }
 const rms=sum.map(x=>Math.sqrt(x/Math.max(n,1)));
 return {ok:!s.failure&&n>=2499&&continuous&&peak.every(x=>x<=5)&&rms.every(x=>x<=3),
  mode:s.ctl.mode,reason:s.ctl.reason,failure:s.failure,peak_deg:peak,rms_deg:rms,
  duration_s:s.t,motor:s.maxRatio,max_cart_m:s.maxTravel};
}
module.exports={evaluate};
