/* NAP Longitudinal V2: offline research ONLY.
   No OpenPilot imports, live data, CAN, pedal output, device or deployment hooks.
   Run with node offline_comparison.js.
   Baseline is a simplified cruise handoff approximation, not production MPC.
   Both variants get the same imperfect grade estimate. Artificial plant uses
   one first-order lag and does not model actual Tesla brakes, leads or faults.
   Urgent and upper-bound inputs are externally asserted by the test.
   Results are not evidence of road safety or an integration-ready patch.
   Research baseline: openpilot 9f4a8c206bee; opendbc 063d01e8bc5.
*/
function clamp(x,lo,hi){return Math.max(lo,Math.min(hi,x))}
function assert(ok,msg){if(!ok)throw new Error(msg)}
function simulate({lag,grade,variant,scenario="cruise",noise=0}){
  // Artificial motor-load plant; NOT an OpenPilot implementation.
  const dt=.05,N=1200;let v=25.477,a=0,u=0,sumE=0,sumJ=0,maxJ=0,urgent=null,bound=null;
  for(let k=0;k<N;k++){
    const t=k*dt, disturbance=grade*Math.sin(t*2*Math.PI/12);
    const estimate=.7*grade*Math.sin((t-.25)*2*Math.PI/12);
    const target=t<20?25.477:t<40?27:25.477;
    const err=target-v;
    const observedA=a+noise*Math.sin(t*17);
    const request=clamp((variant==="baseline"?.4*err:.55*(err-.65*observedA))+estimate,-1,1);
    const mandatory=scenario==="urgent"&&k>=160&&k<200;
    const upper=scenario==="bound"&&k>=160&&k<200?-.7:1;
    const demand=clamp(mandatory?-2:request,-3.5,upper);
    const previous=u, history=clamp(previous,-3.5,upper);
    const priority=mandatory||(variant==="baseline"&&demand<0&&v>=target-.3);
    if(demand<history)u=priority?demand:Math.max(demand,history-.8*dt);
    else if(history<0){const z=-history;u=Math.min(demand,dt<=z?history+dt:.6*(dt-z))}
    else u=Math.min(demand,history+.6*dt);
    u=clamp(u,-3.5,upper);
    assert(Number.isFinite(u)&&u>=-3.5&&u<=upper,"synthetic bound");
    if(mandatory)assert(u<=-2+1e-9,"synthetic urgent input must not be delayed");
    if(k===160){if(scenario==="urgent")urgent=u;if(scenario==="bound")bound=u}
    a+=dt/(lag+dt)*(u-disturbance-a);v+=dt*a;
    const jerk=Math.abs(u-previous)/dt;
    sumE+=Math.abs(err);sumJ+=jerk;maxJ=Math.max(maxJ,jerk);
  }
  return {mae_mph:sumE/N*2.23694,mean_jerk:sumJ/N,peak_jerk:maxJ,urgent,bound};
}
function main(){
  const results=[];
  for(const lag of [.25,.5,1,1.5])for(const grade of [0,.25,.5])for(const noise of [0,.05]){
    const baseline=simulate({lag,grade,noise,variant:"baseline"});
    const candidate=simulate({lag,grade,noise,variant:"candidate"});
    assert(candidate.peak_jerk<=1.000001,"ordinary synthetic comfort rate");
    results.push({lag,grade,noise,baseline,candidate});
  }
  for(const variant of ["baseline","candidate"]){
    assert(simulate({lag:.5,grade:.25,variant,scenario:"urgent"}).urgent===-2,"urgent");
    assert(simulate({lag:.5,grade:.25,variant,scenario:"bound"}).bound<=-.7,"bound");
  }
  return results;
}
console.log(JSON.stringify(main(),null,2));
