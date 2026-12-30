// Dry, original Foley. Track each 90° detent from the displayed hinge coordinates.
// The AudioContext is created only by a user gesture, never by the physics worker.
export function makeSound(wav,notify){
  let enabled=false,context,bank,loading,bus,last=null,lastBody=false,count=0;
  const key="dexcuber-sound";
  try{enabled=localStorage.getItem(key)==="on"}catch{}
  function reset(){last=null;lastBody=false;count=0}
  function arm(){
    if(!enabled)return;
    try{
      if(!context){
        const Context=window.AudioContext||window.webkitAudioContext;
        context=new Context({latencyHint:"interactive"});
        bus=context.createGain();bus.connect(context.destination);
        loading=context.decodeAudioData(Uint8Array.from(atob(wav),c=>c.charCodeAt(0)).buffer).then(b=>bank=b);
      }
      return Promise.all([loading,context.resume()]).catch(failed);
    }catch{failed()}
  }
  function failed(){enabled=false;notify(false,true)}
  function toggle(){
    enabled=!enabled;
    try{localStorage.setItem(key,enabled?"on":"off")}catch{}
    notify(enabled,false);
    if(!enabled){
      if(bus)bus.gain.setTargetAtTime(0,context.currentTime,.004);
      return;
    }
    arm()?.then(()=>{
      if(!enabled)return;
      bus.gain.setValueAtTime(1,context.currentTime);
      play(3,.65,1);
    });
  }
  function play(sample,volume,rate,delay=0){
    if(!enabled||!bank||context.state!=="running"||document.hidden)return;
    const node=context.createBufferSource(),gain=context.createGain();
    node.buffer=bank;node.playbackRate.value=rate;gain.gain.value=volume;
    node.connect(gain);gain.connect(bus);
    const span=bank.duration/6;
    node.start(context.currentTime+delay,sample*span,span);
    node.onended=()=>{node.disconnect();gain.disconnect()};
  }
  function twist(f,delay=0){
    const j=count++;
    const wrist="RL".includes(f);
    const idx=(wrist?[0,3,1,0,3,4]:[1,4,3,1,0,4])[j%6];
    play(idx,wrist?.64:.55,.97+(j*31%11)*.018+(wrist?-.075:.05),delay);
    if(j%3!==1)play(5,.195,.94+.03*(j%4),delay+.014);
  }
  function sample(q,phase,bodies){
    if(!q)return;
    const body=phase.startsWith("body_")?(bodies||phase):/^cube_[xy]/.test(phase)?phase:false;
    if(body&&body!==lastBody)play(2,.30,.81);
    lastBody=body;
    if(!last)last=Array.from(q.slice(7,13));
    let offset=0;
    for(let j=0;j<6;j++){
      const angle=q[7+j],quarter=Math.PI/2;
      // Hysteresis keeps the spring rebound from generating a second click.
      while(Math.abs(angle-last[j])>quarter*.80){
        last[j]+=Math.sign(angle-last[j])*quarter;
        twist("RLBFUD"[j],offset);offset+=.024;
      }
    }
  }
  return {get enabled(){return enabled},arm,toggle,reset,twist,sample};
}
