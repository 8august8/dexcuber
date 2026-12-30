// The public release runs only in a dedicated worker on the visitor's device.
let worker,input,ready,send,fail;
function dispose(){
  worker?.terminate();worker=null;ready=null;send=null;fail=null;
}
function boot(){
  if(worker)return ready;
  worker=new Worker(new URL("physics.js",document.baseURI),{type:"module"});
  ready=new Promise((ok,no)=>{
    worker.onmessage=({data})=>{
      if(data.type==="ready")ok();
      else if(data.type==="error"){
        const err=Error(data.message);
        no(err);fail?.(err);dispose();
      }else send?.(data);
    };
    worker.onerror=e=>{
      const err=Error(e.message||"Unable to load physics worker");
      no(err);fail?.(err);dispose();
    };
    worker.postMessage(input);
  });
  return ready;
}
export function prepare(data){
  const homes=data.scene.bodies.filter(b=>b.at>=13&&b.at<93&&b.home).map(b=>b.home);
  input={type:"setup",homes,tables:data.tables};
  boot().catch(()=>{});
}
export async function execute(state,notify,signal,mode){
  const abort=()=>{fail?.(new DOMException("Stopped","AbortError"));dispose()};
  signal.addEventListener("abort",abort,{once:true});
  try{
    await boot();
    if(signal.aborted)return;
    await new Promise((ok,no)=>{
      fail=no;
      send=m=>{
        try{notify(m);if(m.type==="done")ok()}
        catch(e){no(e);dispose()}
      };
      worker.postMessage({type:"solve",state,mode});
    });
  }finally{
    signal.removeEventListener("abort",abort);send=fail=null;
  }
}
