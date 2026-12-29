// Run with node tests/integration/phone_fps.js. Drive the real camera scheduler and its
// draw calls, including native frames whose sizes change after loadedmetadata.
const assert = require('node:assert/strict');
const vm = require('node:vm');
const html = require('node:fs').readFileSync('web_controller/static/phone/index.html', 'utf8');
const script = html.slice(html.lastIndexOf('<script>')+8, html.lastIndexOf('</script>'));
new vm.Script(script);
const scheduler = script.slice(script.indexOf('function frameLayout'), script.indexOf('function connectROS'));
const noop = () => {};
function camera(fps, width=640, height=480) {
  const stamps = [], draws = [];
  let callback, transform;
  const env = {
    video: {videoWidth:width, videoHeight:height, readyState:4,
      requestVideoFrameCallback: fn => {callback = fn; return 1;}, cancelVideoFrameCallback:noop},
    frameTimer:null, fpsTimer:null, clearInterval:noop, setInterval:noop,
    screen:{orientation:{angle:90}}, window:{}, camStream:null, clockSocket:null, WebSocket:{OPEN:1},
    $:()=>({}), setCamStatus:noop, canvas:{toDataURL:()=>',ok'},
    ctx2d:{save:()=>{transform={rotate:0};}, translate:(x,y)=>{transform.center=[x,y];},
      rotate:r=>{transform.rotate=r;}, scale:(x,y)=>{transform.scale=[x,y];},
      clearRect:noop,restore:noop,drawImage:(source,...args)=>draws.push({...transform,args})},
    imgTopic:{publish:msg=>stamps.push(msg.header.stamp.nanosec+msg.header.stamp.sec*1e9)},
    isLandscape:true, ros:{socket:{bufferedAmount:0}}, relay:true, clockUpdated:0,
    previousTime:-Infinity, clockOffset:1e6, TARGET_W:width, TARGET_H:height,
    JPEG_QUALITY:0.82, FRAME_ID:'camera', videoCallback:null, log:noop
  };
  vm.runInNewContext(scheduler+'\nstartCameraLoop('+fps+')', env);
  const frame = t => callback(t+2,{captureTime:t});
  return {env, frame, stamps, draws};
}
for (const fps of [10, 15, 20, 24, 30]) {
  const {frame, stamps, env} = camera(fps);
  for (let i=0; i<240; ++i) frame(i*1000/30);
  // Suppress the first two selected frames while geometry settles.
  assert.ok(Math.abs(stamps.length+2 - 8*fps) <= 1, fps+' => '+stamps.length);
  assert.ok(stamps.every((t,i)=>!i || t>stamps[i-1]));
  const count = stamps.length;
  env.ros.socket.bufferedAmount = 70000;
  frame(8100);
  env.ros.socket.bufferedAmount = 0;
  frame(12000);
  assert.equal(stamps.length, count);
}
{
  const {env, frame, draws} = camera(30);
  let time = 0;
  function send(w,h,n=3) {
    env.video.videoWidth=w;
    env.video.videoHeight=h;
    for (let i=0; i<n; i++) frame(time+=40);
  }
  send(480,640,1);
  send(640,480);
  assert.equal(draws.length,1);
  assert.deepEqual(draws[0], {center:[320,240],rotate:0,scale:[1,1],args:[-320,-240]});
  send(480,640);
  assert.equal(draws.at(-1).rotate,-Math.PI/2);
  assert.deepEqual(draws.at(-1).args, [-240,-320]);
  env.screen.orientation.angle=270;
  send(480,640);
  assert.equal(draws.at(-1).rotate,Math.PI/2);
  send(1280,960);
  assert.deepEqual(draws.at(-1).scale,[.5,.5]);
  assert.equal(draws.at(-1).rotate,0);
  env.screen.orientation.angle=0;
  send(0,0);send(480,640);send(1280,720);send(640,480,2);
  assert.equal(draws.length,4);
  send(640,480,1);
  assert.equal(draws.length,5);
}
{
  const {env, frame, draws} = camera(30,800,600);
  let closed=0;
  env.VideoFrame=class {
    constructor() {this.displayWidth=1600;this.displayHeight=1200;}
    close() {closed++;}
  };
  // Create a new renderer after introducing VideoFrame support.
  env.startCameraLoop(30);
  env.video.videoWidth=600;env.video.videoHeight=800;
  [0,40,80].forEach(frame);
  assert.equal(closed,3);
  assert.deepEqual(draws[0],{center:[400,300],rotate:0,scale:[.5,.5],args:[-800,-600]});
}
