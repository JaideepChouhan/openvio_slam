// Run with node tests/phone_fps.js. Drive the actual phone scheduler with a
// simulated 30 Hz camera. No camera, Wi-Fi, device or test framework required.
const assert = require('node:assert/strict');
const vm = require('node:vm');
const html = require('node:fs').readFileSync('web_controller/static/phone/index.html', 'utf8');
const script = html.slice(html.lastIndexOf('<script>')+8, html.lastIndexOf('</script>'));
new vm.Script(script);
const scheduler = script.slice(script.indexOf('function startCameraLoop'), script.indexOf('function connectROS'));
const noop = () => {};
for (const fps of [10, 15, 20, 24, 30]) {
  const stamps = [];
  let callback;
  const env = {
    video: {videoWidth:640, videoHeight:480, readyState:4,
      requestVideoFrameCallback: fn => {callback = fn; return 1;}, cancelVideoFrameCallback:noop},
    frameTimer:null, fpsTimer:null, clearInterval:noop, setInterval:noop,
    canvas:{toDataURL:()=>',ok'}, ctx2d:{drawImage:noop},
    imgTopic:{publish:msg=>stamps.push(msg.header.stamp.nanosec+msg.header.stamp.sec*1e9)},
    isLandscape:true, ros:{socket:{bufferedAmount:0}}, relay:true, clockUpdated:0,
    previousTime:-Infinity, clockOffset:1e6, TARGET_W:640, TARGET_H:480,
    JPEG_QUALITY:0.82, FRAME_ID:'camera', videoCallback:null, log:noop
  };
  vm.runInNewContext(scheduler+'\nstartCameraLoop('+fps+')', env);
  const frame = t => callback(t+2, {captureTime:t});
  for (let i=0; i<240; ++i) frame(i*1000/30);
  assert.ok(Math.abs(stamps.length - 8*fps) <= 1, fps+' => '+stamps.length);
  assert.ok(stamps.every((t,i)=>!i || t>stamps[i-1]));
  const count = stamps.length;
  env.ros.socket.bufferedAmount = 70000;
  frame(8100);
  env.ros.socket.bufferedAmount = 0;
  frame(12000); // stale clock
  assert.equal(stamps.length, count);
}

// Detect swapped draw extents on phones that expose a portrait source.
{
  let callback, size;
  const env = {
    video:{videoWidth:480,videoHeight:640,readyState:4,
      requestVideoFrameCallback:fn=>{callback=fn;return 1;}},
    frameTimer:null, fpsTimer:null, clearInterval:noop, setInterval:noop,
    canvas:{toDataURL:()=>',ok'}, ctx2d:{save:noop,translate:noop,rotate:noop,restore:noop,
      drawImage:(video,x,y,w,h)=>{size=[w,h];}},
    imgTopic:{publish:noop}, isLandscape:true, ros:null, relay:false,
    previousTime:-Infinity, TARGET_W:640, TARGET_H:480, ROTATE_DEG:90,
    JPEG_QUALITY:0.82, FRAME_ID:'camera', videoCallback:null, log:noop
  };
  vm.runInNewContext(scheduler+'\nstartCameraLoop(15)',env);
  callback(0,{});
  assert.deepEqual(size,[480,640]);
}
