'use strict';
// Static educational browser demo. It implements independent 2D raster playback
// and FK for a coursework-derived DH chain. Neither is a physical robot simulator.
const $ = (selector) => document.querySelector(selector);
const $all = (selector) => [...document.querySelectorAll(selector)];
const model = {wallWidth:0.8, wallHeight:2.8, roller:0.2, samples:[], progressed:0,
               playing:false, faultEnabled:true, faultDone:false, recoveringUntil:0,
               completed:new Set(), state:'READY', lastFrame:0, progressAccumulator:0};
const palette={bg:'#0b1728',ink:'#eaf4fa',muted:'#9aafc5',teal:'#52deb9',orange:'#f2b184',red:'#f27b8b',stroke:'#314962'};
const fmt=(n,d=2)=>Number(n).toFixed(d);
function calcSamples(){
  const stripes=Math.round(model.wallWidth/model.roller), arr=[];
  for(let s=0;s<stripes;s++) for(let i=0;i<29;i++){
    const z=(s%2===0?i:28-i)*.1;
    arr.push({id:arr.length,s, x:-0.4+(s+0.5)*model.roller,z});
  }
  return arr;
}
function resetCoverage(){
  model.samples=calcSamples();model.progressed=0;model.playing=false;model.faultDone=false;
  model.recoveringUntil=0;model.progressAccumulator=0;model.completed.clear();model.state='READY';
  updateCoverageLabels();drawCoverage();$('#play-btn').textContent='▶ Play simulation';
}
function coverageFactor(){
  // Match the Python idealized_coverage footprint: discretized 280-row wall,
  // rectangular stripe envelope between minimum and maximum committed Z.
  // The idealized footprint is intentionally independent of robot joint motion.
  const stripes=Math.round(model.wallWidth/model.roller);
  let filledRows=0;
  for(let stripe=0;stripe<stripes;stripe++){
    const touched=model.samples.slice(0,model.progressed).filter(p=>p.s===stripe);
    if(!touched.length)continue;
    const zMin=Math.min(...touched.map(p=>p.z));
    const zMax=Math.max(...touched.map(p=>p.z));
    for(let row=0;row<280;row++){
      const z=(row+.5)*model.wallHeight/280;
      if(z>=zMin-1e-12 && z<=zMax+1e-12)filledRows++;
    }
  }
  return filledRows/(280*stripes);
}
function updateCoverageLabels(){
  $('#progress-label').textContent=`${model.progressed} / ${model.samples.length}`;
  $('#area-label').textContent=`${(100*coverageFactor()).toFixed(1)}%*`;
  $('#duplicate-label').textContent=String(model.progressed-model.completed.size);
  $('#task-state').textContent=model.state;
  $('#task-state').style.color=(model.state==='SAFE STOP')?palette.red:palette.teal;
  $('#task-detail').textContent=model.state==='READY'?'No waypoints committed yet.':
    model.state==='RECOVERING'?'Injected fault: synthetic recovery in progress.':
    model.state==='COMPLETE'?'Logical target sequence completed once.':
    `Waypoint ledger: ${model.completed.size} unique commits.`;
}
function drawCoverage(){
  const c=$('#paint-canvas'),ctx=c.getContext('2d');const w=c.width,h=c.height;
  ctx.clearRect(0,0,w,h);ctx.fillStyle=palette.bg;ctx.fillRect(0,0,w,h);
  const x0=207,y0=35, ww=225,wh=387;
  ctx.fillStyle='#182e42';ctx.fillRect(x0,y0,ww,wh);
  ctx.strokeStyle='#59728a';ctx.lineWidth=2;ctx.strokeRect(x0,y0,ww,wh);
  ctx.lineWidth=1;ctx.strokeStyle='#2e5262';
  for(let i=1;i<8;i++){const yy=y0+wh*i/8;ctx.beginPath();ctx.moveTo(x0,yy);ctx.lineTo(x0+ww,yy);ctx.stroke();}
  const stripes=Math.round(model.wallWidth/model.roller);
  for(let i=1;i<stripes;i++){const xx=x0+ww*i/stripes;ctx.beginPath();ctx.moveTo(xx,y0);ctx.lineTo(xx,y0+wh);ctx.stroke();}
  for(let i=0;i<model.progressed;i++){
    const p=model.samples[i];const xx=x0+(p.x+.4)/.8*ww,yy=y0+(1-p.z/2.8)*wh;
    ctx.fillStyle='#38c9aa';ctx.globalAlpha=.76;
    ctx.fillRect(xx-ww/stripes/2,yy-5,ww/stripes,10);ctx.globalAlpha=1;
  }
  if(model.progressed>0){const p=model.samples[model.progressed-1];
    const xx=x0+(p.x+.4)/.8*ww, yy=y0+(1-p.z/2.8)*wh;
    ctx.fillStyle=palette.orange;ctx.fillRect(xx-ww/stripes/2-2,yy-5,ww/stripes+4,10);
    ctx.lineWidth=2;ctx.strokeStyle='#ffdfbd';ctx.strokeRect(xx-ww/stripes/2-2,yy-5,ww/stripes+4,10);
  }
  ctx.fillStyle=palette.ink;ctx.font='bold 15px system-ui';ctx.fillText('WALL PLANE',35,48);
  ctx.font='12px system-ui';ctx.fillStyle=palette.muted;ctx.fillText('Cartesian stroke plan',35,71);
  ctx.fillText('2.8 m',446,60);ctx.fillText('0.8 m',292,453);
  ctx.fillStyle=palette.teal;ctx.fillText(`${model.progressed}/${model.samples.length} targets`,35,128);
  ctx.fillStyle=palette.muted;ctx.fillText(`${stripes} parallel strokes`,35,154);
  ctx.fillText('Planned locations only',470,390);
  ctx.fillText('No physical wall contact',470,409);
  ctx.fillStyle=model.state==='RECOVERING'?palette.red:palette.orange;
  ctx.font='bold 12px system-ui';ctx.fillText(model.state,470,130);
  ctx.strokeStyle='#3b566b';ctx.strokeRect(469,147,235,10);
  ctx.fillStyle=palette.teal;ctx.fillRect(470,148,233*model.progressed/model.samples.length,8);
}
function playback(time){
  if(!model.lastFrame) model.lastFrame=time;
  const delta=Math.min(100,time-model.lastFrame);model.lastFrame=time;
  if(model.playing){
    if(model.state==='RECOVERING'){
      if(time>=model.recoveringUntil){model.state='RESUMED';model.faultDone=true;}
    } else {
      model.progressAccumulator+=delta;
      const msPer=110/Number($('#speed').value);
      while(model.progressAccumulator>=msPer && model.progressed<model.samples.length){
        model.progressAccumulator-=msPer;
        const faultIdx=Math.floor(model.samples.length*.40);
        if($('#fault-toggle').checked && !model.faultDone && model.progressed===faultIdx){
          model.state='RECOVERING';model.recoveringUntil=time+900;
          break;
        }
        if(model.completed.has(model.progressed))throw Error('Duplicate browser waypoint commit');
        model.completed.add(model.progressed);model.progressed++;model.state='PAINT SAMPLE';
      }
      if(model.progressed>=model.samples.length){model.state='COMPLETE';model.playing=false;$('#play-btn').textContent='▶ Replay simulation';}
    }
    updateCoverageLabels();drawCoverage();
  }
  requestAnimationFrame(playback);
}
function matMultiply(a,b){const c=new Array(16).fill(0);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)c[i*4+j]+=a[i*4+k]*b[k*4+j];return c;}
function dh(a,alpha,d,theta){const ct=Math.cos(theta),st=Math.sin(theta),ca=Math.cos(alpha),sa=Math.sin(alpha);return [ct,-st*ca,st*sa,a*ct, st,ct*ca,-ct*sa,a*st,0,sa,ca,d,0,0,0,1];}
const dhTable=[[.175,Math.PI/2,.575],[1.290,0,0],[.050,Math.PI/2,0],[0,-Math.PI/2,1.635],[0,Math.PI/2,0],[0,0,.453]];
let joints=[83,106,22,96,-109,-132];
function robotPoints(){let mat=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];let points=[[0,0,0]];
  for(let i=0;i<6;i++){mat=matMultiply(mat,dh(...dhTable[i],joints[i]*Math.PI/180));points.push([mat[3],mat[7],mat[11]]);}return points;}
function drawRobot(){const c=$('#robot-canvas'),ctx=c.getContext('2d'),w=c.width,h=c.height;
  ctx.clearRect(0,0,w,h);ctx.fillStyle=palette.bg;ctx.fillRect(0,0,w,h);
  const screen=(p)=>[w*.47+85*(.81*p[0]+.55*p[1]),h*.66+85*(.24*p[0]-.34*p[1]-.91*p[2])];
  // Ground grid, completely symbolic; collision against the plane is not checked.
  ctx.strokeStyle='#294055';ctx.lineWidth=1;
  for(let s=-3;s<=3;s++){let a=screen([s*.5,-1.5,0]),b=screen([s*.5,1.5,0]);line(a,b);a=screen([-1.5,s*.5,0]);b=screen([1.5,s*.5,0]);line(a,b);}
  const pts=robotPoints();ctx.lineJoin='round';ctx.lineCap='round';
  ctx.strokeStyle=palette.orange;ctx.lineWidth=11;ctx.beginPath();pts.forEach((p,i)=>{const s=screen(p);i?ctx.lineTo(...s):ctx.moveTo(...s);});ctx.stroke();
  ctx.strokeStyle='#ffe4ca';ctx.lineWidth=1.5;ctx.stroke();
  pts.forEach((p,i)=>{const [x,y]=screen(p);ctx.beginPath();ctx.arc(x,y,i===0?9:6,0,Math.PI*2);ctx.fillStyle=i===6?palette.teal:'#456581';ctx.fill();ctx.lineWidth=2;ctx.strokeStyle='#f7b993';ctx.stroke();});
  const ee=pts[6];$('#fk-output').textContent=`X ${fmt(ee[0])} · Y ${fmt(ee[1])} · Z ${fmt(ee[2])}`;
  ctx.fillStyle=palette.ink;ctx.font='bold 15px system-ui';ctx.fillText('6R DH MODEL',32,44);
  ctx.fillStyle=palette.muted;ctx.font='12px system-ui';ctx.fillText('Not KUKA OEM geometry',32,68);
  ctx.fillStyle=palette.teal;ctx.fillText('● End frame',w-160,50);
  ctx.fillStyle=palette.muted;ctx.fillText('Z up · meters',w-150,h-36);
  function line(a,b){ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();}
}
function setupJointControls(){const wrap=$('#joint-controls');joints.forEach((value,i)=>{
  const div=document.createElement('div');div.className='joint-control';
  const label=document.createElement('label');label.htmlFor=`q${i}`;label.textContent=`Joint ${i+1}`;
  const output=document.createElement('output');output.id=`q${i}-out`;output.textContent=`${value}°`;label.appendChild(output);
  const range=document.createElement('input');range.type='range';range.id=`q${i}`;range.min='-180';range.max='180';range.step='1';range.value=String(value);
  range.addEventListener('input',()=>{joints[i]=Number(range.value);output.textContent=`${joints[i]}°`;drawRobot();});
  div.append(label,range);wrap.append(div);
});}
async function importComputedMetrics(){
  try{const r=await fetch('data/metrics.json',{cache:'no-store'});if(!r.ok)return;
    const report=await r.json();
    $('[data-metric="waypoints"]').textContent=String(report.raster_waypoint_count);
    $('[data-metric="strokes"]').textContent=String(report.raster_stroke_count).padStart(2,'0');
    $('[data-metric="coverage"]').textContent=`${(100*report.idealized_geometric_coverage_fraction).toFixed(0)}%`;
    $('[data-metric="duplicates"]').textContent=String(report.logic_task_scenarios.fault_and_resume.duplicate_waypoints);
  }catch(_err){/* file:// URLs cannot fetch; statically authored fallback remains. */}
}
function setupTabs(){for(const button of $all('.lab-tab'))button.addEventListener('click',()=>{
  $all('.lab-tab').forEach(b=>{const active=b===button;b.classList.toggle('active',active);b.setAttribute('aria-selected',String(active));});
  const isCoverage=button.dataset.tab==='coverage';$('#panel-coverage').hidden=!isCoverage;$('#panel-robot').hidden=isCoverage;
  if(!isCoverage)drawRobot();
});}
function init(){
  setupTabs();setupJointControls();resetCoverage();drawRobot();importComputedMetrics();
  $('#play-btn').addEventListener('click',()=>{if(model.state==='COMPLETE')resetCoverage();model.playing=!model.playing;$('#play-btn').textContent=model.playing?'Ⅱ Pause':'▶ Continue';});
  $('#reset-btn').addEventListener('click',resetCoverage);
  $('#roller-width').addEventListener('change',e=>{model.roller=Number(e.target.value);resetCoverage();});
  $('#speed').addEventListener('input',e=>{$('#speed-label').textContent=`${e.target.value}×`;});
  $('#joint-reset').addEventListener('click',()=>{joints=[83,106,22,96,-109,-132];joints.forEach((q,i)=>{ $(`#q${i}`).value=q; $(`#q${i}-out`).textContent=`${q}°`;});drawRobot();});
  // Public documentation on the linked GitHub repository.
  const documentation=$('#source-link'); documentation.href='https://github.com/Masoudzavi/robotic-wall-painting-simulator#readme';documentation.title='Read the repository README and source code on GitHub.';
  requestAnimationFrame(playback);
}
document.addEventListener('DOMContentLoaded',init);
