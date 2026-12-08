"use strict";
const $ = id => document.getElementById(id);
const canvas=$('viewer'), ctx=canvas.getContext('2d');
let states=[], datasets={flat:[],obstacle:[]},playing=false,last=0,raf=0,currentIndex=0,origin='';
const num = x => Number(x);
const angleKeys=['angle_deg','magnet_angle_deg','angle','theta_deg','theta','magnet_angle'];
function parseCSV(text){
  const lines=text.replace(/\r/g,'').trim().split('\n').filter(Boolean);
  const hdr=lines.shift().split(',').map(s=>s.trim().toLowerCase());
  const angleKey=angleKeys.find(k=>hdr.includes(k));
  if(!angleKey)throw Error('CSV missing magnet angle column');
  const ai=hdr.indexOf(angleKey);
  const wide=hdr.includes('x0_mm')&&hdr.includes('z0_mm');
  let arr=[];
  if(wide){
    let nodeIds=[]; for(const name of hdr){ const m=/^x(\d+)_mm$/.exec(name);if(m&&hdr.includes('z'+m[1]+'_mm'))nodeIds.push(Number(m[1])); }
    nodeIds.sort((a,b)=>a-b);
    for(const line of lines){const cells=line.split(',');const a=num(cells[ai]);const nodes=nodeIds.map(i=>({n:i,x:num(cells[hdr.indexOf('x'+i+'_mm')]),z:num(cells[hdr.indexOf('z'+i+'_mm')])}));if(Number.isFinite(a)&&nodes.length>=3&&nodes.every(p=>Number.isFinite(p.x)&&Number.isFinite(p.z)))arr.push({angle:a,nodes});}
  }else{
    const xk=['x_mm','x','node_x_mm','global_x_mm'].find(k=>hdr.includes(k));
    const zk=['z_mm','z','node_z_mm','global_z_mm','y_mm'].find(k=>hdr.includes(k));
    const nk=['node','node_id','node_index','i'].find(k=>hdr.includes(k));
    if(!xk||!zk||!nk)throw Error('CSV requires either x0_mm/z0_mm... or angle,node,x_mm,z_mm');
    const g=new Map();for(const line of lines){const c=line.split(',');const a=num(c[ai]),n=num(c[hdr.indexOf(nk)]),x=num(c[hdr.indexOf(xk)]),z=num(c[hdr.indexOf(zk)]);if(![a,n,x,z].every(Number.isFinite))continue;const k=a.toFixed(8);if(!g.has(k))g.set(k,{angle:a,nodes:[]});g.get(k).nodes.push({n,x,z});}
    arr=[...g.values()].filter(s=>s.nodes.length>=3).map(s=>({...s,nodes:s.nodes.sort((a,b)=>a.n-b.n)}));
  }
  arr.sort((a,b)=>a.angle-b.angle);
  if(!arr.length)throw Error('No valid complete geometry states found');
  return arr;
}
function closest(a){if(!states.length)return 0;let lo=0,hi=states.length-1;while(lo<hi){let m=Math.floor((lo+hi)/2);if(states[m].angle<a)lo=m+1;else hi=m}return lo>0&&Math.abs(states[lo-1].angle-a)<Math.abs(states[lo].angle-a)?lo-1:lo}
function select(i){if(!states.length)return;currentIndex=(i+states.length)%states.length;$('angle').value=states[currentIndex].angle;draw();}
function setData(data,where,mode='flat'){
 if(!Array.isArray(data)||!data.length)throw Error('No states to render');
 datasets[mode]=data.sort((a,b)=>a.angle-b.angle);
 if($('scene').value===mode)activate(mode);
}
function activate(mode){
 pause();states=datasets[mode]||[];currentIndex=0;
 const dataReady=states.length>0;
 $('angle').disabled=!dataReady;$('play').disabled=!dataReady;
 $('angle').min=dataReady?states[0].angle:0;
 $('angle').max=dataReady?states[states.length-1].angle:360;
 $('angle').step='any';$('angle').value=dataReady?states[0].angle:0;
 $('file').disabled=mode==='obstacle';
 $('mode-head').textContent=mode==='obstacle'?'Obstacle contact · actual v0.7 constrained poses':'Flat ground · actual v0.21 baseline poses';
 $('mode-sub').textContent=mode==='obstacle'?'306 states · 164.75°–180° · obstacle h = 1.850 mm':'428 states · 90°–450° · quasi-static model';
 $('source').textContent=dataReady?`${states.length} precomputed ${mode==='obstacle'?'obstacle-contact':'flat-ground'} poses loaded. Press Play.`:`Loading ${mode} data…`;
 draw();
}
function metric(id,value){$(id).textContent=Number.isFinite(value)?value.toFixed(3)+' mm':'—';}
function draw(){
 const w=canvas.width,h=canvas.height;ctx.clearRect(0,0,w,h);
 const obstacle=$('scene').value==='obstacle';
 const az=num($('az').value)*Math.PI/180,el=num($('el').value)*Math.PI/180;
 // Obstacle mode is an X–Z orthographic plot to make height and crossing unambiguous.
 const project=obstacle
   ? (x,z)=>[96+(x+.25)*210,h-70-z*170]
   : (x,z,y=0)=>{const xx=x*Math.cos(az)-y*Math.sin(az),yy=x*Math.sin(az)+y*Math.cos(az);return [w*.25+xx*125,h*.77-z*125*Math.cos(el)+yy*125*Math.sin(el)]};
 if(obstacle){
  ctx.strokeStyle='#395673';ctx.lineWidth=1;ctx.font='13px system-ui';ctx.fillStyle='#95b1c7';
  for(let x=0;x<=4;x++){const p=project(x,0);ctx.beginPath();ctx.moveTo(p[0],h-68);ctx.lineTo(p[0],70);ctx.stroke();ctx.fillText(x+' mm',p[0]-12,h-47)}
  for(let z=0;z<=2.2;z+=.5){const p=project(0,z);ctx.beginPath();ctx.moveTo(66,p[1]);ctx.lineTo(w-30,p[1]);ctx.stroke();ctx.fillText(z.toFixed(1),35,p[1]+4)}
  const corners=[[2,0],[2.35,0],[2.35,1.85],[2,1.85]];
  ctx.beginPath();corners.forEach(([x,z],i)=>{const p=project(x,z);i?ctx.lineTo(...p):ctx.moveTo(...p)});ctx.closePath();ctx.fillStyle='rgba(235,143,101,.42)';ctx.strokeStyle='#ffb07e';ctx.lineWidth=3;ctx.fill();ctx.stroke();
  ctx.fillStyle='#ffcfb2';ctx.font='bold 13px system-ui';ctx.fillText('STEP · 1.850 mm',project(2,1.85)[0]-70,project(2,1.85)[1]-13);
  ctx.beginPath();ctx.moveTo(...project(-.2,0));ctx.lineTo(...project(4,0));ctx.strokeStyle='#92abbf';ctx.lineWidth=3;ctx.stroke();
 }else{
  ctx.strokeStyle='#294866';ctx.lineWidth=1.5;
  for(let x=-1;x<=6;x++){let a=project(x,0,-1),b=project(x,0,1);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();}
  for(let y=-1;y<=1;y+=.5){let a=project(-1,0,y),b=project(6,0,y);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();}
 }
 const s=states[currentIndex];
 if(s){
  ctx.beginPath();s.nodes.forEach(({x,z},i)=>{const p=project(x,z);i?ctx.lineTo(...p):ctx.moveTo(...p)});
  ctx.strokeStyle='#61dac5';ctx.lineWidth=obstacle?9:8;ctx.lineCap='round';ctx.lineJoin='round';ctx.stroke();
  ctx.fillStyle='#d5f6ec';for(const node of s.nodes){const p=project(node.x,node.z);ctx.beginPath();ctx.arc(...p,3,0,2*Math.PI);ctx.fill();}
  if(obstacle&&Number.isFinite(s.comX)){
   const p=project(s.comX,s.comZ);ctx.beginPath();ctx.arc(...p,7,0,2*Math.PI);ctx.fillStyle='#ffdb65';ctx.fill();ctx.strokeStyle='#1c1c20';ctx.lineWidth=1.5;ctx.stroke();
  }
 }
 ctx.fillStyle='#e1eef7';ctx.font='bold 18px system-ui';ctx.fillText(s?`Magnet angle ${s.angle.toFixed(2)}° — ${currentIndex+1}/${states.length}`:'Loading model data…',24,31);
 ctx.font='13px system-ui';ctx.fillText(obstacle?'V0.7 OBSTACLE-CONSTRAINED POSES — NO TRAVERSAL':'V0.21 FLAT-GROUND MODEL — PRECOMPUTED REPLAY',24,55);
 if(obstacle){ctx.fillStyle='#ffcca5';ctx.fillText('X–Z side view · amber dot = COM · step [2.00, 2.35] mm',24,77);}
 $('angle-val').textContent=s?s.angle.toFixed(2)+'°':$('angle').value+'°';$('az-val').textContent=$('az').value+'°';$('el-val').textContent=$('el').value+'°';
 metric('metric-dx',s?.dx);metric('metric-dz',s?.dz);metric('metric-upper',s?.upper);metric('metric-rear',s?.rearClearance);
 $('result-note').textContent=obstacle
 ? 'Obstacle study: first zero-gap sample 164.90°; rear edge never passes X = 2.35 mm. Entire-strip traversal NOT demonstrated. Contact forces and friction NOT certified.'
 : 'Flat-ground trajectory: 428 precomputed candidate equilibria. Obstacle not included in this mode; motion is not experimentally validated COM locomotion.';
}
function pause(){playing=false;$('play').textContent='▶ Play';cancelAnimationFrame(raf)}
function tick(t){if(!playing)return;if(!last)last=t;const elapsed=t-last;if(elapsed>=45){select(currentIndex+1);last=t;if(currentIndex===states.length-1){pause();return}}raf=requestAnimationFrame(tick)}
$('play').addEventListener('click',()=>{if(!states.length)return;if(playing){pause();return}if(currentIndex===states.length-1)select(0);playing=true;last=0;$('play').textContent='❚❚ Pause';raf=requestAnimationFrame(tick)});
$('prev').addEventListener('click',()=>{pause();select(currentIndex-1)});
$('next').addEventListener('click',()=>{pause();select(currentIndex+1)});
$('angle').addEventListener('input',()=>{pause();select(closest(num($('angle').value)))});
for(const id of ['az','el'])$(id).addEventListener('input',draw);
$('scene').addEventListener('change',()=>activate($('scene').value));
$('reset').addEventListener('click',()=>{pause();$('az').value=35;$('el').value=24;$('scene').value='flat';activate('flat')});
$('file').addEventListener('change',async e=>{const f=e.target.files[0];if(!f)return;pause();try{setData(parseCSV(await f.text()),f.name,'flat')}catch(err){$('source').textContent='Could not load CSV: '+err.message;console.error(err)}});
Promise.all([
 fetch('model_states.json').then(r=>{if(!r.ok)throw Error('Baseline HTTP '+r.status);return r.json()}),
 fetch('obstacle_states.json').then(r=>{if(!r.ok)throw Error('Obstacle HTTP '+r.status);return r.json()})
]).then(([baseline,obstacle])=>{
 datasets.flat=baseline.states;datasets.obstacle=obstacle.states;
 activate($('scene').value);
}).catch(err=>{$('source').textContent='Could not load model datasets: '+err.message;console.error(err);draw()});
activate('flat');
