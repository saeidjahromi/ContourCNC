/* One explicit command per click. No offline queue, repeated hold, auto retry,
   program start, reset toggle or direct controller API exists in this client. */
'use strict';
const $=id=>document.getElementById(id);
let socket=null,state=null,paired=false,sequence=0,busy=false,lastState=0,geometry=[],reviewKey='',probePending=false;
let token=location.hash.slice(1)||sessionStorage.getItem('contour-companion-key')||'';
if(location.hash){sessionStorage.setItem('contour-companion-key',token);history.replaceState(null,'',location.pathname);}
function theme(light){document.documentElement.classList.toggle('light',light);$('theme').textContent=light?'Dark theme':'Light theme';localStorage.setItem('contour-companion-theme',light?'light':'dark');draw();}
$('theme').onclick=()=>theme(!document.documentElement.classList.contains('light'));
function note(text){$('receipt').textContent=text;$('receipt').hidden=!text;}
function fresh(){return paired&&state&&!state.display?.stale&&Date.now()-lastState<1500;}
function controls(){const can=fresh()&&state.can_position&&!busy;
 document.querySelectorAll('[data-axis]').forEach(b=>b.disabled=!can);$('probe').disabled=!can;
 $('reset').disabled=!paired;$('cancel-probe').hidden=!(state?.busy&&state?.outcome?.action==='probe');
 $('jog-hint').textContent=can?'One tap moves the selected distance, then stops.':state?.busy?'Wait for this step or probe to finish.':'Enable an idle machine on the PC. Spindle must be stopped.';
 $('confirm-probe').disabled=!can||state?.probe_review!==reviewKey||[...document.querySelectorAll('.check')].some(b=>b.getAttribute('aria-pressed')!=='true');
}
function disconnected(text){paired=false;state=null;busy=false;probePending=false;$('connection').parentElement.classList.add('bad');$('reconnect').hidden=false;controls();staleReadings();$('connection').textContent=text;}
function staleReadings(){for(const a of ['x','y','z']){$('w'+a).textContent='—';$('m'+a).textContent='—';}
 $('connection').textContent=paired?'PC status delayed · readings below are last known':'Disconnected · readings below are last known';
 $('connection').parentElement.classList.add('bad');$('phase').textContent='Status unavailable';draw();}
function connect(){if(socket)socket.close();sequence=0;busy=false;paired=false;controls();
 if(!token){disconnected('Open the private link shown by Companion on your PC.');return;}
 $('connection').textContent='Connecting to the PC…';$('reconnect').hidden=true;
 const ws=new WebSocket(location.origin.replace('https:','wss:')+'/live');socket=ws;
 ws.onopen=()=>ws.send(JSON.stringify({type:'auth',token}));
 ws.onclose=()=>{if(socket===ws)disconnected('Disconnected · no commands will be replayed.');};
 ws.onerror=()=>{if(socket===ws)note('Cannot reach the companion. Check the PC window and local network.');};
 ws.onmessage=e=>{if(socket!==ws)return;try{const j=JSON.parse(e.data);
  if(j.type==='paired'){paired=true;lastState=Date.now();$('connection').textContent='Connected · waiting for PC status';$('connection').parentElement.classList.remove('bad');ws.send(JSON.stringify({type:'alive'}));}
  if(j.type==='state'){state=j.body;lastState=Date.now();busy=!!state.busy;render();}
  if(j.type==='geometry'){geometry=j.body;draw();}
  if(j.type==='receipt'){if(j.status==='Rejected'){busy=false;probePending=false;}note(j.message||j.status);controls();}
  if(j.type==='outcome'){busy=j.body.status==='Accepted';probePending=false;note(j.body.message||j.body.status);controls();}
  if(j.type==='stop_result')note(j.body.status==='Applied'?'PC reports motion stopped and disabled.':j.body.message||'Stop is unconfirmed. Use the physical E-stop if needed.');
  if(j.type==='error'){note(j.message);busy=false;controls();}
  if(j.type==='stale'||j.type==='expired'){note('PC status is unavailable. Positioning is disabled.');lastState=0;controls();staleReadings();}
 }catch{disconnected('Invalid PC response · reconnect from the Companion window.');ws.close();}};
}
function command(action,extra={}){if(!paired||socket?.readyState!==WebSocket.OPEN){note('Disconnected. This command was not sent.');return;}
 if(action!=='reset'&&(!fresh()||!state.can_position||busy)){note('Wait for a fresh idle machine status.');return;}
 const request={type:'command',seq:String(++sequence),action,...extra};
 if(action!=='reset'){request.ticket=state.ticket;busy=true;controls();}
 socket.send(JSON.stringify(request));note(action==='reset'?'Reset requested · waiting for PC confirmation.':'Request sent once · waiting for PC acknowledgement.');
}
document.querySelectorAll('[data-axis]').forEach(b=>b.onclick=()=>command('jog',{axis:b.dataset.axis,step:Number($('step').value),feed:Number($('jog-feed').value)}));
function reset(){command('reset');$('probe-review').close();}
$('reset').onpointerdown=e=>{if(e.isPrimary&&e.button===0){e.preventDefault();reset();}};
$('reset').onclick=e=>{if(e.detail===0)reset();};$('cancel-probe').onclick=reset;$('reconnect').onclick=connect;
$('probe').onclick=()=>{if(!fresh())return;const p=state.probe_settings||{};reviewKey=state.probe_review;
 $('review-note').textContent='Keep this page visible until probing finishes. Loss of the iPad connection requests a probe stop.';
 $('review-settings').textContent=`Plate ${p.plate_thickness??'not set'} mm · ${p.passes??2} pass(es) · maximum first search ${p.first_travel??20} mm downward.`;
 $('review-sequence').textContent=`${p.require_contact_test!==false?'Touch and release check first. ':''}Wait ${p.start_delay_s??5} seconds before approach. First feed ${p.first_feed??100}, second feed ${p.second_feed??20} mm/min.`;
 document.querySelectorAll('.check').forEach(b=>b.setAttribute('aria-pressed','false'));controls();$('probe-review').showModal();};
document.querySelectorAll('.check').forEach(b=>b.onclick=()=>{b.setAttribute('aria-pressed',String(b.getAttribute('aria-pressed')!=='true'));controls();});
$('confirm-probe').onclick=()=>{controls();if($('confirm-probe').disabled)return;probePending=true;command('probe',{confirmed:true,review:reviewKey});$('probe-review').close();};
function clock(value){if(typeof value!=='number'||!Number.isFinite(value))return '—';const n=Math.max(0,Math.round(value));return [Math.floor(n/3600),Math.floor(n%3600/60),n%60].map(v=>String(v).padStart(2,'0')).join(':');}
function render(){const d=state.display||{},t=state.run_timing||{};
 $('connection').textContent=d.stale?'PC status delayed · positioning unavailable':'Connected · reading the PC’s cached status';$('connection').parentElement.classList.toggle('bad',!!d.stale);
 $('filename').textContent=d.filename||'No G-code loaded';$('phase').textContent=d.complete?'Complete':state.phase||'Unknown';
 $('elapsed').textContent=clock(t.elapsed_seconds);$('remaining').textContent=d.complete?'00:00:00':clock(t.remaining_seconds);
 $('feed').textContent=typeof state.feed_effective==='number'?`${Math.round(state.feed_effective)} mm/min`:'—';
 const line=d.line||state.line||0;let percent=d.complete?100:d.total_lines?Math.min(99.9,line/d.total_lines*100):0;
 $('percent').textContent=`${percent.toFixed(1)}%`;$('progress').value=percent;
 $('line').textContent=line?`Reported line ${line} of ${d.total_lines||'—'}`:'No active line';
 $('fixture').textContent=state.fixture||'—';
 for(const [i,a] of ['x','y','z'].entries()){for(const [prefix,key] of [['w','work'],['m','machine']])$(prefix+a).textContent=fresh()&&Number.isFinite(state[key]?.[i])?state[key][i].toFixed(3):'—';}
 const signature=JSON.stringify([d.lines,line]);if($('code').dataset.signature!==signature){$('code').dataset.signature=signature;$('code').replaceChildren();for(const row of d.lines||[]){const li=document.createElement('li');if(row.number===line)li.className='active';for(const value of [row.number,row.text]){const span=document.createElement('span');span.textContent=value;li.append(span);}$('code').append(li);}const active=$('code').querySelector('.active');if(active)$('code').scrollTop+=active.getBoundingClientRect().top-$('code').getBoundingClientRect().top-($('code').clientHeight-active.clientHeight)/2;}
 $('job-message').textContent=state.fault||state.message||'No active operation';
 const p=state.probe_settings||{};$('plate').textContent=`Saved plate thickness: ${p.plate_thickness??'not set'} mm`;
 $('probe-phase').textContent=state.busy&&state.outcome?.action==='probe'?state.probe?.phase||'Starting':'';
 $('probe-message').textContent=state.busy&&state.outcome?.action==='probe'?state.probe?.message||'Waiting for the PC.':'Uses the probe sequence saved on your PC.';
 if($('probe-review').open&&state.probe_review!==reviewKey)$('review-note').textContent='Position or settings changed. Cancel and review again.';
 controls();draw();
}
function draw(){const canvas=$('path');if(!canvas)return;const rect=canvas.getBoundingClientRect(),ratio=Math.min(devicePixelRatio||1,2);canvas.width=Math.round(rect.width*ratio);canvas.height=Math.round(rect.height*ratio);const c=canvas.getContext('2d');c.scale(ratio,ratio);const w=rect.width,h=rect.height,colors=getComputedStyle(document.documentElement);c.fillStyle=colors.getPropertyValue('--plot');c.fillRect(0,0,w,h);
 const points=geometry.filter(p=>Array.isArray(p)&&p.length>=2&&p.every(Number.isFinite));const tool=fresh()?state?.machine:null;
 if(!points.length&&!tool){c.fillStyle=colors.getPropertyValue('--muted');c.font='14px sans-serif';c.fillText('Preview appears when generated on the PC.',16,h/2);return;}
 const all=tool?[...points,tool]:points;let minX=Infinity,minY=Infinity,maxX=-Infinity,maxY=-Infinity;for(const p of all){minX=Math.min(minX,p[0]);maxX=Math.max(maxX,p[0]);minY=Math.min(minY,p[1]);maxY=Math.max(maxY,p[1]);}
 const scale=Math.min((w-40)/Math.max(maxX-minX,20),(h-32)/Math.max(maxY-minY,20));const project=p=>[(w-(maxX-minX)*scale)/2+(p[0]-minX)*scale,h/2+((maxY+minY)/2-p[1])*scale];
 c.strokeStyle=colors.getPropertyValue('--focus');c.lineWidth=1;c.beginPath();points.forEach((p,i)=>{const q=project(p);i?c.lineTo(...q):c.moveTo(...q);});c.stroke();if(tool){const [x,y]=project(tool);c.strokeStyle=document.documentElement.classList.contains('light')?'#a23b0d':'#ffc66d';c.lineWidth=1.5;c.beginPath();c.moveTo(x-7,y);c.lineTo(x+7,y);c.moveTo(x,y-7);c.lineTo(x,y+7);c.stroke();}}
setInterval(()=>{if(paired&&socket?.readyState===WebSocket.OPEN&&!document.hidden)socket.send(JSON.stringify({type:'alive'}));if(!fresh()){controls();if(state)staleReadings();}},500);
document.addEventListener('visibilitychange',()=>{if(document.hidden&&socket?.readyState===WebSocket.OPEN){socket.send(JSON.stringify({type:'leave'}));socket.close();}});
window.addEventListener('resize',draw);theme(localStorage.getItem('contour-companion-theme')==='light');connect();
