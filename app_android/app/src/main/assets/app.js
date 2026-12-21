'use strict';
const $=id=>document.getElementById(id);
function put(id,text){const e=$(id);if(e.textContent!==String(text))e.textContent=text}
function fmt(n,d=2,s=''){return Number.isFinite(n)?(Math.abs(n)<.5*10**(-d)?0:n).toFixed(d).replace('.',',')+s:'—'}
const bridge=window.Robot;
let demo=null, connected=false, connecting=false, last=null, cfg=null, sampleAt=0, sourceId=0, isOwner=false;
let activePage='control', holdBtn=null, stopPending=false, prepareStep=0, prepareTime=0, pendingArm=0;
let buffer=[],recorded=[],recording=false,freeze=null, currentTime=0, lastClock=null, recordSource='', lastSummary=0;
let events=[],pending=null,timer,confirmAction,dirty=new Set(),driverTimeout=0,neutralTimer=0;
const fresh=()=>last && (demo || (connected && performance.now()-sampleAt<450));
const idle=()=>performance.now()>=calUntil&&!!fresh()&&!last.Arm&&!last.Test&&!last.Calibrando&&!last.Fallo&&!pendingArm&&!stopPending;
const ready=()=>idle()&&!last.IMU_REC&&!last.IMU_PAUSA&&modePending===null&&!monitor&&!waiting&&(!last.LineaOn||(trackOK()&&last.LineaVe&&last.VelOn))&&cfg&&last.Calibrado&&last.IMU_OK&&Math.abs(last.Angulo-last.Referencia)<6&&
 Math.abs(last.Giro)<17.18&&(!last.VelOn || (last.VelOK&&last.RPMValidas&&cfg.enc));
const canDrive=()=>modern()?motionReady()&&!last.Modo:!!(fresh()&&(!last.LineaOn||(trackOK()&&last.LineaVe))&&isOwner&&last.Arm&&last.Calibrado&&last.IMU_OK&&last.VelOK&&last.VelOn&&
 last.RPMValidas&&cfg&&cfg.enc&&!last.Fallo&&!stopPending);
function notify(text){
 put('toast',text);$('toast').hidden=false;clearTimeout(timer);
 timer=setTimeout(()=>$('toast').hidden=true,3500);
}
function banner(text=''){put('banner',text);$('banner').hidden=!text}
function log(s){
 events.unshift(new Date().toLocaleTimeString('es-CL',{hour12:false})+'  '+s);
 if(events.length>65)events.pop();
 put('console',events.join('\n'));
}
function ask(title,body,label,action,check=''){
 release();put('question',title);put('message',body);put('yes',label);
 $('extras').replaceChildren();$('yes').disabled=!!check;
 if(check){
  const text=document.createElement('label'),box=document.createElement('input');box.type='checkbox';
  text.append(box,document.createTextNode(check));$('extras').appendChild(text);
  box.onchange=()=>$('yes').disabled=!box.checked;
 }
 confirmAction=action;$('veil').hidden=false;$('dialog').scrollTop=0;$('toast').hidden=true;
}
function closeDialog(){$('veil').hidden=true;confirmAction=null}
$('cancel').onclick=closeDialog;
$('yes').onclick=()=>{const cb=confirmAction;closeDialog();if(cb)cb()};
document.addEventListener('keydown',e=>{if(e.key==='Escape')closeDialog()});
function switchPage(id){
 release();activePage=id;
 for(let el of document.querySelectorAll('.page'))el.hidden=el.id!==id;
 for(let b of document.querySelectorAll('nav button')){
  b.classList.toggle('selected',b.dataset.page===id);
  b.setAttribute('aria-pressed',String(b.dataset.page===id));
 }
 window.scrollTo(0,0);render();
}
for(const el of document.querySelectorAll('[data-page]'))el.onclick=()=>switchPage(el.dataset.page);
function resetLink(){
 calEpoch++;modePending=manualSign=null;braking=false;$('turn').value=30;$('turn').oninput();
 clearTrack();sourceId++;demo=null;connected=connecting=false;isOwner=false;cfg=last=lastClock=freeze=null;
 if(holdBtn)holdBtn.classList.remove('held');holdBtn=null;clearTimeout(driverTimeout);
 pendingArm=prepareStep=0;pending=null;stopPending=false;clearTimeout(neutralTimer);currentTime=0;buffer=[];
 recording=false;dirty.clear();events=[];put('console','');$('diagnostics').hidden=true;
 closeDialog();$('toast').hidden=true;banner();$('speed').value=3;$('speed').oninput();
 for(let g of groups){loadGroup(g,g[2].map(()=>''));tip(g[0],'')}
 put('pause','Pausar');put('hz','—');
}
function practice(){
 resetLink();demo=new Practice();
 // Arranque didáctico con un ejemplo en movimiento, aislado del canal Bluetooth.
 demo.command('CPR 1440 1440');demo.command('ESIGN -1 1');demo.command('CAL');
 for(let i=0;i<51;i++)demo.sample();
 demo.command('VEL 0');demo.command('ARM');isOwner=true;
 for(let i=0;i<201;i++)handleFrame(frameOf(demo.sample()));
 {readConfig(demo.status());readTrack(demo.trackStatus());signReport(demo.msign)}log('Simulación local. Ningún dato se envía a la placa.');
 switchPage('control');
}
function offline(message){
 resetLink();banner(message);log(message);switchPage('control');
}
$('connect').onclick=()=>{
 if(connecting){notify('Termina la selección en Android.');return}
 if(connected){
  ask('Cerrar enlace','Se solicitará STOP y se cerrará Bluetooth. Sujeta el robot antes de continuar.','Desconectar',()=>bridge.disconnect());return;
 }
 if(!bridge){
  ask('Vista de práctica','Para conectarte a BALANCIN, abre esta misma interfaz desde la app Android en un teléfono con Bluetooth clásico.','Entendido',()=>{});return
 }
 ask('Conectar al ESP32','Vincula BALANCIN en los ajustes de Android. Al conectar, el panel leerá el estado sin activar los motores.\n\nSi sales de la app, se solicitará STOP. Sujeta el robot antes de cambiar de aplicación.','Buscar vínculo',()=>{
  resetLink();connecting=true;switchPage('control');bridge.connect();
 });
};
function send(cmd){
 if(!demo&&!connected){notify('Conecta el robot o abre la demo.');return false}
 if(cmd!=='STOP'&&cmd!=='STATUS'&&cmd!=='VEL 0'&&!fresh()){notify('Esperando telemetría válida.');return false}
 if(demo){
   demo.command(cmd);
   if(cmd==='STATUS'){readConfig(demo.status());readTrack(demo.trackStatus());signReport(demo.msign)}
   if(cmd==='ENC')diagnose('ENC_L A=0 B=0 invalid=0 · ejemplo');
   if(cmd==='ENC')diagnose('ENC_R A=0 B=0 invalid=0 · ejemplo');
 }else if(!bridge.send(cmd)){notify('Orden bloqueada. Revisa la telemetría y el estado.');return false}
 if(cmd!=='STATUS')log('→ '+cmd);
 return true;
}
function after(ms,fn){
 const epoch=sourceId;setTimeout(()=>{if(epoch===sourceId&&(demo||connected))fn()},ms);
}
function query(){send('STATUS')}
function later(){after(230,query)}
$('query').onclick=$('sync').onclick=()=>{log('→ STATUS');query()};
$('enc').onclick=()=>send('ENC');
$('clearLog').onclick=()=>{events=[];put('console','')};
function diagnose(s){
 $('diagnostics').hidden=false;
 if(s.startsWith('ENC_L'))put('diagnostics',s);
 else put('diagnostics',$('diagnostics').textContent+'\n'+s);
}
function receive(type,s){
 if(type==='offline'){offline(s);return}
 if(type==='notice'){notify(s);return}
 if(type==='connecting'){banner(s);return}
 if(type==='linked'){
  connected=true;connecting=false;log('SPP conectado · '+s);banner('Esperando la primera trama válida…');render();return
 }
 if(type!=='line'||!connected)return;
 if(s.startsWith('Angulo:')){const f=frameOf(s);if(f)handleFrame(f);return}
 if(s.startsWith('Kp=')){readConfig(s);return}
 if(s.startsWith('LINEA=')){readTrack(s);return}
 if(/^MODO=/.test(s)){const match=/ MSIGN=(-?1)$/.exec(s);if(match)signReport(+match[1]);return}
 if(/^(MODO |MANUAL |FRENAR|IMU OK)/.test(s)){log(s);return}
 if(monitorData(s))return;
 if(s.startsWith('ENC_'))diagnose(s);
 if(/^(OK:|STOP |TELEM |ERROR:|FALLO:|CAL |CAL:|ARM |CONFIG |VEL |TEST |ENC_)/.test(s)){
   log(s);
   if(/rechaz|fallida|ERROR:|FALLO:/.test(s)){
     pendingArm=prepareStep=0;
     if(pending)tip(pending.key,'Rechazado','warn');
     pending=null;notify(s);later();
   }else if(s.startsWith('CAL OK'))later();
 }
}
window.receive=receive;
function handleFrame(f){
 const old=last;
 if(old && old.t_ms===f.t_ms)return;
 const first=!old;
 if(lastClock!==null){
  let dt=f.t_ms-lastClock;
  if(dt<0&&lastClock>4200000)dt+=4294967.296;
  if(dt<0){stopNow();recording=false;buffer=[];cfg=null;clearTrack();banner('La placa se reinició. Consulta STATUS y vuelve a verificar el montaje.');later();dt=0}
  currentTime+=dt;
 }
 lastClock=f.t_ms;last=f;sampleAt=performance.now();
 if(f.Modo!==undefined){
  if(modePending===f.Modo||(modePending===2&&f.VelMarcha>0))modePending=null;
  if(braking&&!f.Mando&&!f.VelMarcha&&!f.VelCmd&&!f.GiroCmd&&!f.EstadoLinea)braking=false;
 }
 f.t=currentTime;
 buffer.push(f);while(buffer.length>1&&(currentTime-buffer[0].t>8100||buffer.length>260))buffer.shift();
 if(recording){
   f.gains=cfg?[...cfg.PID,...cfg.VPI,cfg.TRIM[0],cfg.MAXANG[0]]:[];
   recorded.push(f);
   if(recorded.length>=15000){recording=false;notify('Límite de registro alcanzado. Guarda el CSV.')}
 }
 if(first&&connected){banner();log('Telemetría válida · '+(modern()?49:f.LineaOn===undefined?33:37)+' campos');if(!cfg)later()}
 if(pendingArm && f.Arm){pendingArm=0;isOwner=true;log('ARM confirmado por telemetría');later()}
 if(stopPending && !f.Arm && !f.Test && !f.Calibrando){
   stopPending=false;isOwner=false;log('Desarmado según telemetría.');later();
 }
 if(f.Fallo||(!f.IMU_OK&&!f.IMU_PAUSA&&!f.Calibrando)){
   if(!old||old.Fallo!==f.Fallo||old.IMU_OK!==f.IMU_OK)banner('Fallo de la placa o IMU sin datos. Revisa el hardware antes de reiniciar.');
   if(isOwner)stopNow();
 }
 if(old&&!old.IMU_OK&&f.IMU_OK&&!f.Fallo)banner();
 if(old&&old.Arm&&!f.Arm){
   isOwner=false;release(false);later();
   if(recording){recording=false;notify('Fin del tramo armado. Puedes guardar el CSV.')}
 }
 if(old&&old.Calibrando&&!f.Calibrando){later();notify(f.Calibrado?'Calibración confirmada.':'Calibración incompleta. Revisa los mensajes.')}
 if(holdBtn&&(!canDrive()||(old&&old.LineaOn!==f.LineaOn))){release();notify('Avance interrumpido. Revisa el modo y la línea.')}
 if(prepareStep===3 && f.VelOK && f.RPMValidas)advanceSetup();
}
function readConfig(line){
 const x=statusOf(line);if(!x){log('STATUS incompleto. Reintenta la lectura.');return}
 const was=cfg;cfg=x;
 log('← STATUS · PID '+x.PID.join(' ')+' · '+x.reason);
 for(const g of groups){
  const k=g[0];
  if(!dirty.has(k) && !(k==='CPR'&&x.CPR.includes(0)))loadGroup(g,x[k]);
  put('actual'+k, k+'  '+x[k].join(' ')+(k==='ESIGN'?(x.enc?' · confirmado':' · sin confirmar'):''));
 }
 if(pending){
   const k=pending.key;
   const matched=x[k].every((v,i)=>Math.abs(v-pending.values[i])<.00001)&&(k!=='ESIGN'||x.enc);
   if(matched){
    pending=null;
    const group=groups.find(g=>g[0]===k);
    if(group[2].every((_,i)=>numberInput($(k+i).value)===x[k][i])){
      dirty.delete(k);tip(k,'Confirmado','ok');
    }
    notify(k+' confirmado por STATUS.');
   }
 }
 if(prepareStep)advanceSetup();
 if(!was||x.reason!==was.reason)put('pidSource',(demo?'Simulación':'Lectura de STATUS')+' · '+x.reason);
 render();
}
function advanceSetup(){
 if(!prepareStep || !idle() || !cfg)return;
 if(prepareStep===1 && cfg.CPR[0]===1440 && cfg.CPR[1]===1440){
   prepareStep=2;if(!send('ESIGN -1 1'))prepareStep=0;later();
 }else if(prepareStep===2 && cfg.enc && cfg.ESIGN.join(' ')==='-1 1'){
   prepareStep=3;advanceSetup();
 }else if(prepareStep===3 && last.VelOK && last.RPMValidas){
   prepareStep=4;if(!send('VEL 0'))prepareStep=0;later();
 }else if(prepareStep===4&&cfg.vel&&last.VelOn){
   prepareStep=0;notify('PI de velocidad confirmado con consigna cero.');
 }
}
$('prepare').onclick=()=>{
 if(last.VelOn){
   ask('Solo equilibrio angular','Se desactivará el PI de velocidad. El avance y el retroceso quedarán deshabilitados.','Enviar VOFF',()=>{if(idle()&&send('VOFF'))later()});return;
 }
 ask('Preparar velocidad','Valores documentados para ruedas de 32 mm.\n\n1. CPR 1440 1440\n2. ESIGN -1 1\n3. VEL 0 tras validar las lecturas\n\nEsto sustituye la configuración de encoders. Para otros valores usa Ajustes PID.','Configurar',()=>{
  if(idle()&&send('CPR 1440 1440')){
    prepareStep=1;prepareTime=performance.now();later();
  }
 },demo?'Preparar el ejemplo sin enviar órdenes reales.':'Verifiqué 1440 cuentas por vuelta y los sentidos de ambos encoders.');
};
$('cal').onclick=()=>ask('Calibrar la IMU','Mantén el robot vertical e inmóvil hasta reunir 400 muestras válidas. La calibración devuelve TRIM a cero.',modern()?'Iniciar CALI':'Iniciar CAL',()=>{
 if(idle()&&send(modern()?'CALI':'CAL'))later()
});
$('arm').onclick=()=>{
 if(!ready())return;
 const message=(last.LineaOn?'Modo de línea seleccionado. Comprueba la pista antes de iniciar.\n':'')+'PID '+cfg.PID.join(' ')+'\n'+(last.VelOn?'PI de velocidad activo.':'Solo PID angular. No habrá conducción.')+
  (demo?'\n\nPráctica con datos ficticios.':'\n\nConfirma el montaje real, la polaridad de los motores y un área de prueba despejada. STOP corta el par y el robot puede caer.');
 ask('Activar equilibrio',message,'Enviar ARM',()=>{
  if(!ready()){notify('La postura cambió. Verifica la vertical.');return}
  if(send('ARM')){pendingArm=performance.now();later()}
 },demo?'Activar únicamente la simulación.':'Verifiqué ejes, signos, motores y postura. El robot está sujeto.');
};
function stopNow(){
 calEpoch++;calUntil=0;modePending=null;braking=false;closeDialog();release(false);pendingArm=prepareStep=0;pending=null;isOwner=false;
 if(connected||demo){
  stopPending=true;clearTimeout(neutralTimer);
  if(send('STOP')){notify(demo?'Parada simulada.':'STOP solicitado. Verifica la parada física.');later()}
  else{banner('No se pudo enviar STOP. Verifica los motores.')}
 }else if(connecting && bridge)bridge.disconnect();
 render();
}
// En pantalla táctil, STOP se pide al primer contacto. También admite teclado.
let stopTouch=-1000;
$('stop').onpointerdown=e=>{if(e.button===0){stopTouch=performance.now();stopNow()}};
$('stop').onclick=e=>{if(e.detail===0||performance.now()-stopTouch>600)stopNow()};
$('speed').oninput=()=>put('speedVal',fmt(+$('speed').value/100,2,' m/s'));
function release(transmit=true){
 if(!holdBtn)return;
 holdBtn.classList.remove('held');holdBtn=null;clearTimeout(driverTimeout);
 if(transmit&&(connected||demo)){
  if(modern()){brake();return}
  if(!send('VEL 0')){stopNow();return}
  // Si el mando se suelta y la consigna no vuelve a cero, solicitar desarme.
  clearTimeout(neutralTimer);
  neutralTimer=setTimeout(()=>{
   if(connected && !holdBtn && isOwner && (!fresh() || Math.abs(last.VelCmd)>.001)){
    stopNow();banner('VEL 0 sin confirmar. Se solicitó STOP. Verifica la parada física.');
   }
  },380);
 }
}
function press(b,sign){
 if((last&&last.LineaOn&&sign<0)||!canDrive()||holdBtn||!$('veil').hidden)return;
 const v=sign*Number($('speed').value)/100;
 if(send('VEL '+v)){
  clearTimeout(neutralTimer);
  b.classList.add('held');holdBtn=b;
  if(bridge&&connected)bridge.pulse(true);
  driverTimeout=setTimeout(()=>{
   if(holdBtn&&(!canDrive()||Math.abs(last.VelCmd-v)>.001)){release();notify('La placa no confirmó la consigna.')}
  },450);
 }
}
for(let [id,sign] of [['forward',1],['back',-1]]){
 let b=$(id);
 b.onpointerdown=e=>{if(e.button||!e.isPrimary)return;b.setPointerCapture(e.pointerId);press(b,sign)};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=b.onblur=()=>{if(holdBtn===b)release()};
 b.onkeydown=e=>{if([' ','Enter'].includes(e.key)){e.preventDefault();if(!e.repeat)press(b,sign)}};
 b.onkeyup=e=>{if([' ','Enter'].includes(e.key))release()};
 b.oncontextmenu=e=>e.preventDefault();
}
window.addEventListener('blur',()=>release());
document.addEventListener('visibilitychange',()=>{if(document.hidden)release()});

// Editor. Se envían números con punto decimal, únicamente tras confirmar.
function tip(k,text,cls=''){put('tip'+k,text);$('tip'+k).className='flag '+cls}
function loadGroup(g,vals){vals.forEach((v,i)=>$(g[0]+i).value=String(v).replace('.',','))}
function operatorEdit(k){dirty.add(k);tip(k,'Sin enviar','warn')}
function groupOK(k){
 if(!cfg||!fresh()||last.VelMarcha||last.Mando||pending||pendingArm||prepareStep||stopPending||last.Fallo||last.Test||last.Calibrando||holdBtn)return false;
 return !last.Arm || (isOwner && ['PID','TRIM','VPI','MAXANG'].includes(k));
}
function apply(g){
 const k=g[0],items=g[2].map((_,i)=>$(k+i).value);
 const values=validate(g,items);
 if(!values){
  tip(k,'Revisar valores','warn');
  notify(k==='ESIGN'?'Cada signo debe ser 1 o −1.':'Revisa los rangos y la cantidad de decimales indicados.');return
 }
 if(!groupOK(k)){notify('Lee STATUS y comprueba si debes enviar STOP.');return}
 const cmd=k+' '+values.join(' ');
 ask('Aplicar '+k,cmd+'\n\n'+(demo?'Solo cambiará la simulación.':
 'La placa aplica el cambio en RAM. '+(last.Arm?'El robot está armado. El ajuste puede afectar la estabilidad de inmediato.':'La app pedirá STATUS para comprobar los valores.')),
 'Aplicar',()=>{
  if(groupOK(k)&&send(cmd)){
    pending={key:k,values,time:performance.now()};
    tip(k,'Verificando…');later();after(850,()=>{if(pending)query()});
  }else notify('Estado incompatible. No se aplicó el ajuste.');
 },!demo&&last.Arm?'Confirmo el ajuste en marcha.':'');
}
function makeSettings(){
 for(const g of groups){
  const [k,title,labels,lo,hi,places]=g;
  const el=document.createElement('article');el.className='group';el.id='group'+k;
  const inputs=labels.map((l,i)=>'<label>'+l+'<input id="'+k+i+'" inputmode="decimal" autocomplete="off" maxlength="12"><span>'+
    (k==='ESIGN'?'−1 o 1':lo[i]+' a '+hi[i])+' · '+(places[i]?places[i]+' dec.':'entero')+'</span></label>').join('');
  el.innerHTML='<div class="row"><h3>'+title+'</h3><button class="link" id="read'+k+'">Recuperar</button></div>'+
   '<div class="current" id="actual'+k+'">Sin lectura</div><div class="inputs" style="grid-template-columns:repeat('+labels.length+',minmax(0,1fr))">'+inputs+'</div>'+
   '<div class="row"><span class="flag" id="tip'+k+'"></span><button class="mainBtn" id="send'+k+'">Aplicar '+k+'</button></div>';
  $('config').appendChild(el);
  for(let i=0;i<labels.length;i++)$(k+i).oninput=()=>operatorEdit(k);
  $('send'+k).onclick=()=>apply(g);
  $('read'+k).onclick=()=>{
   if(!cfg)return;
   loadGroup(g,cfg[k]);dirty.delete(k);tip(k,'Última lectura');
  };
  if(k==='PID'){
    const p=document.createElement('p');p.textContent='Puedes usar coma o punto decimal.';el.appendChild(p);
  }
  if(k==='CPR'){
    const p=document.createElement('p');p.textContent='Una lectura 0 indica falta de configuración. Confirma las cuentas por vuelta antes de aplicar.';el.appendChild(p);
  }
  if(k==='ESIGN'){
    const b=document.createElement('button');b.id='zeroSpeed';b.className='wide';b.textContent='Activar PI con VEL 0';el.appendChild(b);
    b.onclick=()=>{if(idle()&&send('VEL 0'))later()};
  }
 }
}
function dial(){
 let parts='';
 for(let a=-30;a<=30;a+=2){
  const degrees=a*2.5,major=a%10===0,c=a===0?'#007469':Math.abs(a)>=26?'#c32936':major?'#35776f':'#9aafb4';
  parts+='<path transform="rotate('+degrees+' 115 117)" d="M115 15v'+(major?10:5)+'" stroke="'+c+'" stroke-width="'+(major?2.6:1.6)+'" stroke-linecap="round"/>';
  if(major && a!==0){
   const rad=degrees*Math.PI/180;
   parts+='<text x="'+(115+83*Math.sin(rad))+'" y="'+(120-83*Math.cos(rad))+'" text-anchor="middle" font-size="10" fill="#405665">'+a+'°</text>';
  }
 }
 $('dialMarks').innerHTML=parts;
}
const metrics={
 turning:[['GiroCmd','GiroManual'],['Solicitado','Aplicado'],' V',.5],
 line:[['Linea_mm'],['Error de línea'],' mm',20],
 diff:[['LineaU'],['Giro diferencial'],' V',.5],
 a:[['Angulo','Referencia'],['Ángulo','Referencia'],'°',2],
 v:[['Voltaje'],['Control'],' V',1],
 terms:[['P','I','D'],['P','I','D'],' V',.1],
 speed:[['Vel','VelCmd'],['Medida','Consigna'],' m/s',.05],
 wheel:[['RPM_L','RPM_R'],['Izquierda','Derecha'],' rpm',10]
};
function plot(id,metric,data){
 const cv=$(id),mini=id==='mini',w=cv.clientWidth,h=cv.clientHeight;
 if(!w||!h)return;
 const ratio=Math.min(devicePixelRatio||1,3);
 if(cv.width!==Math.round(w*ratio)||cv.height!==Math.round(h*ratio)){
  cv.width=Math.round(w*ratio);cv.height=Math.round(h*ratio);
 }
 const pen=cv.getContext('2d');pen.setTransform(ratio,0,0,ratio,0,0);pen.clearRect(0,0,w,h);
 let [ks,labels,unit,limit]=metrics[metric];
 let colors=['#007469','#ac5b00','#5055bf'];
 const end=data.length?data[data.length-1].t:0;
 const ok=f=>metric==='turning'?Number.isFinite(f.GiroCmd):metric==='line'?f.LineaVe:metric==='diff'?Number.isFinite(f.LineaU):metric==='wheel'?f.RPMValidas:metric==='speed'?f.VelOK:true;
 for(const frame of data)if(ok(frame))for(const k of ks)limit=Math.max(limit,Math.abs(frame[k]));
 limit=Math.ceil(limit*100)/100;
 const left=mini?0:51,right=w-2,top=mini?4:10,bot=mini?h-5:h-23;
 const x=d=>right+(d.t-end)*(right-left)/8000,y=v=>top+(1-v/limit)*(bot-top)/2;
 pen.lineWidth=1;pen.fillStyle='#465e70';pen.font='10px system-ui';
 for(let i=0;i<=4;i++){
  const xx=left+i*(right-left)/4,yy=top+i*(bot-top)/4;
  pen.strokeStyle='#e0e9ed';pen.beginPath();pen.moveTo(xx,top);pen.lineTo(xx,bot);pen.stroke();
  if(!mini||i%2===0){
   pen.strokeStyle=i===2?'#a6bac4':'#e0e9ed';pen.beginPath();pen.moveTo(left,yy);pen.lineTo(right,yy);pen.stroke();
  }
  if(!mini){
   pen.textAlign='right';if(i%2===0)pen.fillText(fmt(limit*(1-i/2),limit<1?2:1),left-7,yy+3);
   pen.textAlign=i===0?'left':i===4?'right':'center';pen.fillText((i-4)*2+' s',xx,bot+16);
  }
 }
 pen.save();pen.beginPath();pen.rect(left,0,right-left,h);pen.clip();
 ks.forEach((k,i)=>{
  pen.beginPath();pen.strokeStyle=colors[i];pen.lineWidth=i?1.45:1.9;
  pen.setLineDash(i===1?[5,4]:[]);
  let prev=null;
  for(let f of data){
   if(!ok(f)){prev=null;continue}
   if(!prev||f.t-prev.t>180)pen.moveTo(x(f),y(f[k]));
   else pen.lineTo(x(f),y(f[k]));prev=f;
  }
  pen.stroke();
 });
 pen.restore();
 if(!mini)$('keys').innerHTML=labels.map((l,i)=>'<span><i class="key" style="background:'+colors[i]+'"></i>'+l+' ('+unit.trim()+')</span>').join('');
}
$('pause').onclick=()=>{freeze=freeze?null:buffer.slice();put('pause',freeze?'Reanudar':'Pausar');render()};
$('metric').onchange=()=>render();
function recordStart(){
 if(!fresh())return;
 recorded=[];recording=true;recordSource=demo?'simulacion':'bluetooth';lastSummary=0;
 put('rms','—');put('peak','—');log('Inicio de registro · '+recordSource);notify('Grabación iniciada.');
}
$('record').onclick=()=>{
 if(recording){recording=false;log('Fin de registro');render();return}
 if(recorded.length)ask('Nuevo registro','Se reemplazarán las muestras de la última grabación en memoria.','Reemplazar',recordStart);
 else recordStart();
};
function csv(){
 const head=['origen','tiempo_relativo_ms',...fields,...extra,...finalFields,'Kp','Ki','Kd','Kp_vel','Ki_vel','TRIM','MAXANG'];
 const rows=[head.join(';')];
 for(const f of recorded){
   let v=[Math.round(f.t-recorded[0].t),...fields.map(k=>f[k]),...extra.concat(finalFields).map(k=>f[k]===undefined||(k==="Linea_mm"&&!f.LineaVe)?"":f[k]),...(f.gains.length?f.gains:Array(7).fill(''))];
   rows.push(recordSource+';'+v.map(x=>String(x).replace('.',',')).join(';'));
 }
 return rows.join('\r\n')+'\r\n';
}
$('save').onclick=()=>{
 if(!recorded.length||recording)return;
 const save=()=>{
  const body=csv();
  if(bridge)bridge.saveCsv(body);
  else{
   const link=document.createElement('a');link.download='Balancin32_'+recordSource+'.csv';
   link.href=URL.createObjectURL(new Blob(['\ufeff'+body],{type:'text/csv;charset=utf-8'}));link.click();
   setTimeout(()=>URL.revokeObjectURL(link.href),3000);
  }
 };
 if(connected)ask('Guardar CSV','El selector de archivos pausa la app y cierra Bluetooth. Sujeta el robot. El registro se conserva al volver.','Guardar',save);
 else save();
};
function showStats(){
 const n=recorded.length;
 put('nSamples',(n?(recordSource==='simulacion'?'Demo · ':'BT · '):'')+n+' muestras');
 put('duration',n?fmt((recorded[n-1].t-recorded[0].t)/1000,1,' s'):'—');
 if(!recording||performance.now()-lastSummary>500){
   const s=rms(recorded);put('rms',s?fmt(s.rms,2,'°'):'—');put('peak',s?fmt(s.peak,2,'°'):'—');
   lastSummary=performance.now();
 }
 put('record',recording?'Finalizar':'Grabar');$('record').classList.toggle('running',recording);
 $('save').disabled=recording||n===0||(!demo&&connected&&!idle());
 $('record').disabled=!fresh()&&!recording;
 put('recHint',connected&&!idle()?'Para guardar, finaliza y detén el robot.':'Hasta 15 000 muestras en memoria. RMS del error θ − θref y pico de |θ| con motores activos.');
}
function showData(f){
 plot('big',$('metric').value,freeze||buffer);showStats();
 let points=buffer.filter(p=>currentTime-p.t<1000);
 put('hz',freeze?'Gráfico en pausa':fresh()?points.length+' muestras/s':'Sin datos');
 const rows=[['Vel. (m/s)','Vel',3,'VelOK'],['RPM','RPM',1,'RPMValidas'],['PWM firmado','PWM',0],['Cuentas','Cuenta',0],['Cuentas/s','CPS',1]];
 $('wheels').innerHTML=rows.map(([label,k,d,valid])=>'<tr><td>'+label+'</td>'+['L','R'].map(w=>'<td>'+(!valid||f[valid]?fmt(f[k+'_'+w],d):'—')+'</td>').join('')+'</tr>').join('');
 const items=[['Ángulo','Angulo','°'],['Referencia','Referencia','°'],['Ángulo bruto','AnguloBruto','°'],['Offset','Offset','°'],['Giroscopio','Giro',' °/s'],['Acción P','P',' V'],['Acción I','I',' V'],['Acción D','D',' V'],['Control total','Voltaje',' V'],['Consigna','VelCmd',' m/s'],['Rampa','VelRef',' m/s'],['Aporte del PI','InclinacionVel','°']];
 if(f.Modo!==undefined)items.push(['Giro solicitado','GiroCmd',' V'],['Giro aplicado','GiroManual',' V'],['Crucero','VelMarcha',' m/s'],['Búsqueda','Busqueda_s',' s'],['Errores IMU','IMU_ERR',''],['Muestras CALI','CAL_N',''],['Descartadas','CAL_DESC','']);
 $('details').innerHTML=items.map(([label,k,u])=>'<div class="reading"><span>'+label+'</span><b>'+fmt(f[k],3,u)+'</b></div>').join('');
}

function render(){
 const ok=!!fresh(),f=ok?last:{};
 const state=!ok?'Sin datos':f.Fallo?'Fallo':f.Test?'Prueba activa':stopPending?'Parando…':f.Calibrando?'Calibrando':f.Arm?'En equilibrio':pendingArm?'Activando…':f.Calibrado?'Calibrado':'Sin calibrar';
 put('subhead',demo?'Demo · Sin conexión':connected?'BALANCIN · Bluetooth':connecting?'Conectando…':'Sin conexión');
 put('connectText',connected?'Desconectar':connecting?'Esperando':'Conectar');
 $('connect').classList.toggle('live',connected);
 $('connect').disabled=connecting;
 $('practice').hidden=connected||connecting;
 put('practice',demo?'Salir de la simulación':'Iniciar simulación');
 $('stop').disabled=!demo&&!connected;
 $('redDot').hidden=!recording;
 put('source',demo?'Simulación':connected?'Bluetooth':'Sin enlace');
 $('source').classList.toggle('active',connected&&ok);
 put('state',state);$('led').className=f.Fallo?'bad':f.Arm?'on':'';
 $('save').disabled=recording||!recorded.length||(!demo&&connected&&!idle());
 showTrack(f);
 const allow=ok&&cfg&&!pending&&!prepareStep&&!stopPending;
 if(activePage==='control'){
  put('angle',fmt(f.Angulo,2,'°'));put('ref',fmt(f.Referencia,2,'°'));put('volts',fmt(f.Voltaje,2,' V'));
  put('velocity',f.VelOK?fmt(f.Vel,3,' m/s'):'—');
  const a=Math.max(-30,Math.min(30,f.Angulo||0));
  $('chassis').style.transform='rotate('+a+'deg)';$('pointer').style.transform='rotate('+a*2.5+'deg)';
  $('angle').style.color=Math.abs(a)>=25?'var(--red)':'var(--mint)';
  plot('mini','a',buffer);
  $('query').disabled=!ok;$('cal').disabled=!idle()||!f.IMU_OK||!!prepareStep||!!pending;
  $('arm').disabled=!allow||!ready();
  put('arm',f.Arm?'Motores activos':'Activar motores');
  $('prepare').disabled=!allow||!idle();
  $('prepare').hidden=!ok||!!f.Arm;
  put('prepare',prepareStep?'Verificando paso '+Math.min(3,prepareStep)+' de 3…':f.VelOn?'Desactivar PI de velocidad':'Preparar encoders y velocidad');
  put('velState',!ok?'Sin lectura':f.VelOn?'PI activo':'PI inactivo');
  $('back').disabled=!canDrive()||!!f.LineaOn;$('forward').disabled=!canDrive();
  $('speed').disabled=!ok||!!holdBtn;
  const prompt=monitor?'Cierra el monitor en Pista antes de activar motores.':calUntil>performance.now()?'Calibrando sensores de pista…':f.LineaOn&&!f.LineaVe?'Sin línea. Revisa la pista o selecciona Manual.':!ok?'Conecta BALANCIN o inicia la simulación.':f.Fallo||!f.IMU_OK?'Revisa la IMU y el estado del robot.':
    f.Calibrando?'Sostén el robot vertical e inmóvil.':f.Test?'Prueba externa activa. Envía STOP.':
    f.Arm?(demo?'Simulación sin conexión al robot.':isOwner?'Sujeta el robot antes de salir. La app enviará STOP.':'Armado desde otro enlace. Usa STOP antes de tomar el control.'):
    !f.Calibrado?'Mantén el robot vertical e inmóvil y pulsa Calibrar.':!cfg?'Consulta el estado para verificar los parámetros.':
    !ready()?'Comprueba la postura, el giro y los encoders.':f.VelOn?'Preparado para activar el equilibrio con PI.':'Solo PID angular. Para conducir, prepara los encoders.';
  put('prompt',prompt);
  put('moveHint',!ok?'Los mandos se habilitan al recibir datos válidos y activar el equilibrio con PI.':f.LineaOn?'Seguimiento · '+(f.LineaVe?'Mantén Avanzar. El giro puede continuar al soltar.':'Sin línea. Avance bloqueado.'):canDrive()?'Mantén pulsado para avanzar o retroceder.':
      f.Arm?'Para configurar el PI primero detén y sujeta el robot.':'Requiere CPR, ESIGN, velocidad válida y motores activos.');
 }
 if(activePage==='tuning'){
  put('pidSource',cfg?(demo?'Simulación':'Lectura de STATUS')+' · '+cfg.reason:'Esperando lectura de STATUS');
  $('sync').disabled=!ok;
  for(let [k] of groups){
    $('send'+k).disabled=!groupOK(k);$('read'+k).disabled=!cfg;
    if(!cfg)put('actual'+k,'Sin lectura');
    for(const box of $('group'+k).querySelectorAll('input'))box.disabled=!cfg;
    if(!dirty.has(k)&&!pending&&f.Arm&&!['PID','TRIM','MAXANG','VPI'].includes(k))tip(k,'Requiere STOP');
    else if($('tip'+k).textContent==='Requiere STOP')tip(k,'');
  }
  $('zeroSpeed').disabled=!allow||!idle()||!f.VelOK||!cfg.enc||!!f.VelOn;
 }
 if(activePage==='data'){$('pause').disabled=!ok;$('enc').disabled=!ok;showData(f)}
 updateModern(f);
}
$('practice').onclick=()=>{
 if(connected||connecting)return;
 if(demo){resetLink();switchPage('control');return}
 practice();
};
// La presencia de los cuatro campos y el segundo STATUS habilitan Pista.
let track=null,monitor='',levels=[],monitorAt=0,calUntil=0,edited=false,waiting=null;
const monitors=['LMON','IMU','BUSCAR'];
function clearTrack(){
 track=null;monitor='';levels=[];monitorAt=calUntil=0;edited=false;waiting=null;
 put('monitorText','');$('metric').value='a';
}
function readTrack(s){
 const info=/^LINEA=([01]) CAL_LINEA=([01]) ESTADO=\S+ Vsol=[\d.-]+ Busqueda_s=[\d.]+ \| /.exec(s);
 if(info)s='LINEA='+info[1]+' '+s.slice(info[0].length);
 const m=/^LINEA=([01]) LPD=([\d.,]+) LSIGN=(-?1) \| blanco=([\d,]+) negro=([\d,]+)$/.exec(s);
 if(!m)return;
 const pd=validate(pdGroup,m[2].split(',')),w=m[4].split(',').map(Number),b=m[5].split(',').map(Number);
 if(!pd||[w,b].some(a=>a.length!==6||a.some(x=>!Number.isInteger(x)||x>4095)))return;
 track={cal:info?+info[2]:null,pd,sign:+m[3],w,b,on:+m[1]};
 if(waiting&&[pdCommand(), 'LSIGN '+track.sign,'LINEA '+track.on,'AUTOTRIM '+(cfg&&cfg.auto)].includes(waiting)){
  if(waiting.startsWith('LPD'))edited=false;
  notify(waiting+' confirmado por STATUS.');waiting=null;
 }
 if(!edited)loadGroup(pdGroup,pd);
 put('pdRead','LPD '+pd.join(' ')+' · LSIGN '+track.sign);
}
function pdCommand(){return 'LPD '+track.pd.join(' ')}
function monitorData(s){
 if(s.startsWith('LMON D2..D7=')){
  if(monitor==='LMON'){
   const values=s.split('|')[0].split('=')[1].trim().split(/\s+/).map(Number);
   if(values.length===6&&values.every(Number.isFinite)){levels=values;monitorAt=performance.now()}
  }
  return true;
 }
 if(/^(IMU ax=|BUSCAR (angulo|bruto)=)/.test(s)){
  if(monitor&&s.startsWith(monitor+' ')){put('monitorText',s);monitorAt=performance.now()}
  return true;
 }
 if(/^AUTOTRIM: TRIM=/.test(s)){if(cfg)query();return true}
 if(/^(LCAL|LINEA |AUTOTRIM )/.test(s)){log(s);if(/^LCAL (OK|debil|rechazada)/.test(s)){calUntil=0;notify(s);later()}return true}
 return false;
}
function trackOK(){return !!(fresh()&&cfg&&track&&last.LineaOn!==undefined)}
function trackEdit(){return trackOK()&&idle()&&!waiting&&!pending&&!prepareStep}
function trackAction(cmd){
 if(!trackEdit())return;
 const on=cmd==='LINEA 1';
 ask('Confirmar ajuste',cmd+(on?'\nEl robot puede girar incluso con velocidad cero. Para desactivar el giro, vuelve a Manual con los motores detenidos.':''),'Enviar',()=>{
  if(!trackEdit()||(on&&(!last.LineaVe||!last.VelOn||!last.VelOK)))return notify('Revisa el estado de la pista y del PI.');
  if(send(cmd)){
   waiting=cmd;later();
   after(2100,()=>{if(waiting===cmd){waiting=null;notify('Cambio sin confirmar. Consulta STATUS.')}});
  }
 });
}
$('trackSync').onclick=query;
$('lineSwitch').onclick=()=>trackAction('LINEA '+(last.LineaOn?0:1));
$('autoSwitch').onclick=()=>trackAction('AUTOTRIM '+(cfg.auto?0:1));
$('sign').onclick=()=>trackAction('LSIGN '+(-track.sign));
$('restorePD').onclick=()=>{edited=false;loadGroup(pdGroup,track.pd)};
for(let i=0;i<3;i++)$('LPD'+i).oninput=()=>edited=true;
$('applyPD').onclick=()=>{
 const pd=validate(pdGroup,[0,1,2].map(i=>$('LPD'+i).value));
 if(pd)trackAction('LPD '+pd.join(' '));else notify('Revisa los rangos del PD. Usa hasta dos decimales.');
};
$('loss').onclick=()=>{if(demo)demo.visible=!demo.visible};
$('calLine').onclick=()=>ask('Calibrar D2 a D7','Con el robot sujeto y los motores detenidos, desliza los seis sensores sobre blanco y negro durante '+(modern()?10:3)+' segundos. Se reemplazarán los valores de calibración.',modern()?'Iniciar CALL':'Iniciar LCAL',()=>{
 if(trackEdit()&&send(modern()?'CALL':'LCAL')){
  const ms=modern()?10000:3000,epoch=++calEpoch;
  if(modern())track.cal=0;
  calUntil=performance.now()+ms+200;
  after(ms+350,()=>{if(epoch!==calEpoch)return;if(demo){demo.reason='LCAL OK · ejemplo';demo.lineCal=1}query()});
 }
});
for(const id of monitors)$(id).onclick=()=>{
 if(!trackEdit())return;
 const next=monitor===id?'':id;
 if(monitor&&!send(monitor+' 0'))return;
 monitor='';levels=[];put('monitorText','');
 if(next&&send(next+' 1')){monitor=next;monitorAt=performance.now()}
};
$('cells').innerHTML=Array.from({length:6},(_,i)=>'<div>D'+(2+i)+'<i></i><b id="lv'+i+'"></b><br><span id="bw'+i+'"></span></div>').join('');
function showTrack(f){
 const live=trackOK(),can=trackEdit(),now=performance.now();
 put('driveMode',modern()?'':f.LineaOn?'Seguimiento activo · '+(f.LineaVe?fmt(f.Linea_mm,1,' mm'):'Sin línea')+' · Soltar detiene el avance. El giro sigue activo.':live?'Modo manual':'');
 if(activePage!=='track')return;
 $('trackSync').disabled=!fresh();
 $('trackBody').hidden=!live;
 $('autoBox').hidden=!live||![0,1].includes(cfg.auto);
 put('trackStatus',live?(demo?'Simulación · 6 sensores':modern()?'Bluetooth · 49 campos':'Bluetooth · 37 campos'):fresh()&&f.LineaOn===undefined?'Protocolo de 33 campos':'Esperando telemetría y STATUS');
 put('trackNote',!live?'Se requieren 37 campos y el estado LINEA del ESP32. Si tu placa usa la versión anterior, puedes seguir usando Control, Ajustes PID y Datos.':waiting?'Esperando confirmación de '+waiting:f.Arm?'Pulsa STOP con el robot sujeto para modificar los ajustes.':'Los ajustes se guardan en la memoria temporal de la placa.');
 if(!live)return;
 put('trackMode',f.LineaOn?'Seguimiento':'Manual');
 put('position',f.LineaVe?fmt(f.Linea_mm,1,' mm'):'Sin línea');
 put('diffV','Giro '+fmt(f.LineaU,3,' V'));
 const dot=$('ruler').firstChild;dot.hidden=!f.LineaVe;dot.style.left=Math.max(0,Math.min(100,50+f.Linea_mm*2))+'%';
 $('loss').hidden=!demo;put('loss',f.LineaVe?'Simular pérdida de línea':'Restaurar línea');
 put('lineSwitch',f.LineaOn?'Volver a manual':'Seguir línea');
 $('lineSwitch').disabled=!can||(!f.LineaOn&&(!f.LineaVe||!f.VelOn||!f.VelOK));
 for(const id of [...monitors,'sign','applyPD','calLine','autoSwitch'])$(id).disabled=!can;
 for(const id of monitors)$(id).classList.toggle('monitorOn',monitor===id);
 put('autoSwitch',cfg.auto?'Desactivar AUTOTRIM':'Activar AUTOTRIM');
 put('autoRead','TRIM '+fmt(cfg.TRIM[0],2,'°')+(cfg.auto?' · Automático':' · Manual'));
 put('calNote',calUntil>now?'Desliza la tira sobre blanco y negro · '+Math.ceil((calUntil-now)/1000)+' s':(cfg.reason.startsWith('LCAL')?cfg.reason+' · ':'')+'Cada columna muestra la lectura normalizada y los valores de blanco y negro.');
 if(demo){
  monitorAt=now;
  levels=track.w.map((_,i)=>f.LineaVe?Math.exp(-(((i-2.5)*12-f.Linea_mm)**2)/105):0);
  if(monitor&&monitor!=='LMON')put('monitorText',monitor==='IMU'?'Ejemplo · ax 0,01 · ay 0,00 · az 1,00 g':'Ejemplo · ángulo '+fmt(f.Angulo,2,'°')+' · giro '+fmt(f.Giro,1,' °/s'));
 }
 if(!monitor)put('monitorText',f.Arm?'Sujeta el robot y pulsa STOP para habilitar los monitores.':'Elige un monitor y púlsalo de nuevo para cerrarlo antes de activar motores.');
 else if(now-monitorAt>1100)put('monitorText','Sin lecturas recientes. Cierra el monitor y vuelve a abrirlo.');
 else if(monitor==='LMON')put('monitorText','Sensores activos · 0 blanco / 1 negro. Pulsa Sensores para cerrar.');
 for(let i=0;i<6;i++){
  const v=(demo||monitor==='LMON')&&now-monitorAt<1100?levels[i]:undefined;
  put('lv'+i,fmt(v,2));$('lv'+i).parentNode.style.setProperty('--level',Math.min(100,Math.max(0,(v||0)*100))+'%');
  put('bw'+i,track.w[i]+'\n'+track.b[i]);
 }
}

// Balancin.ino final. Datos de modo confirmados por la placa.
let joy='',modePending=null,manualSign=null,braking=false,calEpoch=0;
const modern=()=>!!(last&&last.Modo!==undefined);
const motionReady=()=>!!(fresh()&&modern()&&cfg&&cfg.enc&&isOwner&&last.Arm&&last.Calibrado&&
 last.IMU_OK&&!last.IMU_REC&&!last.IMU_PAUSA&&!last.Fallo&&!last.Test&&last.VelOK&&last.VelOn&&last.RPMValidas&&
 !stopPending&&!braking&&modePending===null);
function lineReady(){return !!(track&&track.cal===1&&last&&last.LineaVe&&last.VelOn&&last.VelOK)}
function canSwitch(auto){
 return !!(fresh()&&modern()&&cfg&&track&&!pending&&!waiting&&!monitor&&!holdBtn&&!prepareStep&&!braking&&
  modePending===null&&(idle()||motionReady())&&(!auto||lineReady()));
}
function changeMode(auto){
 if(!canSwitch(auto)||auto===last.Modo)return;
 if(send(auto?'MODO LINEA':'MODO MANUAL')){
  modePending=auto;later();
  after(1000,()=>{if(modePending===auto){modePending=null;notify('Modo sin confirmar. Revisa la telemetría.');if(isOwner)brake()}});
 }
}
function brake(){
 if(!modern()||!fresh()||stopPending||!last.Arm)return;
 release(false);modePending=null;clearTimeout(neutralTimer);
 if(!send('FRENAR')){stopNow();return}
 braking=true;
 neutralTimer=setTimeout(()=>{
  if(!braking)return;
  braking=false;
  if(connected&&isOwner){stopNow();banner('Freno sin confirmar. Se solicitó STOP. Comprueba el robot.')}
 },550);
}
function canFollow(){
 return motionReady()&&last.Modo===1&&lineReady()&&!last.VelMarcha&&[0,8].includes(last.EstadoLinea)&&!pending&&!waiting;
}
$('follow').onclick=()=>{
 if(!canFollow())return;
 const speed=Number($('speed').value)/100;
 ask('Iniciar recorrido', 'Velocidad de crucero '+fmt(speed,2,' m/s')+'. Si pierde la línea puede retroceder y girar para buscarla durante hasta 4 s. Frenar cancela la marcha. STOP desarma los motores.', 'Iniciar',()=>{
  if(!canFollow())return notify('Comprueba modo, calibración y línea.');
  if(send('SEGUIR '+speed)){
   modePending=2;
   after(950,()=>{if(modePending===2){brake();notify('Marcha sin confirmar. Se solicitó freno.')}});
  }
 },demo?'Ensayo con datos simulados.':'La pista y el espacio de recuperación están despejados.');
};
$('manualMode').onclick=()=>changeMode(0);
$('autoMode').onclick=()=>changeMode(1);
$('brake').onclick=brake;
$('flip').onclick=()=>trackAction('MSIGN '+(-manualSign));
$('turn').oninput=()=>put('turnVal',fmt(+$('turn').value/100,2,' V'));
function signReport(sign){
 manualSign=sign;
 if(waiting==='MSIGN '+sign){waiting=null;notify('Sentido de giro confirmado.')}
}
function manualPress(b,v,t){
 if(!modern()||!canDrive()||holdBtn||!$('veil').hidden)return;
 joy='JOY '+(v*Number($('speed').value)/100)+' '+(t*Number($('turn').value)/100);
 if(!send(joy))return;
 holdBtn=b;b.classList.add('held');
 if(bridge&&connected)bridge.pulse(true);
 const began=performance.now();
 driverTimeout=setInterval(()=>{
  if(!holdBtn)return;
  if(!canDrive()||document.hidden||(performance.now()-began>420&&(!last.Mando||Math.abs(last.GiroCmd-t*Number($('turn').value)/100)>.001||Math.abs(last.VelCmd-v*Number($('speed').value)/100)>.001))){
   release();return;
  }
  if(demo)demo.command(joy);
  else if(!bridge.send(joy))release();
 },145);
}
for(let i=0;i<9;i++){
 const b=document.createElement('button'),v=1-Math.floor(i/3),t=i%3-1;
 $('pad').appendChild(b);
 if(i===4){b.id='centerBrake';b.textContent='Frenar';b.onclick=brake;continue}
 b.innerHTML='<svg aria-hidden="true" style="width:24px;height:24px;transform:rotate('+[ -45,0,45,-90,0,90,-135,180,135 ][i]+'deg)"><use href="#up"/></svg>';b.id='dir'+i;
 b.setAttribute('aria-label',[(v>0?'Avanzar':v<0?'Retroceder':'Girar'),t<0?'izquierda':t>0?'derecha':''].join(' ').trim());
 b.onpointerdown=e=>{if(e.button||!e.isPrimary)return;b.setPointerCapture(e.pointerId);manualPress(b,v,t)};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=b.onblur=()=>{if(holdBtn===b)release()};
 b.oncontextmenu=e=>e.preventDefault();
 b.onkeydown=e=>{if([' ','Enter'].includes(e.key)){e.preventDefault();if(!e.repeat)manualPress(b,v,t)}};
 b.onkeyup=e=>{if([' ','Enter'].includes(e.key))release()};
}
function updateModern(f){
 const live=!!fresh(), legacy=live&&!modern(), auto=live&&!legacy&&!!f.Modo;
 // La vista inicial muestra el mando completo sin simular una conexión.
 $('modeStrip').hidden=$('turnRow').hidden=$('pad').hidden=$('manualSettings').hidden=legacy;
 $('oldPad').hidden=!legacy;
 $('manualPanel').hidden=auto;
 $('autoPanel').hidden=!auto;
 $('brake').hidden=legacy;
 $('brake').disabled=!live||!f.Arm||stopPending;
 $('lineSwitch').hidden=!legacy;
 put('calLine',legacy?'Calibrar 3 s':'Calibrar 10 s');
 put('trackGuide',legacy?'Con los motores detenidos, selecciona el seguimiento. Mantén Avanzar para moverte.':
  track&&track.cal?'Calibración confirmada. Selecciona el modo en Control.':'Con los motores desarmados, calibra la tira durante 10 s antes de usar Autónomo.');
 if(!live||legacy){
  for(const id of ['manualMode','autoMode']){
   $(id).disabled=true;$(id).setAttribute('aria-pressed','false');
  }
  for(const b of $('pad').children)b.disabled=true;
  $('turn').disabled=$('follow').disabled=$('flip').disabled=true;
  put('msign','Sin lectura');
  put('modeState',connected?'Esperando telemetría':'Modo sin seleccionar');
  put('lineError','Ángulo — · Línea —');
  if(!live){
   $('speed').disabled=true;
   put('moveHint','Conecta BALANCIN o inicia la simulación para usar los mandos.');
  }
  return;
 }
 $('flip').disabled=!trackEdit()||!manualSign;
 put('msign',manualSign?'MSIGN '+manualSign+' · Solo con motores desarmados':'Esperando STATUS');
 for(const [i,id] of ['manualMode','autoMode'].entries()){
  $(id).setAttribute('aria-pressed',String(i===f.Modo));$(id).disabled=i!==f.Modo&&!canSwitch(i);
 }
 const state=states[f.EstadoLinea]+(f.Busqueda_s>0?' · '+fmt(f.Busqueda_s,1,' s'):'');
 put('modeState',braking?'Frenando…':modePending!==null?'Esperando confirmación…':auto?state:f.Mando?'Giro '+fmt(f.GiroManual,2,' V'):'Manual');
 put('lineError',fmt(f.Angulo,1,'°')+' · '+(f.LineaVe?'Línea '+fmt(f.Linea_mm,1,' mm'):'Sin línea'));
 put('trackMode',auto?state:'Manual');

 if(f.IMU_REC||f.IMU_PAUSA)put('state',f.IMU_REC?'Recuperando IMU':'Pausa IMU');
 if(f.IMU_PAUSA)put('prompt','Pausa temporal de la IMU. Espera una lectura válida.');
 if(f.Calibrando)put('prompt','IMU · '+f.CAL_N+'/400 muestras válidas · '+f.CAL_DESC+' descartadas');
 $('turn').disabled=!!holdBtn;$('speed').disabled=!!holdBtn||!!f.VelMarcha;
 for(const b of $('pad').children)b.disabled=b.id==='centerBrake'?!f.Arm:!canDrive();
 $('follow').disabled=!canFollow();
 put('follow',f.VelMarcha?'Crucero · '+fmt(f.VelMarcha,2,' m/s'):'Iniciar recorrido');
 put('moveHint',auto?'Frenar cancela el recorrido y mantiene el equilibrio. STOP desarma.':'Mantén una flecha para conducir. Las diagonales combinan avance o retroceso con giro. Suelta para frenar.');
 put('driveMode',!track?.cal?'Para usar Autónomo, calibra la línea en Pista.':!f.LineaVe?'Para iniciar el recorrido, sitúa los sensores sobre la línea.':'');
}

makeSettings();dial();resetLink();switchPage('control');
setInterval(()=>{
 if(demo)handleFrame(frameOf(demo.sample()));
},40);
setInterval(()=>{
 const now=performance.now();
 if(connected)bridge.pulse(!!holdBtn);
 if(pending && now-pending.time>2000){
   tip(pending.key,'Sin confirmar','warn');pending=null;notify('STATUS no confirmó los nuevos valores.');
 }
 if(pendingArm&&now-pendingArm>1600){stopNow();notify('ARM no confirmado. Se solicitó STOP.')}
 if(prepareStep&&now-prepareTime>4500){prepareStep=0;notify('No se confirmó la preparación. Revisa Datos.')}
 if(prepareStep&&Math.floor(now/100)%7===0)query();
 if(connected&&last&&!fresh()&&(isOwner||holdBtn)&&!stopPending)stopNow();
 render();
},100);
