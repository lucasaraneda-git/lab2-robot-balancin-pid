'use strict';
// Contrato de report(), reportStatus() y parseCommand() en Balancin.ino
const fields = ('Angulo Referencia P I D Voltaje Giro PWM_L PWM_R Cuenta_L Cuenta_R CPS_L CPS_R '+
 'RPM_L RPM_R RPMValidas Arm Fallo t_ms AnguloBruto Offset IMU_OK Calibrado Calibrando Vel_L Vel_R Vel VelRef VelCmd InclinacionVel VelOn VelOK Test').split(' ');
const finalFields='EstadoLinea VelMarcha Busqueda_s IMU_REC IMU_PAUSA IMU_ERR CAL_N CAL_DESC Modo Mando GiroCmd GiroManual'.split(' ');
const states=['Detenido','Siguiendo','Frenando','Retrocediendo','Buscando · primer lado','Buscando · lado opuesto','Buscando · retorno','Centrando','Línea no encontrada'];
const extra=['Linea_mm','LineaVe','LineaU','LineaOn'];
const pdGroup=['LPD','PD de línea',['Kp','Kd','Máx.'],[0,0,0],[100,20,2],[2,2,2]];
const binaryFlags='RPMValidas Arm Fallo IMU_OK Calibrado Calibrando VelOn VelOK Test'.split(' ');
const groups = [
 // comando, título, etiquetas, mínimo, máximo, decimales de STATUS
 ['PID','PID angular',['Kp','Ki','Kd'],[0,0,0],[60,750,1],[2,2,3]],
 ['VPI','PI de velocidad',['Kp','Ki'],[0,0],[20,20],[2,2]],
 ['MAXANG','Límite del PI',['Inclinación máxima (°)'],[0.1],[3],[2]],
 ['TRIM','Ajuste de equilibrio',['Desfase (°)'],[-5],[5],[2]],
 ['CPR','Cuentas por vuelta',['Izquierda','Derecha'],[1,1],[100000,100000],[0,0]],
 ['ESIGN','Signos de los encoders',['Izquierdo','Derecho'],[-1,-1],[1,1],[0,0]],
 ['GAIN','Ganancia por motor',['Izquierdo','Derecho'],[0.5,0.5],[1,1],[2,2]],
 ['DEAD','PWM mínimo',['Izquierdo','Derecho'],[0,0],[120,120],[0,0]],
 ['RAMP','Rampa de PWM',['Paso cada 5 ms'],[1],[255],[0]]
];
const starts = {PID:[24,500,0.25],VPI:[16,3.2],MAXANG:[1.2],TRIM:[0],
 CPR:[1440,1440],ESIGN:[-1,1],GAIN:[1,1],DEAD:[18,27],RAMP:[255]};
function numberInput(s){
 const x=String(s).trim().replace(',','.');
 return /^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$/.test(x)?Number(x):NaN;
}
function validate(g,items){
 const values=items.map(numberInput);
 if(values.length!==g[2].length)return null;
 for(let i=0;i<values.length;i++){
  let x=values[i];
  if(!Number.isFinite(x)||x<g[3][i]||x>g[4][i]|| (g[0]==='ESIGN'&&Math.abs(x)!==1)||
     Number(x.toFixed(g[5][i]))!==x)return null;
 }
 return values;
}
function frameOf(line){
 if(!line.startsWith('Angulo:') || line.length>1024)return null;
 let v=Object.create(null);
 for(let part of line.trim().split(/\s+/)){
  let pair=part.split(':');
  if(pair.length!==2 || !/^-?\d{1,12}(?:\.\d{1,8})?$/.test(pair[1]) || pair[0] in v)return null;
  v[pair[0]]=Number(pair[1]);
 }
 if(!fields.every(k=>Number.isFinite(v[k])) || !binaryFlags.every(k=>v[k]===0||v[k]===1) ||
    !Number.isInteger(v.t_ms)||v.t_ms>4294967||v.t_ms<0||Math.abs(v.Voltaje)>6.001 ||
    Math.abs(v.PWM_L)>255 || Math.abs(v.PWM_R)>255)return null;
 if(extra.some(k=>k in v)&&(!extra.every(k=>k in v)||![0,1].includes(v.LineaVe)||![0,1].includes(v.LineaOn)))return null;
 if(finalFields.some(k=>k in v)&&(!finalFields.every(k=>k in v)||v.Modo!==v.LineaOn||
  ![v.Mando,v.IMU_REC,v.IMU_PAUSA].every(x=>x===0||x===1)||!states[v.EstadoLinea]||
  Math.abs(v.GiroCmd)>.501||Math.abs(v.VelMarcha)>.201||v.Busqueda_s<0))return null;
 return v;
}
function statusOf(line){
 if(!line.startsWith('Kp='))return null;
 const val=Object.create(null);
 for(const w of line.split(" | ").slice(0,-1).join(" ").split(/\s+/)){
   const z=w.split('=');
   if(z.length===2)val[z[0]]=z[1].split(',').map(numberInput);
 }
 if(!['Kp','Ki','Kd','CPR_L','CPR_R','EncOK','VEL'].every(k=>val[k]&&Number.isFinite(val[k][0])))return null;
 const cfg={PID:[val.Kp[0],val.Ki[0],val.Kd[0]],CPR:[val.CPR_L[0],val.CPR_R[0]]};
 for(let [key] of groups)if(!(key in cfg))cfg[key]=val[key];
 if(groups.some(g=>!cfg[g[0]] || cfg[g[0]].length!==g[2].length || !cfg[g[0]].every(Number.isFinite)))return null;
 cfg.enc=val.EncOK[0]===1;cfg.vel=val.VEL[0]===1;
 cfg.auto=val.AUTOTRIM?val.AUTOTRIM[0]:null;
 cfg.reason=line.split('|').pop().trim();
 return cfg;
}
function rms(data){
 let sum=0,peak=0,n=0;
 for(const d of data)if(d.Arm){sum+=(d.Angulo-d.Referencia)**2;peak=Math.max(peak,Math.abs(d.Angulo));n++}
 return n?{rms:Math.sqrt(sum/n),peak}:null;
}
// Solo para ensayar la interfaz. No constituye un modelo dinámico calibrado.
class Practice {
 constructor(){
   this.config=JSON.parse(JSON.stringify(starts)); this.config.CPR=[0,0];
   this.pd=[35,6,.5];this.msign=1;this.lineCal=1;this.sign=1;this.auto=0;this.visible=true;
   this.enc=false;this.reason='SIN CALIBRAR';this.step=0;this.moving=false;
   this.f=Object.fromEntries(fields.concat(finalFields).map(k=>[k,0]));this.f.LineaOn=0;this.f.IMU_OK=1;this.f.Angulo=0.13;
 }
 command(cmd){
   const [op,...args]=cmd.split(' '), a=args.map(Number), f=this.f;
   if(['STOP','FRENAR','MODO','VOFF','SEGUIR'].includes(op)){
    f.Mando=f.GiroManual=f.GiroCmd=f.VelMarcha=f.VelCmd=f.Busqueda_s=f.EstadoLinea=0;
   }
   if(op==='MODO')f.LineaOn=Number(args[0]==='LINEA');
   else if(op==='SEGUIR'){f.LineaOn=1;f.EstadoLinea=1;f.VelMarcha=a[0]}
   else if(op==='MSIGN')this.msign=a[0];
   else if(op==='JOY'){f.Mando=1;f.VelCmd=a[0];f.GiroCmd=a[1];f.GiroManual=a[1]*this.msign;this.until=this.step+13}
   else if(op==='LPD')this.pd=a;
   else if(op==='LSIGN')this.sign=a[0];
   else if(op==='AUTOTRIM')this.auto=a[0];
   else if(op==='LINEA')f.LineaOn=a[0];
   else if(op==='STOP'){
    f.Arm=f.Calibrando=f.VelCmd=f.VelRef=0;this.reason='PARO MANUAL';
   }else if(op==='CAL'||op==='CALI'){
    this.ready=this.step+50;f.Calibrado=0;f.Calibrando=1;this.reason='CAL en curso';
   }else if(op==='ARM'&&f.Calibrado){f.Arm=1;this.reason='EQUILIBRIO'}
   else if(op==='VEL'&&this.enc&&f.VelOK){
    f.VelOn=1;f.VelCmd=a[0];this.reason='VEL OK';
   }else if(op==='VOFF'){f.LineaOn=f.VelOn=0;f.VelCmd=f.VelRef=0;this.reason='VEL OFF'}
   else if(groups.some(g=>g[0]===op)){
    this.config[op]=a;this.reason='CONFIG OK';
    if(op==='ESIGN')this.enc=true;
    if(op==='CPR'||op==='ESIGN')f.VelOn=0;
   }
 }
 trackStatus(){
   return 'LINEA='+this.f.LineaOn+' CAL_LINEA='+this.lineCal+' ESTADO=DEMO Vsol='+this.f.VelMarcha+' Busqueda_s=0 | LPD='+this.pd+' LSIGN='+this.sign+' | blanco=400,420,430,400,415,420 negro=3200,3300,3100,3200,3200,3300';
 }
 status(){
   const c=this.config,f=this.f;
   return 'Kp='+c.PID[0]+' Ki='+c.PID[1]+' Kd='+c.PID[2]+' TRIM='+c.TRIM[0]+
    ' | Angulo='+f.Angulo+' Vorden='+f.Voltaje+' | CPR_L='+c.CPR[0]+' CPR_R='+c.CPR[1]+
    ' | IMU=1 CAL='+f.Calibrado+' | ESIGN='+c.ESIGN+' EncOK='+Number(this.enc)+' VEL='+f.VelOn+
    ' VPI='+c.VPI+' MAXANG='+c.MAXANG+' DEAD='+c.DEAD+' GAIN='+c.GAIN+' RAMP='+c.RAMP+' AUTOTRIM='+this.auto+
    ' | '+(f.Arm?'ARMADO':'PARADO')+' | '+this.reason;
 }
 sample(){
   let f=this.f,c=this.config;
   this.step++; f.t_ms=(this.step*40)%4294967;
   if(f.Calibrando && this.step>=this.ready){
     f.Calibrando=0;f.Calibrado=1;c.TRIM=[0];this.reason='CAL OK';
   }
   const t=this.step*.04;
   f.VelOK=f.RPMValidas=Number(c.CPR.every(n=>n>0));
   f.Modo=f.LineaOn;
   f.CAL_N=f.Calibrando?(50-this.ready+this.step)*8:f.Calibrado?400:0;
   if(f.Mando&&this.step>this.until)this.command('FRENAR');
   if(f.VelMarcha){
    if(!this.visible){
     const n=f.Busqueda_s+=.04;
     f.EstadoLinea=n<.4?2:n<.7?3:n<1.6?4:n<3?5:n<4?6:8;
     f.VelCmd=f.EstadoLinea===3?-.02:0;
     if(f.EstadoLinea===8)f.VelMarcha=0;
    }else if(f.Busqueda_s){f.Busqueda_s=0;f.EstadoLinea=7;this.center=this.step+5}
    else if(!this.center||this.step>=this.center){f.EstadoLinea=1;f.VelCmd=f.VelMarcha}
   }
   f.VelRef+=Math.min(.01,Math.max(-.01,f.VelCmd-f.VelRef));
   f.Vel=f.Arm?f.Vel+.18*(f.VelRef-f.Vel):0;
   f.InclinacionVel=f.Arm&&f.VelOn?Math.max(-c.MAXANG[0],Math.min(c.MAXANG[0],(f.VelRef-f.Vel)*c.VPI[0])):0;
   f.Referencia=c.TRIM[0]+f.InclinacionVel;
   const prev=f.Angulo;
   f.Angulo=(f.Arm?f.Referencia+.76*Math.sin(t*8)+.32*Math.sin(21*t):.28*Math.sin(t*3)+.1*Math.sin(12*t));
   f.AnguloBruto=f.Angulo+.14;f.Offset=f.Calibrado?.14:0;f.Giro=(f.Angulo-prev)/.04;
   f.P=f.Arm?c.PID[0]*(f.Angulo-f.Referencia)*Math.PI/180:0;
   f.I=f.Arm?.22*Math.cos(t*8)*c.PID[1]/450:0;f.D=f.Arm?c.PID[2]*f.Giro*Math.PI/180:0;
   f.Voltaje=Math.min(6,Math.max(-6,f.P+f.I+f.D));
   for(const [i,w] of ['L','R'].entries()){
    const v=f.Vel*(i?.98:1.02)+(i?-1:1)*f.GiroManual*.08;
    f['Vel_'+w]=v;f['RPM_'+w]=v*60/(Math.PI*.032);
    f['CPS_'+w]=f['RPM_'+w]*c.CPR[i]/60;
    f['Cuenta_'+w]+=Math.round(f['CPS_'+w]*.04);
    f['PWM_'+w]=Math.round(-f.Voltaje*255*c.GAIN[i]/6);
   }
   f.LineaVe=Number(this.visible);
   f.Linea_mm=this.visible?12*Math.sin(t*1.2):0;
   f.LineaU=f.Arm&&f.VelMarcha&&this.visible?this.sign*Math.max(-this.pd[2],Math.min(this.pd[2],this.pd[0]*f.Linea_mm/1000+this.pd[1]*.0144*Math.cos(t*1.2))):0;
   return fields.concat(extra,finalFields).map(k=>k+':'+Number(f[k].toFixed(4))).join('\t');
 }
}
