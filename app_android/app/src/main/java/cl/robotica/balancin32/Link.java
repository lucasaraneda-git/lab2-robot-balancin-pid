package cl.robotica.balancin32;

import android.annotation.SuppressLint;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothSocket;
import android.os.SystemClock;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.UUID;
import java.util.concurrent.LinkedBlockingDeque;
import java.util.concurrent.atomic.AtomicBoolean;

/** Una conexión SPP. La lectura y la escritura nunca bloquean la interfaz. */
final class Link {
    interface Listener { void event(Link link,String type,String message); }
    private static final UUID SPP = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB");
    private final Listener listener;
    private final BluetoothDevice device;
    private final LinkedBlockingDeque<String> queue = new LinkedBlockingDeque<>(12);
    private final AtomicBoolean ended = new AtomicBoolean(false);
    private volatile boolean connected, closing, requestedArm, moving;
    private volatile long started, lastSample, lastUi, lastHold, stopSince, closeAt, writing;
    private volatile String closeReason;
    private volatile Protocol.Frame frame;
    private volatile BluetoothSocket socket;
    private volatile Thread writer;
    private static long now(){return SystemClock.elapsedRealtime();}
    Link(BluetoothDevice peer,Listener listener){device=peer;this.listener=listener;}
    void start(){
        started=lastUi=now();
        new Thread(this::readLoop,"Balancin-RX").start();
        new Thread(this::guard,"Balancin-Guard").start();
    }
    void pulse(){lastUi=now();}
    void hold(){if(moving) lastHold=now();}
    boolean active(){
        Protocol.Frame f=frame;
        return requestedArm || moving || (f!=null && (f.yes("Arm") || f.yes("Test") || f.yes("Calibrando")));
    }
    private void event(String type,String message){listener.event(this,type,message);}
    private boolean fresh(){return frame!=null && now()-lastSample<450;}
    synchronized boolean send(String command){
        if(!connected || closing || ended.get() || !Protocol.allows(command))return false;
        if(command.equals("STOP")) {stop();return true;}
        if(command.equals("FRENAR")){
            if(frame==null || !frame.modern() || stopSince!=0)return false;
            neutral();return true;
        }
        if(command.equals("STATUS") || command.equals("ENC")) return queue.offer(command);
        if(command.equals("VEL 0") && moving){neutral();return true;}
        Protocol.Frame f=frame;
        if(!fresh() || f==null || f.yes("Fallo") || f.yes("Test") || stopSince!=0) return false;
        if(command.matches("(LINEA|LPD|LSIGN|LMON|IMU|BUSCAR) .*|LCAL") && !f.extended())return false;
        if(command.equals("LINEA 1") && (!f.yes("LineaVe") || !f.yes("VelOn") || !f.yes("VelOK")))return false;
        if(command.startsWith("JOY ")){
            if(!requestedArm || !f.driveReady() || f.tracking())return false;
            queue.removeIf(x->x.startsWith("JOY "));
            lastHold=now();moving=true;
        } else if(command.startsWith("MODO ")){
            if(!f.modern() || moving || f.yes("Calibrando") || (f.yes("Arm") && !requestedArm))return false;
        } else if(command.startsWith("SEGUIR ")){
            if(!requestedArm || moving || !f.driveReady() || !f.tracking() || !f.yes("LineaVe") || f.n.get("VelMarcha")!=0)return false;
        } else if(command.equals("ARM")){
            if(!f.canArm() || requestedArm)return false;
            requestedArm=true;
        } else if(command.startsWith("VEL ")){
            if(!f.yes("VelOK") || !f.yes("RPMValidas") || f.yes("Calibrando"))return false;
            if(!command.equals("VEL 0")){
                if(!requestedArm || !f.yes("Arm") || !f.yes("VelOn") || !f.yes("IMU_OK") || moving)return false;
                if(f.tracking() && (!f.yes("LineaVe") || command.startsWith("VEL -")))return false;
                lastHold=now();moving=true;
            }
        } else if(command.startsWith("PID ") || command.startsWith("VPI ") ||
                  command.startsWith("TRIM ") || command.startsWith("MAXANG ")){
            if(f.yes("Calibrando") || moving || (f.yes("Arm") && !requestedArm))return false;
        } else if(!f.still() || requestedArm)return false;
        if(queue.offer(command))return true;
        stop(); return false;
    }
    private synchronized void neutral(){
        moving=false;
        queue.removeIf(s -> s.startsWith("VEL ") || s.startsWith("JOY ") || s.startsWith("SEGUIR ") || s.startsWith("MODO "));
        if(!queue.offerFirst(frame!=null && frame.modern()?"FRENAR":"VEL 0"))stop();
    }
    private synchronized void stop(){
        moving=false;requestedArm=false;
        if(stopSince==0)stopSince=now();
        queue.clear();queue.offerFirst("STOP");
    }
    synchronized void close(String reason){
        if(ended.get() || closing)return;
        closing=true; closeReason=reason;closeAt=now();
        if(connected) stop(); else finish(reason);
    }
    private void finish(String message){
        if(!ended.compareAndSet(false,true))return;
        connected=false;
        Thread w=writer; if(w!=null)w.interrupt();
        BluetoothSocket s=socket;
        if(s!=null)try{s.close();}catch(IOException ignored){}
        event("offline",message);
    }
    // Segundo resguardo si desaparece la pantalla, se atasca el enlace o se pierde el gesto.
    private void guard(){
        while(!ended.get()){
            long n=now();
            if(closing && n-closeAt>380){finish(closeReason+" · Comprueba la parada.");return;}
            if(!connected && n-started>12000){finish("Tiempo de conexión agotado. Revisa el emparejamiento.");return;}
            if(writing!=0 && n-writing>450){finish("Escritura bloqueada. Comprueba el robot.");return;}
            if(connected && !closing){
                if((frame==null && n-started>4500) || (frame!=null && n-lastSample>650) || n-lastUi>950){
                    close("Sin telemetría o interfaz activa. Enlace cerrado.");
                }else if(stopSince!=0 && n-stopSince>800){
                    close("Sin confirmación de STOP.");
                }else if(moving && n-lastHold>260){
                    neutral();
                    event("notice","Mando liberado por tiempo de espera.");
                }
            }
            SystemClock.sleep(40);
        }
    }
    @SuppressLint("MissingPermission")
    private void readLoop(){
        try{
            BluetoothSocket s=device.createRfcommSocketToServiceRecord(SPP);
            socket=s;
            if(ended.get()){s.close();return;}
            s.connect();
            InputStream in=s.getInputStream();
            OutputStream out=s.getOutputStream();
            synchronized(this){
                if(ended.get() || closing){s.close();return;}
                started=lastUi=now();
                connected=true;
                queue.offer("TELEM 1");queue.offer("STATUS");
                event("linked",Protocol.NAME);
                writer=new Thread(()->writeLoop(out),"Balancin-TX");writer.start();
            }
            byte[] buf=new byte[1024];StringBuilder sb=new StringBuilder();
            boolean discard=false;
            int count;
            while(!ended.get() && (count=in.read(buf))>=0){
                for(int j=0;j<count;j++){
                    int c=buf[j]&255;
                    if(c==13 || c==10){
                        if(!discard && sb.length()>0)accept(sb.toString());
                        discard=false;sb.setLength(0);
                    }else if(sb.length()>=1024)discard=true;
                    else if(!discard && (c==9 || (c>=32 && c<127)))sb.append((char)c);
                }
            }
            finish("Bluetooth desconectado. Verifica la parada física.");
        }catch(IOException|SecurityException ex){
            finish(connected?"Se perdió el enlace. Verifica la parada física.":"No se pudo conectar. Revisa Bluetooth y BALANCIN.");
        }
    }
    private synchronized void accept(String line){
        if(ended.get())return;
        if(line.startsWith("Angulo:")){
            Protocol.Frame f=Protocol.parse(line);
            if(f==null)return;
            Protocol.Frame prev=frame;
            if(prev!=null && f.n.get("t_ms").equals(prev.n.get("t_ms")))return;
            frame=f;lastSample=now();
            if(moving && ((f.modern() && !f.driveReady()) || (f.tracking() && !f.yes("LineaVe")) ||
                (prev!=null && prev.tracking()!=f.tracking())))neutral();
            if(prev!=null && prev.yes("Arm") && !f.yes("Arm")){moving=false;requestedArm=false;}
            if(stopSince!=0 && f.still() && lastSample-stopSince>=80)stopSince=0;
            if(f.yes("Fallo") || (!f.yes("IMU_OK") && !(f.modern() && f.yes("IMU_PAUSA")))){
                if(requestedArm || moving)stop();
            }
        }else if(line.startsWith("ARM rechazado") || line.startsWith("ERROR:") || line.startsWith("FALLO:")){
            if(frame==null || !frame.yes("Arm"))requestedArm=false;
        }
        event("line",line);
    }
    private void writeLoop(OutputStream out){
        try{
            while(!ended.get()){
                String command=queue.takeFirst();
                if(!command.equals("STOP") && (closing || stopSince!=0))continue;
                if(command.equals("ARM") && (!requestedArm || !fresh() || !frame.canArm())){stop();continue;}
                if(command.startsWith("VEL ") && !command.equals("VEL 0") &&
                   (!moving || !fresh() || !frame.yes("Arm")))continue;
                if(command.startsWith("JOY ") && (!moving || !requestedArm || !fresh() || !frame.driveReady() || frame.tracking()))continue;
                if(command.startsWith("SEGUIR ") && (!requestedArm || !fresh() || !frame.driveReady() || !frame.tracking() || !frame.yes("LineaVe")))continue;
                writing=now();
                // El firmware pausa la telemetría al iniciar un monitor.
                if(closing && command.equals("STOP") && frame!=null && frame.extended()){
                    out.write("STOP\nLMON 0\nIMU 0\nBUSCAR 0\n".getBytes(StandardCharsets.US_ASCII));
                    out.flush();writing=0;SystemClock.sleep(120);finish(closeReason);return;
                }
                if(command.matches("(LMON|IMU|BUSCAR) 1"))command+="\nTELEM 1";
                out.write((command+"\n").getBytes(StandardCharsets.US_ASCII));
                out.flush();writing=0;
                if(closing && command.equals("STOP")){
                    SystemClock.sleep(120);finish(closeReason);return;
                }
            }
        }catch(InterruptedException ignored){Thread.currentThread().interrupt();}
        catch(IOException e){finish("Error de escritura. Verifica la parada física.");}
    }
}
