package cl.robotica.balancin32;

import java.util.HashMap;
import java.util.Map;
import java.util.regex.Pattern;

/** Contratos de Balancin_32mm_Final.ino y main.cpp. Independiente de Android para probarlo en un PC. */
final class Protocol {
    static final String NAME = "BALANCIN";
    private static final Pattern DECIMAL = Pattern.compile("-?[0-9]{1,7}(?:[.][0-9]{1,6})?");
    private static final Pattern NUMBER = Pattern.compile("-?[0-9]{1,12}(?:[.][0-9]{1,8})?");
    static boolean allows(String command) {
        if (command == null || command.length() > 64 || !command.equals(command.trim())) return false;
        switch (command) {
            case "FRENAR": case "MODO LINEA": case "MODO MANUAL":
            case "MSIGN 1": case "MSIGN -1": case "CALL": case "CALI":
            case "STOP": case "CAL": case "ARM": case "ENC": case "EZERO":
            case "LINEA 0": case "LINEA 1": case "LSIGN -1": case "LSIGN 1":
            case "AUTOTRIM 0": case "AUTOTRIM 1": case "LCAL":
            case "IMU 0": case "IMU 1": case "BUSCAR 0": case "BUSCAR 1":
            case "LMON 0": case "LMON 1":
            case "STATUS": case "TELEM 1": case "VOFF": return true;
        }
        String[] p = command.split(" ", -1);
        if (p.length < 2 || p.length > 4) return false;
        double[] a = new double[3];
        for (int i=1; i<p.length; i++) {
            if (!DECIMAL.matcher(p[i]).matches()) return false;
            a[i-1] = Double.parseDouble(p[i]);
        }
        double x=a[0], y=a[1], z=a[2];
        switch (p[0]) {
            case "LPD": return p.length==4 && x>=0 && x<=100 && y>=0 && y<=20 && z>=0 && z<=2;
            case "JOY": return p.length==3 && Math.abs(x)<=0.20 && Math.abs(y)<=0.50;
            case "SEGUIR": return p.length==2 && x>=0.01 && x<=0.20;
            case "PID": return p.length==4 && x>=0 && x<=60 && y>=0 && y<=750 && z>=0 && z<=1;
            case "TRIM": return p.length==2 && Math.abs(x)<=5;
            case "VPI": return p.length==3 && x>=0 && y>=0 && x<=20 && y<=20;
            case "MAXANG": return p.length==2 && x>=0.1 && x<=3;
            case "VEL": return p.length==2 && Math.abs(x)<=0.2;
            case "GAIN": return p.length==3 && x>=0.5 && y>=0.5 && x<=1 && y<=1;
            case "DEAD": return p.length==3 && whole(x,0,120) && whole(y,0,120);
            case "RAMP": return p.length==2 && whole(x,1,255);
            case "CPR": return p.length==3 && whole(x,1,100000) && whole(y,1,100000);
            case "ESIGN": return p.length==3 && Math.abs(x)==1 && Math.abs(y)==1;
            default: return false;
        }
    }
    static boolean whole(double x,int lo,int hi) {return x>=lo && x<=hi && x==Math.rint(x);}
    static final String[] FIELDS = ("Angulo Referencia P I D Voltaje Giro PWM_L PWM_R Cuenta_L Cuenta_R " +
        "CPS_L CPS_R RPM_L RPM_R RPMValidas Arm Fallo t_ms AnguloBruto Offset IMU_OK Calibrado " +
        "Calibrando Vel_L Vel_R Vel VelRef VelCmd InclinacionVel VelOn VelOK Test").split(" ");
    static final String[] FLAGS = "RPMValidas Arm Fallo IMU_OK Calibrado Calibrando VelOn VelOK Test".split(" ");
    static final String[] FINAL_FIELDS="EstadoLinea VelMarcha Busqueda_s IMU_REC IMU_PAUSA IMU_ERR CAL_N CAL_DESC Modo Mando GiroCmd GiroManual".split(" ");
    static final class Frame {
        final Map<String,Double> n;
        Frame(Map<String,Double> values) {n=values;}
        boolean yes(String name){return n.get(name)==1;}
        boolean modern(){return n.containsKey("Modo");}
        boolean imuReady(){return yes("IMU_OK") && (!modern() || (!yes("IMU_REC") && !yes("IMU_PAUSA")));}
        boolean driveReady(){return modern() && imuReady() && yes("Arm") && yes("Calibrado") && yes("VelOn") && yes("VelOK") && yes("RPMValidas") && !yes("Test") && !yes("Fallo") && !yes("Calibrando");}
        boolean extended(){return n.containsKey("LineaOn");}
        boolean tracking(){return extended() && yes("LineaOn");}
        boolean still() {return !yes("Arm") && !yes("Test") && !yes("Calibrando");}
        boolean canArm() {
            return still() && (!tracking() || (yes("LineaVe") && yes("VelOn"))) && yes("Calibrado") && imuReady() && !yes("Fallo")
                && Math.abs(n.get("Angulo")-n.get("Referencia"))<6 && Math.abs(n.get("Giro"))<17.18
                && (!yes("VelOn") || (yes("VelOK") && yes("RPMValidas")));
        }
    }
    static Frame parse(String line) {
        if (line==null || line.length()>1024 || !line.startsWith("Angulo:")) return null;
        Map<String,Double> parsed = new HashMap<>();
        for (String part:line.split("\\s+")) {
            int i=part.indexOf(':');
            if (i<=0) return null;
            String x=part.substring(i+1);
            if (!NUMBER.matcher(x).matches() || parsed.put(part.substring(0,i),Double.valueOf(x))!=null) return null;
        }
        for(String key:FIELDS) if(!parsed.containsKey(key))return null;
        for(String key:FLAGS) if(!whole(parsed.get(key),0,1))return null;
        if (!whole(parsed.get("t_ms"),0,4294967) || Math.abs(parsed.get("Voltaje"))>6.001
            || Math.abs(parsed.get("PWM_L"))>255 || Math.abs(parsed.get("PWM_R"))>255) return null;
        int count=0;
        for(String key: new String[]{"Linea_mm","LineaVe","LineaU","LineaOn"})if(parsed.containsKey(key))count++;
        if(count!=0 && (count!=4 || !whole(parsed.get("LineaVe"),0,1) || !whole(parsed.get("LineaOn"),0,1)))return null;
        int added=0;
        for(String key:FINAL_FIELDS)if(parsed.containsKey(key))added++;
        if(added>0){
            if(count!=4 || added!=FINAL_FIELDS.length)return null;
            for(String key:new String[]{"Modo","Mando","IMU_REC","IMU_PAUSA"})if(!whole(parsed.get(key),0,1))return null;
            if(!whole(parsed.get("EstadoLinea"),0,8) || !parsed.get("Modo").equals(parsed.get("LineaOn"))
               || Math.abs(parsed.get("GiroCmd"))>0.501 || Math.abs(parsed.get("VelMarcha"))>0.201
               || parsed.get("Busqueda_s")<0)return null;
        }
        return new Frame(parsed);
    }
}
