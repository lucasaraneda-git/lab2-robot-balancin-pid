package cl.robotica.balancin32;

import org.junit.Test;
import static org.junit.Assert.*;

public class ProtocolTest {
    private String row(){
        // Ejemplo sintético con los nombres y separadores del firmware de 32 mm.
        return "Angulo:0.220\tReferencia:0.100\tP:0.000\tI:0.000\tD:0.000\tVoltaje:0.000\tGiro:-2.100"+
            "\tPWM_L:0\tPWM_R:0\tCuenta_L:7\tCuenta_R:-9\tCPS_L:0.0\tCPS_R:0.0"+
            "\tRPM_L:0.00\tRPM_R:0.00\tRPMValidas:1\tArm:0\tFallo:0\tt_ms:32100"+
            "\tAnguloBruto:0.320\tOffset:0.100\tIMU_OK:1\tCalibrado:1\tCalibrando:0"+
            "\tVel_L:0.000\tVel_R:0.000\tVel:0.000\tVelRef:0.000\tVelCmd:0.000\tInclinacionVel:0.000"+
            "\tVelOn:1\tVelOK:1\tTest:0";
    }
    @Test public void pista(){
        String ext=row()+"\tLinea_mm:-7.52\tLineaVe:1\tLineaU:-0.12\tLineaOn:1";
        assertTrue(Protocol.parse(ext).canArm());
        assertFalse(Protocol.parse(ext.replace("LineaVe:1","LineaVe:0")).canArm());
        assertNull(Protocol.parse(ext.replace("LineaOn:1","LineaOn:2")));
        assertNull(Protocol.parse(row()+"\tLinea_mm:0"));
        for(String cmd:new String[]{"LPD 3 4.5 0.5","LSIGN -1","AUTOTRIM 1","LINEA 1","LMON 1","BUSCAR 0","LCAL","IMU 1"})
            assertTrue(Protocol.allows(cmd));
    }
    @Test public void lectura(){
        Protocol.Frame f=Protocol.parse(row());
        assertNotNull(f);assertEquals(33,f.n.size());assertTrue(f.canArm());
        assertEquals(-9,f.n.get("Cuenta_R"),0.0);
    }
    @Test public void tramasMalFormadas(){
        assertNull(Protocol.parse(row().replace("0.220","NaN")));
        assertNull(Protocol.parse(row().replace("\tTest:0","")));
        assertNull(Protocol.parse(row()+"\tArm:1"));
        assertNull(Protocol.parse(row().replace("Arm:0","Arm:3")));
        assertNull(Protocol.parse(row().replace("PWM_L:0","PWM_L:256")));
        assertNull(Protocol.parse("OK: comando recibido"));
    }
    @Test public void bloqueosDeArmado(){
        for(String change:new String[]{"Fallo:0 Fallo:1","Calibrado:1 Calibrado:0","Calibrando:0 Calibrando:1",
                "Angulo:0.220 Angulo:6.300","Giro:-2.100 Giro:18.000","VelOK:1 VelOK:0","IMU_OK:1 IMU_OK:0",
                "Test:0 Test:1","Arm:0 Arm:1"}){
            String[] parts=change.split(" ");
            assertFalse(change,Protocol.parse(row().replace(parts[0],parts[1])).canArm());
        }
    }
    @Test public void ordenesValidas(){
        for(String s:new String[]{"CAL","ARM","STOP","STATUS","ENC","TELEM 1","VOFF","VEL 0","VEL -0.2",
            "PID 16.5 450 0.05","PID 16.5 450 0.005","VPI 6 3.14","ESIGN -1 1","CPR 1440 1440",
            "GAIN 0.89 1","RAMP 255","MAXANG 0.6","TRIM -0.1","DEAD 30 30"})assertTrue(s,Protocol.allows(s));
    }
    @Test public void limitesEInyeccionDeOrdenes(){
        for(String s:new String[]{"ARM\n","STOP\rARM","VEL 0.21","VEL NaN","PID 16,5 450 0,05","PID 1 800 0",
                "PID -1 5 0.05","PID 1 2 1.1","CPR 0 1440","ESIGN 0 1","GAIN 0.49 0.7","MAXANG 4",
                "TELEM 0","TEST 60 60 500","GIRAR","AUTOTRIM 2","LPD 3 21 0.5","LSIGN 0","LINEA 2","TRIM -6","RAMP 12.5"})assertFalse(s,Protocol.allows(s));
    }

    @Test public void final49(){
        String line=row()+" Linea_mm:0 LineaVe:1 LineaU:0 LineaOn:0 EstadoLinea:0 VelMarcha:0 Busqueda_s:0 IMU_REC:0 IMU_PAUSA:0 IMU_ERR:0 CAL_N:400 CAL_DESC:0 Modo:0 Mando:0 GiroCmd:0 GiroManual:0";
        assertEquals(49,Protocol.parse(line).n.size());
        assertTrue(Protocol.parse(line).canArm());
        assertFalse(Protocol.parse(line.replace("PAUSA:0","PAUSA:1")).canArm());
        assertNull(Protocol.parse(line.replace("EstadoLinea:0","EstadoLinea:9")));
        assertNull(Protocol.parse(line.replace(" Mando:0","")));
        assertNull(Protocol.parse(line.replace("Modo:0","Modo:1")));
    }
    @Test public void mandosFinales(){
        for(String cmd:new String[]{"CALI","CALL","JOY -0.2 0.5","JOY 0 -0.3","SEGUIR 0.01","FRENAR","MODO LINEA","MODO MANUAL","MSIGN -1"})assertTrue(cmd,Protocol.allows(cmd));
        for(String cmd:new String[]{"JOY 0.21 0","JOY 0 -0.51","JOY 0","SEGUIR 0","SEGUIR 0.21","MODO 1","MSIGN 0"})assertFalse(cmd,Protocol.allows(cmd));
    }
}
