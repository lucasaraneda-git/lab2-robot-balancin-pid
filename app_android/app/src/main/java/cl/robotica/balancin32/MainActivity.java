package cl.robotica.balancin32;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.app.AlertDialog;
import android.bluetooth.*;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.net.Uri;
import android.os.*;
import android.provider.Settings;
import android.view.*;
import android.webkit.*;
import android.widget.FrameLayout;
import org.json.JSONObject;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;

/** El panel es local. El puente Android solo permite el protocolo del balancín y exportar CSV. */
public final class MainActivity extends Activity {
    private static final int CONNECT=10, SAVE=20;
    private static final String ORIGIN="https://appassets.androidplatform.net/";
    private volatile Link link;
    private WebView web;
    private volatile boolean foreground=false;
    private String pendingCsv;
    private boolean selecting;
    @SuppressLint("SetJavaScriptEnabled")
    @Override protected void onCreate(Bundle state){
        super.onCreate(state);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        getWindow().getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE |
            View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_LIGHT_STATUS_BAR | View.SYSTEM_UI_FLAG_LIGHT_NAVIGATION_BAR);
        FrameLayout root=new FrameLayout(this);
        root.setBackgroundColor(0xffffffff);
        root.setOnApplyWindowInsetsListener((v,i)->{
            v.setPadding(i.getSystemWindowInsetLeft(),i.getSystemWindowInsetTop(),
                i.getSystemWindowInsetRight(),i.getSystemWindowInsetBottom());
            return i.consumeSystemWindowInsets();
        });
        web=new WebView(this);
        web.setBackgroundColor(0xffffffff);
        root.addView(web,new FrameLayout.LayoutParams(-1,-1));
        setContentView(root);root.requestApplyInsets();
        WebSettings prefs=web.getSettings();
        prefs.setJavaScriptEnabled(true);
        prefs.setAllowContentAccess(false);
        prefs.setAllowFileAccess(false);
        prefs.setUseWideViewPort(true);
        prefs.setBlockNetworkLoads(true);
        prefs.setMixedContentMode(WebSettings.MIXED_CONTENT_NEVER_ALLOW);
        // El panel usa loadDataWithBaseURL. Android debe procesar su carga local (data:).
        // Los accesos a red, archivos externos y proveedores de contenido siguen bloqueados.
        web.setWebViewClient(new WebViewClient(){
            @Override public boolean shouldOverrideUrlLoading(WebView view,WebResourceRequest r){return true;}
            @Override public boolean onRenderProcessGone(WebView w,RenderProcessGoneDetail details){
                shutdown();finish();return true;
            }
        });
        web.addJavascriptInterface(new Bridge(),"Robot");
        // Los mismos archivos se abren en un navegador en modo de práctica.
        try {
            String page=asset("index.html")
              .replace("<link rel=\"stylesheet\" href=\"panel.css\">","<style>"+asset("panel.css")+"</style>")
              .replace("<script src=\"protocol.js\"></script>","<script>"+asset("protocol.js")+"</script>")
              .replace("<script src=\"app.js\"></script>","<script>"+asset("app.js")+"</script>");
            web.loadDataWithBaseURL(ORIGIN,page,"text/html",null,ORIGIN);
        }catch(IOException e){throw new IllegalStateException("Falta un archivo del panel",e);}
    }
    private String asset(String name)throws IOException{
        try(InputStream in=getAssets().open(name);ByteArrayOutputStream out=new ByteArrayOutputStream()){
            byte[] buf=new byte[4096];int count;
            while((count=in.read(buf))!=-1)out.write(buf,0,count);
            return new String(out.toByteArray(),StandardCharsets.UTF_8);
        }
    }
    private void post(String type,String value){
        runOnUiThread(()->{
            if(web!=null)web.evaluateJavascript("window.receive&&window.receive("+JSONObject.quote(type)+","+JSONObject.quote(value)+")",null);
        });
    }
    private void onLink(Link sender,String type,String value){
        runOnUiThread(()->{
            if(link!=sender)return;
            if("offline".equals(type))link=null;
            post(type,value);
        });
    }
    public final class Bridge {
        @JavascriptInterface public void connect(){
            runOnUiThread(()->{
                if(link!=null || selecting || !foreground)return;
                if(Build.VERSION.SDK_INT>=31 && checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT)!=PackageManager.PERMISSION_GRANTED){
                    requestPermissions(new String[]{Manifest.permission.BLUETOOTH_CONNECT},CONNECT);
                } else choosePeer();
            });
        }
        @JavascriptInterface public void disconnect(){Link l=link;if(l!=null)l.close("Enlace cerrado. Comprueba que los motores estén detenidos.");}
        @JavascriptInterface public void pulse(boolean pressed){Link l=link;if(l!=null && foreground){l.pulse();if(pressed)l.hold();}}
        @JavascriptInterface public boolean send(String cmd){
            Link l=link;return l!=null && (foreground || "STOP".equals(cmd)) && l.send(cmd);
        }
        @JavascriptInterface public void saveCsv(String csv){
            if(csv==null || csv.length()>9000000 || !csv.startsWith("origen;"))return;
            runOnUiThread(()->save(csv));
        }
    }
    @Override public void onRequestPermissionsResult(int code,String[] names,int[] grants){
        super.onRequestPermissionsResult(code,names,grants);
        if(code==CONNECT){
            if(grants.length>0 && grants[0]==PackageManager.PERMISSION_GRANTED) choosePeer();
            else post("offline","Falta el permiso Dispositivos cercanos. Puedes activarlo en Ajustes.");
        }
    }
    @SuppressLint("MissingPermission")
    private void choosePeer(){
        if(isFinishing() || isDestroyed() || link!=null)return;
        BluetoothManager manager=getSystemService(BluetoothManager.class);
        BluetoothAdapter adapter=manager==null?null:manager.getAdapter();
        if(adapter==null){post("offline","Este equipo no dispone de Bluetooth clásico. Prueba la demo.");return;}
        try{
            List<BluetoothDevice> peers=new ArrayList<>();
            List<String> labels=new ArrayList<>();
            if(adapter.isEnabled()){
                for(BluetoothDevice d:adapter.getBondedDevices()){
                    if(!Protocol.NAME.equals(d.getName()))continue;
                    peers.add(d);
                    labels.add(d.getName()+"  ·  "+d.getAddress().substring(12));
                }
            }
            selecting=true;
            AlertDialog.Builder picker=new AlertDialog.Builder(this).setTitle("Bluetooth · BALANCIN")
                .setNegativeButton("Cancelar",(d,i)->post("offline","Conexión cancelada."))
                .setOnCancelListener(d->post("offline","Conexión cancelada."))
                .setOnDismissListener(d->selecting=false)
                .setNeutralButton("Ajustes",(d,i)->{
                    post("offline","Vincula BALANCIN y vuelve a conectar.");
                    startActivity(new Intent(Settings.ACTION_BLUETOOTH_SETTINGS));
                });
            if(peers.isEmpty())picker.setMessage("Activa Bluetooth y vincula BALANCIN en los ajustes del teléfono. Después vuelve y pulsa Conectar.");
            else picker.setItems(labels.toArray(new String[0]),(d,i)->{
                if(!foreground){post("offline","Vuelve a conectar desde la app.");return;}
                link=new Link(peers.get(i),this::onLink);
                post("connecting","Abriendo enlace serie…");link.start();
            });
            picker.show();
        }catch(SecurityException ex){selecting=false;post("offline","Permiso de Bluetooth insuficiente.");}
    }
    private void save(String csv){
        if((link!=null && link.active()) || pendingCsv!=null || !foreground){
            post("notice","Detén el robot antes de guardar.");return;
        }
        pendingCsv=csv;
        Intent intent=new Intent(Intent.ACTION_CREATE_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE)
            .setType("text/csv").putExtra(Intent.EXTRA_TITLE,"balancin32_"+System.currentTimeMillis()+".csv");
        try{startActivityForResult(intent,SAVE);}
        catch(android.content.ActivityNotFoundException e){pendingCsv=null;post("notice","No hay un selector de archivos disponible.");}
    }
    @Override protected void onActivityResult(int request,int result,Intent data){
        super.onActivityResult(request,result,data);
        if(request!=SAVE)return;
        String text=pendingCsv;pendingCsv=null;
        if(result!=RESULT_OK || data==null || data.getData()==null || text==null){post("notice","Guardado cancelado.");return;}
        Uri uri=data.getData();
        new Thread(()->{
            try(OutputStream out=getContentResolver().openOutputStream(uri,"wt")){
                if(out==null)throw new IOException();
                out.write(("\ufeff"+text).getBytes(StandardCharsets.UTF_8));out.flush();
            }catch(Exception e){post("notice","No fue posible guardar el registro.");return;}
            post("notice","CSV guardado.");
        },"Guardar-CSV").start();
    }
    private void shutdown(){
        Link l=link;
        if(l!=null)l.close("App en pausa. Se solicitó STOP y se cerró la conexión.");
    }
    @Override protected void onPause(){
        foreground=false;shutdown();
        if(web!=null)web.onPause();
        super.onPause();
    }
    @Override protected void onResume(){
        super.onResume();foreground=true;
        if(web!=null)web.onResume();
    }
    @Override protected void onDestroy(){
        shutdown();
        if(web!=null){
            web.removeJavascriptInterface("Robot");
            ((FrameLayout)web.getParent()).removeView(web);web.destroy();web=null;
        }
        super.onDestroy();
    }
}
