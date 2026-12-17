%% SEGUIDOR DE LINEAS BALANCIN
% Parametros fisicos independientes
% Sistema Internacional de Unidades

%% Constantes fisicas

g = 9.81;       % Gravedad [m/s^2]

%% Masas

me = 0.145;     % Masa estructura [kg]
mc = 0.105;     % Masa componentes y motores [kg]
mw = 0.015;     % Masa individual rueda [kg]

%% Dimensiones

D = 0.042;      % Diametro ruedas [m]
h = 0.060;      % Distancia eje-centro de masa [m]

%% Momentos de inercia

Jb = 5e-4;      % Inercia del cuerpo respecto al CM [kg*m^2]

%% Condiciones iniciales

x0 = 0;
v0 = 0;
theta0 = 0;
omega0 = 0;

psi0 = 0;
psi_dot0 = 0;

%% CONTROLADOR DE EQUILIBRIO

Kp_theta = 22.6;
Ki_theta = 167.1;
Kd_theta = 0.113;
N_theta  = 100;

theta_ref = 0;

%% PARAMETROS MOTORES N20

V_nom = 6;
RPM_motor = 300;
tau_stall = 0.0403;
n_motores = 2;

%% PARAMETROS CALCULADOS

omega_nl = RPM_motor*2*pi/60;

A_m = n_motores*tau_stall/V_nom;
B_m = n_motores*tau_stall/omega_nl;

%% CONTROLADOR DE VELOCIDAD

v_ref = 0;

Kp_v = 0.2;
Ki_v = 0.2;

theta_max = 5*pi/180;

%% Coeficientes de cada motor

A_ind = A_m/2;
B_ind = B_m/2;

%% PARAMETROS DE GIRO

b = 0.100;       % Distancia entre ruedas [m]
Jz = 5e-4;       % Inercia efectiva de giro [kg*m^2]

K_giro = b/(D*Jz);

%% Coeficiente cinematico de giro

K_vel_giro = b/D;

%% PARAMETROS SEGUIMIENTO DE LINEA

Ls = 0.05;     % Distancia eje-sensores [m]

%% CONTROLADOR DE SEGUIMIENTO DE LINEA

Kp_linea = 5;
Kd_linea = 3;
N_linea = 30;

Vd_max = 0.5;

%% CONDICIONES INICIALES

x0 = 0;
v0 = 0;

theta0 = 10*pi/180;
omega0 = 0;

psi0 = 10*pi/180;
psi_dot0 = 0;

y0 = 0.01;

%% Condicion inicial del filtro

e_linea0 = -(y0 + Ls*sin(psi0));








