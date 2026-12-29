clc; clear; close all;

%% 1. Planta y especificaciones iniciales
s=tf('s'); Ts=0.01; z=tf('z',Ts);
Gs=-2.90363*s/(s^3+1.93905*s^2-75.87495*s-111.65314);
Gz=c2d(Gs,Ts,'zoh');
Mp=0.10; zeta=-log(Mp)/sqrt(pi^2+log(Mp)^2);
ts=1; wn=4/(zeta*ts); wd=wn*sqrt(1-zeta^2);
zd_inicial=exp((-zeta*wn+1i*wd)*Ts);

%% 2. Ceros, condicion de angulo y ganancia en el punto del LGR
C0=-(z-0.94)*(z-0.97)/(z*(z-1));
K=1700; Clgr=K*C0; L=Clgr*Gz;
T=minreal(feedback(L,1));
zd_final=0.958534+1i*0.011457;
fase=mod(rad2deg(angle(evalfr(C0*Gz,zd_final))),360);
Km=1/abs(evalfr(C0*Gz,zd_final));
fprintf('Polo inicial por Mp y ts: %.6f%+.6fj\n',real(zd_inicial),imag(zd_inicial));
fprintf('Polo seleccionado sobre LGR: %.6f%+.6fj\n',real(zd_final),imag(zd_final));
fprintf('Angulo: %.3f grados; ganancia por magnitud: %.1f\n',fase,Km);

%% 3. Lugar de raices, respuesta y polos sin cancelaciones
figure; rlocus(C0*Gz); grid on; title('Diseno LGR del RWIP');
figure; step(T,3); grid on; title('Respuesta nominal con LGR');
[ng,dg]=tfdata(Gz,'v'); [nc,dc]=tfdata(Clgr,'v');
D=conv(dg,dc); N=conv(ng,nc);
N=[zeros(1,length(D)-length(N)) N];
polos=roots(D+N);
disp('C_LGR(z)'); Clgr
disp('Polos completos del lazo (incluye z=1)'); disp(polos);
