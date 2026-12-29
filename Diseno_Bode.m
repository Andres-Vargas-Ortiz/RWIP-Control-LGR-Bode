clc; clear; close all;

%% 1. Planta y margen deseado
s=tf('s'); Ts=0.01; w=tf('s');
Gs=-2.90363*s/(s^3+1.93905*s^2-75.87495*s-111.65314);
Gz=c2d(Gs,Ts,'zoh'); Gw=d2c(Gz,'tustin');
Mp=0.10; zeta=-log(Mp)/sqrt(pi^2+log(Mp)^2);
MFdes=atand(2*zeta/sqrt(sqrt(1+4*zeta^4)-2*zeta^2));

%% 2. PI con cero adicional
K=-250; Ti=0.33;
Cpi=K*(1+Ti*w)/w; Lpi=Cpi*Gw;
[~,MFpi,~,wc0]=margin(Lpi);
figure; margin(Lpi); grid on; title('Bode del precompensador PI');

%% 3. Adelanto por tanteo desde 5 grados
for reserva=5:5:85
    phi=MFdes-MFpi+reserva;
    if phi>=90, error('Un solo adelanto no cubre esta fase'); end
    a=(1+sind(phi))/(1-sind(phi));
    f=@(wc) 20*log10(abs(evalfr(Lpi,1i*wc)))+10*log10(a);
    wc=fzero(f,[wc0 1e4]);
    T1=1/(wc*sqrt(a));
    Cadel=(1+a*T1*w)/(1+T1*w);
    L=Cpi*Cadel*Gw;
    fase=rad2deg(angle(evalfr(Lpi,1i*wc)));
    if fase>0, fase=fase-360; end
    perdida=MFpi-(180+fase);
    [~,MF,~,wcReal]=margin(L);
    fprintf('Reserva=%g; perdida=%.3f; MF=%.3f; wc=%.3f\n',reserva,perdida,MF,wcReal);
    if perdida<reserva && MF>=MFdes, break; end
end

%% 4. Controlador discreto y respuesta nominal
Cw=Cpi*Cadel; Cz=c2d(Cw,Ts,'tustin');
T=minreal(feedback(Cz*Gz,1));
fprintf('MF deseado=%.3f; MF obtenido=%.3f; a=%.5f; T1=%.8f\n',MFdes,MF,a,T1);
disp('Controlador C(w)'); Cw
disp('Controlador C(z)'); Cz
figure; margin(Cw*Gw); grid on; title('Bode del PI con adelanto');
figure; nyquist(Cw*Gw); grid on; title('Nyquist del lazo Bode');
t=0:Ts:3; [y,~]=step(T,t);
figure; plot(t,0.2*y,'LineWidth',1.3); hold on; yline(0.2,'--'); grid on;
xlabel('Tiempo (s)'); ylabel('Angulo (grados)');
legend('PI + adelanto','Referencia');

%% 5. Polos completos del lazo
[ng,dg]=tfdata(Gz,'v'); [nc,dc]=tfdata(Cz,'v');
D=conv(dg,dc); N=conv(ng,nc);
N=[zeros(1,length(D)-length(N)) N];
disp('Polos completos (incluye z=1)'); disp(roots(D+N));
