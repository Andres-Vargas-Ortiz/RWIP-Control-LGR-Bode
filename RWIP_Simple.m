function RWIP_Simple()
% RWIP - Interfaz sencilla para el proyecto de Control I.
% MATLAB R2020b o posterior. No necesita Control System Toolbox.
% El Arduino calculara el control discreto cada 10 ms (timer).
% Esta aplicacion solo envia comandos y recibe las mediciones.
% Los coeficientes se definen en el codigo Arduino.
% BODE = PI + adelanto diseñado en el plano w.
% Dos modos disponibles: LGR y BODE.
%
% Protocolo previsto: ver PROTOCOLO_SIMPLE.txt.
% NO funciona directamente con el firmware PID anterior.

puerto = [];
latido = []; % Envio de PING; Arduino aplica watchdog.
listo = false;
activo = false;
modoConfirmado = false;
modo = 'LGR';
pausa = false;
tInicio = NaN;
D = zeros(0,7); % t, angulo, referencia, PWM, velocidad, modo, activo

% -------- Interfaz --------
f = uifigure('Name','RWIP - LGR / Bode PI + adelanto', ...
    'Position',[80 55 1220 780], 'Color',[0.97 0.98 1]);
f.CloseRequestFcn = @cerrar;
g = uigridlayout(f,[5 1]);
g.RowHeight = {86,'1x','1x','1x',25};
g.Padding = [10 10 10 10];
g.RowSpacing = 7;

c = uigridlayout(g,[2 12]);
c.Layout.Row = 1;
c.RowHeight = {32,32};
c.ColumnWidth = repmat({'1x'},1,12);
c.Padding = [2 2 2 2];
c.ColumnSpacing = 4;
c.RowSpacing = 5;

ponerEtiqueta('Puerto',1,1);
ePuerto = ponerTexto('COM9',1,2);
ponerBoton('Conectar',1,3,@conectar);
ponerEtiqueta('Controlador',1,4);
eModo = uidropdown(c,'Items',{'LGR','BODE'},'Value','LGR', ...
    'ValueChangedFcn',@cambiarModo);
poner(eModo,1,5);
ponerBoton('Elegir',1,6,@elegirModo);
ponerEtiqueta('Ref. (deg)',1,7);
eRef = ponerNumero(0,1,8);
eRef.Limits = [-1 1];
ponerBoton('Enviar ref.',1,9,@enviarReferencia);
ponerEtiqueta('PWM max.',1,10);
ePwm = ponerNumero(60,1,11);
ePwm.Limits = [0 255];
ponerBoton('Aplicar',1,12,@enviarLimite);

ponerBoton('INICIAR',2,1,@iniciar);
ponerBoton('DETENER',2,2,@detener);
ponerBoton('Cero arriba',2,3,@calibrar);
ponerBoton('Pausar graf.',2,4,@congelar);
ponerBoton('Limpiar',2,5,@limpiar);
ponerBoton('Guardar CSV',2,6,@guardarCSV);
ponerBoton('Abrir CSV',2,7,@abrirCSV);
estado = uilabel(c,'Text','Sin conexion. Motor detenido.', ...
    'FontWeight','bold','FontColor',[0.55 0.29 0.17]);
poner(estado,2,[8 12]);


ax1 = uiaxes(g); ax1.Layout.Row = 2;
ylabel(ax1,'Angulo (deg)'); title(ax1,'Posicion angular'); grid(ax1,'on');
hA = plot(ax1,nan,nan,'b','LineWidth',1.5); hold(ax1,'on');
hR = plot(ax1,nan,nan,'--k','LineWidth',1.2); hold(ax1,'off');
legend(ax1,{'Angulo','Referencia'},'Location','northeast');

ax2 = uiaxes(g); ax2.Layout.Row = 3;
ylabel(ax2,'PWM aplicado (-255 a 255)'); title(ax2,'Senal de control'); grid(ax2,'on');
hP = plot(ax2,nan,nan,'Color',[0.85 0.35 0.15],'LineWidth',1.5);

ax3 = uiaxes(g); ax3.Layout.Row = 4;
xlabel(ax3,'Tiempo (s)'); ylabel(ax3,'Velocidad estimada (deg/s)');
title(ax3,'Estado estimado: velocidad angular del brazo'); grid(ax3,'on');
hW = plot(ax3,nan,nan,'Color',[0.15 0.55 0.38],'LineWidth',1.3);

info = uilabel(g,'Text', ...
    'LGR y BODE PI+adelanto. Velocidad del brazo estimada, no RPM de rueda.', ...
    'FontColor',[0.34 0.38 0.42]);
info.Layout.Row = 5;

% -------- Componentes sencillos --------
    function poner(obj,fila,columna)
        obj.Layout.Row = fila;
        obj.Layout.Column = columna;
    end

    function ponerEtiqueta(valor,fila,columna)
        o = uilabel(c,'Text',valor,'HorizontalAlignment','right');
        poner(o,fila,columna);
    end

    function o = ponerTexto(valor,fila,columna)
        o = uieditfield(c,'text','Value',valor);
        poner(o,fila,columna);
    end

    function o = ponerNumero(valor,fila,columna)
        o = uieditfield(c,'numeric','Value',valor);
        poner(o,fila,columna);
    end

    function ponerBoton(nombre,fila,columna,funcion)
        o = uibutton(c,'Text',nombre,'ButtonPushedFcn',funcion);
        poner(o,fila,columna);
    end

% -------- Comunicacion serie --------
    function enviar(comando)
        if isempty(puerto), return; end
        try
            writeline(puerto,char(comando));
        catch ME
            estado.Text = ['Error de envio: ' ME.message];
        end
    end

    function conectar(~,~)
        if ~isempty(puerto), return; end
        try
            puerto = serialport(strtrim(ePuerto.Value),115200,'Timeout',1);
            configureTerminator(puerto,'LF');
            flush(puerto);
            configureCallback(puerto,'terminator',@recibir);
            latido = timer('ExecutionMode','fixedSpacing', ...
                'Period',0.3,'TimerFcn',@enviarLatido);
            start(latido);
            listo = false;
            modoConfirmado = false;
            enviar('HELLO');
            estado.Text = 'Conectado. Esperando READY del Arduino.';
        catch ME
            if ~isempty(latido)
                try, stop(latido); delete(latido); catch, end
                latido = [];
            end
            if ~isempty(puerto)
                try, configureCallback(puerto,'off'); delete(puerto); catch, end
            end
            puerto = [];
            uialert(f,ME.message,'No se pudo conectar');
        end
    end

    function enviarLatido(~,~)
        if ~isempty(puerto), enviar('PING'); end
    end

    function recibir(~,~)
        try
            linea = strtrim(char(readline(puerto)));
            if startsWith(linea,'READY')
                listo = true;
                enviar(['MODE,' modo]);
                estado.Text = 'BODE = PI+adelanto en el plano w.';
            elseif startsWith(linea,'OK,MODE,')
                modoConfirmado = strcmp(strtrim(linea(9:end)),modo);
                estado.Text = ['Modo confirmado: ' modo];
            elseif strcmp(linea,'OK,START')
                activo = true;
                estado.Text = ['Control activo: ' modo];
            elseif startsWith(linea,'OK,REF,')
                estado.Text = ['Referencia confirmada: ' strtrim(linea(8:end)) ' grados'];
            elseif startsWith(linea,'OK,REF')
                estado.Text = 'Referencia confirmada.';
            elseif strcmp(linea,'OK,STOP')
                activo = false;
                estado.Text = 'Motor detenido.';
            elseif startsWith(linea,'ERR,')
                activo = false;
                estado.Text = ['Arduino: ' linea];
            elseif startsWith(linea,'T,')
                valores = str2double(split(string(linea),','));
                if numel(valores) ~= 7 || any(~isfinite(valores(2:end)))
                    return;
                end
                ms = valores(2); ang = valores(3); ref = valores(4);
                pwm = valores(5); m = valores(6); encendido = valores(7);
                if isnan(tInicio), tInicio = ms; end
                t = (ms - tInicio)/1000;
                if isempty(D) || t <= D(end,1)
                    vel = 0;
                else
                    delta = mod(ang-D(end,2)+180,360)-180;
                    vel = delta/(t-D(end,1));
                end
                D(end+1,:) = [t ang ref pwm vel m encendido]; %#ok<AGROW>
                if mod(size(D,1),5)==0 && ~pausa
                    dibujar();
                end
            end
        catch
            % Una linea incompleta no debe cerrar la interfaz.
        end
    end

% -------- Botones --------
    function cambiarModo(~,~)
        if activo
            eModo.Value = modo;
            estado.Text = 'Detenga el controlador antes de cambiar de modo.';
            return;
        end
        modo = eModo.Value;
        modoConfirmado = false;
    end

    function elegirModo(~,~)
        if ~listo || activo, return; end
        modo = eModo.Value;
        modoConfirmado = false;
        enviar(['MODE,' modo]);
    end

    function enviarReferencia(~,~)
        if listo, enviar(sprintf('REF,%.4f',eRef.Value)); end
    end

    function enviarLimite(~,~)
        if listo, enviar(sprintf('LIMIT,%d',round(ePwm.Value))); end
    end

    function calibrar(~,~)
        if ~listo || activo, return; end
        opcion = uiconfirm(f, ...
            'Solo calibre con el brazo sujeto en vertical superior y motor apagado.', ...
            'Calibrar cero','Options',{'Calibrar','Cancelar'}, ...
            'DefaultOption',2,'CancelOption',2);
        if strcmp(opcion,'Calibrar'), enviar('ZERO'); end
    end

    function iniciar(~,~)
        if ~listo || ~modoConfirmado || activo
            estado.Text = 'Conecte Arduino y confirme el controlador antes de iniciar.';
            return;
        end
        enviar('START'); % El motor arranca SOLO si Arduino acepta.
    end

    function detener(~,~)
        enviar('STOP');
        activo = false;
        estado.Text = 'Parada solicitada. Verifique el motor.';
    end

    function congelar(~,~)
        pausa = ~pausa;
        if ~pausa, dibujar(); end
    end

    function limpiar(~,~)
        if activo, return; end
        D = zeros(0,7); tInicio = NaN;
        dibujar();
    end

    function guardarCSV(~,~)
        if isempty(D), return; end
        [archivo,ruta] = uiputfile('*.csv','Guardar datos del RWIP');
        if isequal(archivo,0), return; end
        tabla = array2table(D,'VariableNames', ...
            {'tiempo_s','angulo_deg','referencia_deg','pwm_aplicado', ...
             'velocidad_est_deg_s','modo','activo'});
        writetable(tabla,fullfile(ruta,archivo));
        estado.Text = 'CSV guardado.';
    end

    function abrirCSV(~,~)
        if activo, return; end
        [archivo,ruta] = uigetfile('*.csv','Abrir CSV');
        if isequal(archivo,0), return; end
        try
            T = readtable(fullfile(ruta,archivo));
            t = columna(T,'tiempo_s',[]);
            ang = columna(T,'angulo_deg',[]);
            if isempty(t) || isempty(ang), error('CSV sin tiempo_s o angulo_deg'); end
            t = t-t(1);
            ref = columna(T,'referencia_deg',zeros(size(t)));
            pwm = columna(T,'pwm_aplicado',zeros(size(t)));
            vel = columna(T,'velocidad_est_deg_s',[]);
            if isempty(vel), vel = columna(T,'velocidad_deg_s',nan(size(t))); end
            m = columna(T,'modo',zeros(size(t)));
            enc = columna(T,'activo',zeros(size(t)));
            D = [t(:) ang(:) ref(:) pwm(:) vel(:) m(:) enc(:)];
            tInicio = NaN;
            dibujar();
            estado.Text = ['CSV abierto: ' archivo];
        catch ME
            uialert(f,ME.message,'Error leyendo CSV');
        end
    end

    function x = columna(T,nombre,porDefecto)
        if ismember(nombre,T.Properties.VariableNames)
            x = T.(nombre);
        else
            x = porDefecto;
        end
    end

    function dibujar()
        if isempty(D)
            set(hA,'XData',nan,'YData',nan);
            set(hR,'XData',nan,'YData',nan);
            set(hP,'XData',nan,'YData',nan);
            set(hW,'XData',nan,'YData',nan);
            return;
        end
        % Mostrar los ultimos 30 segundos; el CSV guarda toda la prueba.
        idx = D(:,1)>=max(0,D(end,1)-30);
        set(hA,'XData',D(idx,1),'YData',D(idx,2));
        set(hR,'XData',D(idx,1),'YData',D(idx,3));
        set(hP,'XData',D(idx,1),'YData',D(idx,4));
        set(hW,'XData',D(idx,1),'YData',D(idx,5));
        drawnow limitrate;
    end

    function cerrar(~,~)
        if ~isempty(latido)
            try, stop(latido); delete(latido); catch, end
        end
        if ~isempty(puerto)
            try
                writeline(puerto,'STOP');
                configureCallback(puerto,'off');
                delete(puerto);
            catch
            end
        end
        delete(f);
    end
end
