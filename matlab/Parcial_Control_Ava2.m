%% Se hace el diseño del PID inicial

% Se Crea el sistema del motor DC
numerador = [8734];
denominador = [1 14.47 30.15];

Gs = tf(numerador,denominador);

%Se abre el PID tuner
pidTuner(Gs, 'PID');

%% Se discretiza PID 

% Kp = 0.0066;
% Ki = 0.0221;
% Kd = 0.000432;

Kp= 0.04975;
Ki=0.2308;
Kd=0.00268; 

Ts =0.4;

s = tf('s');
Controlador = Kp + Ki/s + Kd*s;
ControlDis = c2d(Controlador, Ts, 'tustin');

%% Este metodo es la identificacion en linea
%--- Identificacion del Sistema---
n = 2; 
theta_hat = zeros(2*n, 1);
P = 1000 * eye(2*n);
y_buf = zeros(n, 1);
u_buf = zeros(n, 1);

e_buf_pid = zeros(3, 1);  % Buffer para errores [e(k), e(k-1), e(k-2)]
u_prev_pid = zeros(2, 1); % Buffer para salidas anteriores [u(k-1), u(k-2)]

%Tiempo de muestreo estimado para la identificacion
Ts = 0.4;

% Referencia deseada 1200 RPM
ref = 1000;

% Configuración Grafica - CREAR DOS LÍNEAS SEPARADAS
figure;
hold on; % Mantener ambas líneas en el mismo gráfico
h_y = plot(0, 0, 'b-', 'LineWidth', 1.5);  % Línea para y_data (azul)
h_ye = plot(0, 0, 'r--', 'LineWidth', 1.5); % Línea para ye_data (rojo punteado)
title('Comportamiento RPM - Identificación del Sistema');
xlabel('Tiempo');
ylabel('RPM');
legend('RPM Real (y)', 'RPM Estimado (ye)', 'Location', 'best');
grid on;
hold off;

max_points = 50; % Buffer con límite para graficar
y_data = [];
ye_data = [];
time_data = [];

%Crea un objeto serialport para la comunicación
DAQ = serialport("COM7", 57600);
arduino = serialport("COM3", 57600);

x_limits = [0, 50]; % Límites iniciales del eje X
y_limits = [0, 2000]; % Límites iniciales del eje Y (ajusta según tu rango RPM)

while true
    if DAQ.NumBytesAvailable > 0
        datosRecibidos = readline(DAQ);
        
        if ~isempty(datosRecibidos)
            try
                valores = strsplit(strtrim(datosRecibidos), '\t');
                
                if length(valores) >= 3
                    t = str2double(valores{1});
                    u = str2double(valores{2});
                    y = str2double(valores{3});
                    
                    % 1. IDENTIFICACIÓN EN LÍNEA
                    phi = [-y_buf; u_buf];
                    e = y - (phi' * theta_hat);
                    K = (P * phi) / (1 + (phi' * P * phi) );
                    theta_hat = theta_hat + (K * e);
                    P = P - (K * phi' * P);
                    
                    % Actualizar buffers
                    y_buf = [y; y_buf(1:end-1)];
                    u_buf = [u; u_buf(1:end-1)];
                    
                    ye = phi' * theta_hat;
                    
                    % 3. Señal de Error
                    error_pid = ref - ye;
                    

                    % 2. CONTROL PID DISCRETO
                    
                    % Actualizar buffer de errores (posición más reciente)
                    e_buf_pid = [error_pid; e_buf_pid(1:end-1)];
                    
                    % Calcular salida del PID usando ecuación de diferencia
                    % u(k) = u(k-2) + 0.01318*e(k) + 0.00452*e(k-1) - 0.00002*e(k-2)

                    %u_pid = u_prev_pid(2) + 0.01318*e_buf_pid(1) +
                    %0.00452*e_buf_pid(2) - 0.00002*e_buf_pid(3); PID sin
                    %mover
                    u_pid = u_prev_pid(2) + 0.1093*e_buf_pid(1) + 0.06552*e_buf_pid(2) + 0.00981*e_buf_pid(3); %PID mod
                    
                    % Actualizar buffer de salidas anteriores
                    u_prev_pid = [u_pid; u_prev_pid(1:end-1)];

                    % Saturación
                    u_saturated = max(min(u_pid, 5), 1.5);
                    
                    pwm = (u_saturated * 225) / 5;
                    %pwm = (u_saturated * 200) / 5;

                    % 4. Enviar señal de control
                    comando = sprintf('%d\n', round(pwm));
                    writeline(arduino, comando);
                    %disp(round(pwm))
                    
                    % Almacena los datos (los últimos 50)
                    time_data(end+1) = t;
                    y_data(end+1) = y;
                    ye_data(end+1) = ye;
                    
                    % Limitar el tamaño de los buffers para eficiencia
                    if length(time_data) > max_points
                        time_data = time_data(end-max_points+1:end);
                        y_data = y_data(end-max_points+1:end);
                        ye_data = ye_data(end-max_points+1:end);
                    end
                    
                    % Actualiza el gráfico - ACTUALIZAR AMBAS LÍNEAS
                    set(h_y, 'XData', time_data, 'YData', y_data);
                    set(h_ye, 'XData', time_data, 'YData', ye_data);
                    
                    updatePlotSafely(h_y, h_ye, time_data, y_data, ye_data);
                    
                    drawnow;

                end
                
            catch ME
                fprintf('Error procesando datos: %s\n', ME.message);
            end
        end
    end
    
   
end


function updatePlotSafely(h_y, h_ye, time_data, y_data, ye_data)
    try
        % Actualizar datos de las líneas
        set(h_y, 'XData', time_data, 'YData', y_data);
        set(h_ye, 'XData', time_data, 'YData', ye_data);
        
        % Ajustar límites del eje X
        if ~isempty(time_data) && length(time_data) >= 2
            x_min = min(time_data);
            x_max = max(time_data);
            
            % Validar que los límites sean válidos
            if ~isnan(x_min) && ~isnan(x_max) && x_max > x_min
                xlim([x_min, x_max]);
            end
        end
        
        % Ajustar límites del eje Y con validación robusta
        if ~isempty(y_data) && ~isempty(ye_data)
            % Combinar ambos conjuntos de datos
            all_y_data = [y_data, ye_data];
            y_min = min(all_y_data);
            y_max = max(all_y_data);
            
            % Validar y ajustar límites
            if ~isnan(y_min) && ~isnan(y_max) && y_max > y_min
                y_margin = (y_max - y_min) * 0.1;
                y_lim_min = y_min - y_margin;
                y_lim_max = y_max + y_margin;
                
                % Asegurar que los límites sean válidos
                if ~isnan(y_lim_min) && ~isnan(y_lim_max) && y_lim_max > y_lim_min
                    ylim([y_lim_min, y_lim_max]);
                end
            else
                % Usar límites por defecto si los datos no son válidos
                ylim([0, 2000]);
            end
        end
        
    catch ME
        fprintf('Error actualizando gráfico: %s\n', ME.message);
        % Reestablecer límites por defecto en caso de error
        try
            if ~isempty(time_data)
                xlim([min(time_data), max(time_data)]);
            end
            ylim([0, 2000]);
        catch
            % Si todo falla, usar límites muy genéricos
            xlim([0, 100]);
            ylim([0, 2000]);
        end
    end
end