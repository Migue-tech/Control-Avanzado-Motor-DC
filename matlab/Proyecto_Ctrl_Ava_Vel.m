%% Este metodo es la identificacion en linea
%--- Identificacion del Sistema---
n = 2; 
theta_hat = zeros(2*n, 1);
P = 1000 * eye(2*n);
y_buf = zeros(n, 1);
u_buf = zeros(n, 1);

% Cargar el sistema difuso desde el archivo .fis
fuzzy_controller = readfis('Proyect_Ctrl_Ava_vel.fis'); % Ajusta el nombre del archivo

% Variables para el control difuso
ref = 1000; % Referencia deseada (RPM)
error_pas = 0;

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
                    K = (P * phi) / (1 + phi' * P * phi );
                    theta_hat = theta_hat + K * e;
                    P = P - K * phi' * P;
                    
                    % Actualizar buffers
                    y_buf = [y; y_buf(1:end-1)];
                    u_buf = [u; u_buf(1:end-1)];
                    
                    ye = phi' * theta_hat;
                    
                    % 3. Señal de Error
                    error = ref - ye;

                    % Calcular derivada del error (solo si hay datos anteriores)
                    if error_pas == 0
                        delta_error = 0;
                    else
                        delta_error = error - error_pas;
                    end

                    % Aplicar controlador difuso
                    u_control = evalfis(fuzzy_controller, [error, delta_error]);
                
                    % Saturar señal de control
                    u_control = max(min(u_control, 255), 0);

                    % 4. Enviar señal de control
                    comando = sprintf('%d\n', round(u_control));
                    writeline(arduino, comando);
                    %disp(round(u_control))
                    error_pas = error;
                    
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