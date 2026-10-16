% Proyecto DSP - Procesamiento de audio en ESP32-S3
clear; close all; clc;

%% 1. Parametros generales del sistema
fs = 16000;              % Frecuencia de muestreo (16 kHz para audio en el ESP32)
nyquist = fs / 2;        % Limite de Nyquist (8 kHz)
duracion = 0.5;          % Duracion en segundos
t = (0:1/fs:duracion-1/fs)'; 

fprintf('=== ETAPA 1: VALIDACION DSP ===\n');
fprintf('Fs: %d Hz | Limite Nyquist: %d Hz\n\n', fs, nyquist);

%% TAREA 3: Demostracion de Muestreo y Aliasing
% Para simular la senal continua usamos una tasa de muestreo muy alta
fs_analog = 200000;
t_analog = (0:1/fs_analog:0.004)'; % Ventana de 4 ms para ver bien los ciclos

% Tono 1: Por debajo de Nyquist (f1 = 2 kHz < 8 kHz)
f1 = 2000;
x1_cont = cos(2*pi*f1*t_analog);

% Tono 2: Por encima de Nyquist (f2 = 14 kHz > 8 kHz)
% Frecuencia aparente esperada por aliasing: |14000 - 16000| = 2000 Hz
f2 = 14000;
x2_cont = cos(2*pi*f2*t_analog);
f_aliasing = abs(f2 - fs);

% Muestreo a la frecuencia real del microcontrolador (fs = 16 kHz)
t_muestras = (0:1/fs:0.004)';
x1_muestreado = cos(2*pi*f1*t_muestras);
x2_muestreado = cos(2*pi*f2*t_muestras);

% Graficos de aliasing
figure('Name', 'Tarea 3 - Aliasing');
subplot(2,1,1);
plot(t_analog*1000, x1_cont, 'b', 'LineWidth', 1.2); hold on;
stem(t_muestras*1000, x1_muestreado, 'r', 'filled');
title(sprintf('Tono bajo Nyquist: f = %d Hz (Sin aliasing)', f1));
xlabel('Tiempo [ms]'); ylabel('Amplitud');
legend('Senal continua', 'Muestras a 16 kHz');
grid on;

subplot(2,1,2);
plot(t_analog*1000, x2_cont, 'Color', [0.6 0.6 0.6], 'LineWidth', 1); hold on;
stem(t_muestras*1000, x2_muestreado, 'r', 'filled');
% Curva aparente reconstruida
plot(t_analog*1000, cos(2*pi*f_aliasing*t_analog), 'b--', 'LineWidth', 1.5);
title(sprintf('Tono sobre Nyquist: f = %d Hz -> Frecuencia aparente = %d Hz (Aliasing)', f2, f_aliasing));
xlabel('Tiempo [ms]'); ylabel('Amplitud');
legend('Senal original 14 kHz', 'Muestras a 16 kHz', 'Senal aparente (2 kHz)');
grid on;

fprintf('Tarea 3 lista: El tono de %d Hz se refleja en %d Hz tras el muestreo.\n', f2, f_aliasing);

%% TAREA 4: Respuesta al Impulso h[n] de un Sistema con Eco
% Modelo de eco: y[n] = x[n] + alfa*x[n-D] + (alfa^2)*x[n-2D]
retardo_ms = 40;                 % Retardo de 40 ms
D = round((retardo_ms / 1000) * fs); % Retardo en numero de muestras
alfa = 0.6;                      % Atenuacion del eco

% Vector h[n]
largo_h = 2 * D + 1;
h = zeros(largo_h, 1);
h(1) = 1.0;            % Sonido directo en n = 0
h(D + 1) = alfa;       % Primer eco en n = D
h(2*D + 1) = alfa^2;   % Segundo eco en n = 2D

% Grafico de h[n]
n = 0:(largo_h - 1);
t_h = (n / fs) * 1000; % Tiempo en milisegundos

figure('Name', 'Tarea 4 - Respuesta al Impulso');
stem(t_h, h, 'b', 'filled', 'LineWidth', 1.5);
title(sprintf('Respuesta al impulso h[n] (Retardo = %d ms, D = %d muestras, alfa = %.2f)', retardo_ms, D, alfa));
xlabel('Tiempo [ms]'); ylabel('h[n]');
grid on;
ylim([-0.1 1.2]);

fprintf('Tarea 4 lista: h[n] modelada con retardo de %d muestras (%.1f ms).\n', D, retardo_ms);

%% TAREA 5: Efecto de Retardo/Eco Mediante Convolucion
% Senal de prueba sintetica (pulso senoidal amortiguado para notar el eco)
f_tono = 440; % 440 Hz (Nota La)
dur_pulso = 0.06; % 60 ms
t_pulso = (0:1/fs:dur_pulso)';
pulso = sin(2*pi*f_tono*t_pulso) .* exp(-40*t_pulso);

% Insertamos el pulso al inicio de una senal vacia
x_entrada = zeros(round(0.6 * fs), 1);
x_entrada(1:length(pulso)) = pulso;

% Aplicamos el efecto usando convolucion discreta: y[n] = (x * h)[n]
y_salida = conv(x_entrada, h);

% Graficos comparativos
figure('Name', 'Tarea 5 - Convolucion y Eco');
subplot(2,1,1);
plot((0:length(x_entrada)-1)/fs*1000, x_entrada, 'b');
title('Senal de Entrada x[n]');
xlabel('Tiempo [ms]'); ylabel('Amplitud');
grid on;

subplot(2,1,2);
plot((0:length(y_salida)-1)/fs*1000, y_salida, 'r');
title('Senal de Salida con Eco y[n] = x[n] * h[n]');
xlabel('Tiempo [ms]'); ylabel('Amplitud');
grid on;

% Guardamos el audio por si queremos incluirlo en el video
audiowrite('audio_prueba_eco.wav', y_salida / max(abs(y_salida)), fs);
fprintf('Tarea 5 lista: Convolucion calculada y guardada como "audio_prueba_eco.wav".\n');

%% TAREA 6: Verificacion de Linealidad (Principio de Superposicion)
% Un sistema es lineal si T{a*x1 + b*x2} = a*T{x1} + b*T{x2}

% Senales de entrada de prueba
t_lin = (0:1/fs:0.2)'; % 200 ms
x1 = sin(2*pi*300*t_lin);
x2 = sin(2*pi*700*t_lin);

% Escalares arbitrarios
a = 1.4;
b = -0.7;

% Camino 1: Convolucionar por separado y luego combinar
% y_sep = a*(x1 * h) + b*(x2 * h)
y1 = conv(x1, h);
y2 = conv(x2, h);
y_separado = a * y1 + b * y2;

% Camino 2: Combinar las entradas primero y luego convolucionar
% y_comb = (a*x1 + b*x2) * h
x_comb = a * x1 + b * x2;
y_combinado = conv(x_comb, h);

% Calculo de la diferencia entre ambos caminos
error_linealidad = y_combinado - y_separado;
error_maximo = max(abs(error_linealidad));

fprintf('Tarea 6 lista: Error maximo entre ambos metodos = %e\n', error_maximo);

if error_maximo < 1e-12
    fprintf('-> Se verifica la linealidad (superposicion y homogeneidad cumplidas).\n');
else
    fprintf('-> Error numerico fuera de tolerancia.\n');
end

% Grafico del error residual
figure('Name', 'Tarea 6 - Verificacion de Linealidad');
subplot(2,1,1);
plot(y_separado(1:1500), 'b', 'LineWidth', 1.2); hold on;
plot(y_combinado(1:1500), 'r--', 'LineWidth', 1);
title('Comparacion: a\cdotT\{x_1\} + b\cdotT\{x_2\} vs T\{a\cdotx_1 + b\cdotx_2\}');
xlabel('Muestras'); ylabel('Amplitud');
legend('Camino 1 (Separado)', 'Camino 2 (Combinado)');
grid on;

subplot(2,1,2);
plot(error_linealidad(1:1500), 'k');
title(sprintf('Error residual de linealidad (Max: %.2e)', error_maximo));
xlabel('Muestras'); ylabel('Diferencia');
grid on;