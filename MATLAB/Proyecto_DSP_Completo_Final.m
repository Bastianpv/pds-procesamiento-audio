clear; clc; close all;

%  PARAMETROS GLOBALES DEL SISTEMA DE AUDIO (COMUNES A TODAS LAS ETAPAS)
Fs        = 16000;          % Frecuencia de muestreo [Hz]
F_nyquist = Fs / 2;         % Frecuencia de Nyquist = 8000 Hz
bits_adc  = 16;             % Profundidad de cuantizacion [bits]
sqnr_dB   = 6.02 * bits_adc + 1.76; % Relacion senal/ruido de cuantizacion teorica
N_fft     = 1024;           % Puntos de la FFT (potencia de 2)
delta_f   = Fs / N_fft;     % Resolucion en frecuencia = 15.625 Hz
T_bloque  = N_fft / Fs;     % Duracion temporal de cada bloque = 64 ms

n_fft = 0:(N_fft - 1);
t_fft = n_fft / Fs;
f_eje = (0:(N_fft/2 - 1)) * delta_f;

fprintf('==========================================================================\n');
fprintf('     PROYECTO DSP ESP32-S3 - VALIDACION COMPLETA EN MATLAB (ETAPAS 1-3)   \n');
fprintf('==========================================================================\n');
fprintf('Fs = %d Hz | Nyquist = %d Hz | %d bits (SQNR = %.1f dB)\n', ...
        Fs, F_nyquist, bits_adc, sqnr_dB);
fprintf('Bloque FFT: N = %d puntos | Delta_f = %.3f Hz | T_bloque = %.1f ms\n\n', ...
        N_fft, delta_f, T_bloque * 1000);

%  ETAPA 1: MUESTREO, ALIASING Y SISTEMAS LINEALES INVARIANTES EN EL TIEMPO
fprintf('--- ETAPA 1: MUESTREO, ALIASING Y SISTEMAS LTI ---------------------------\n');

% 1.1 Demostracion de Muestreo y Aliasing (Tonos bajo y sobre Fs/2)
Fs_cont = 160000;                      % Sobremuestreo 10x para simular tiempo continuo
T_alias = 0.002;                       % Ventana temporal de 2 ms
t_c     = 0:(1/Fs_cont):T_alias;       % Eje continuo aproximado
t_d     = 0:(1/Fs):T_alias;            % Instantes de muestreo real (Fs = 16 kHz)

f_bajo  = 2000;                        % Tono valido (< Fs/2 = 8000 Hz)
f_sobre = 12000;                       % Tono sobre Nyquist (> Fs/2 = 8000 Hz)
f_alias = abs(f_sobre - Fs);           % Frecuencia aparente por aliasing = 4000 Hz

x_bajo_c  = cos(2 * pi * f_bajo * t_c);
x_bajo_d  = cos(2 * pi * f_bajo * t_d);

x_sobre_c = cos(2 * pi * f_sobre * t_c);
x_sobre_d = cos(2 * pi * f_sobre * t_d);
x_alias_c = cos(2 * pi * f_alias * t_c);

% Evidencia espectral sobre N_fft muestras
X_bajo_f  = abs(fft(cos(2 * pi * f_bajo * t_fft))) / (N_fft / 2);
X_sobre_f = abs(fft(cos(2 * pi * f_sobre * t_fft))) / (N_fft / 2);
[~, idx_al] = max(X_sobre_f(1:N_fft/2));

fprintf('[E1 - Aliasing] Tono valido: %d Hz | Tono sobre Nyquist: %d Hz -> Plegado a %.1f Hz\n', ...
        f_bajo, f_sobre, f_eje(idx_al));

figure('Name', 'Etapa 1 - Figura 1: Muestreo y Aliasing', 'Color', 'w', ...
       'Position', [40, 60, 1080, 580]);

subplot(2, 2, 1);
plot(t_c * 1000, x_bajo_c, 'b-', 'LineWidth', 1.2); hold on;
stem(t_d * 1000, x_bajo_d, 'r', 'filled', 'LineWidth', 1.1);
grid on; ylim([-1.25 1.25]);
xlabel('Tiempo [ms]'); ylabel('Amplitud');
title(sprintf('Sin Aliasing: f = %d Hz < Fs/2 (%d Hz)', f_bajo, F_nyquist));
legend('Senal continua', 'Muestras (Fs = 16 kHz)', 'Location', 'northeast');

subplot(2, 2, 2);
plot(t_c * 1000, x_sobre_c, 'Color', [0.7 0.7 0.7], 'LineWidth', 1.0); hold on;
plot(t_c * 1000, x_alias_c, 'b--', 'LineWidth', 1.5);
stem(t_d * 1000, x_sobre_d, 'r', 'filled', 'LineWidth', 1.1);
grid on; ylim([-1.25 1.25]);
xlabel('Tiempo [ms]'); ylabel('Amplitud');
title(sprintf('Con Aliasing: f = %d Hz > Fs/2 -> Alias en %d Hz', f_sobre, f_alias));
legend('Original 12 kHz', 'Alias reconstruido 4 kHz', 'Muestras (16 kHz)', 'Location', 'northeast');

subplot(2, 1, 2);
plot(f_eje, X_bajo_f(1:N_fft/2), 'b-', 'LineWidth', 1.6); hold on;
plot(f_eje, X_sobre_f(1:N_fft/2), 'r--', 'LineWidth', 1.6);
grid on; xlim([0 F_nyquist]); ylim([0 1.1]);
xlabel('Frecuencia [Hz]'); ylabel('Magnitud Lineal');
title('Evidencia Espectral del Aliasing (Banda Base [0, Fs/2])');
legend(sprintf('Tono %d Hz (correcto en %d Hz)', f_bajo, f_bajo), ...
       sprintf('Tono %d Hz (plegado a %.0f Hz)', f_sobre, f_eje(idx_al)), ...
       'Location', 'northeast');

% 1.2 Modelacion de Efecto Eco (Sistema LTI), h[n], H(z) y Convolucion
% Modelo FIR de eco de 2 repeticiones:
%   y[n] = x[n] + alpha * x[n - D] + alpha^2 * x[n - 2D]
%   H(z) = 1 + alpha * z^(-D) + alpha^2 * z^(-2D)
retardo_ms = 50;                              % Retardo ajustable [ms]
D_eco      = round((retardo_ms / 1000) * Fs); % D = 800 muestras
alpha_eco  = 0.6;                             % Factor de atenuacion por repeticion

h_eco = zeros(1, 2 * D_eco + 1);
h_eco(1)           = 1.0;                     % Senal directa delta[n]
h_eco(D_eco + 1)   = alpha_eco;               % 1er eco en n = D
h_eco(2*D_eco + 1) = alpha_eco^2;             % 2do eco en n = 2D
t_h_ms = (0:(length(h_eco) - 1)) / Fs * 1000;

% Respuesta en frecuencia |H(f)| del sistema de eco (filtro peine / comb)
[H_eco, f_eco, ~] = calcular_respuesta_frecuencia(h_eco, 1, 2048, Fs);

% Pulso de audio corto (15 ms) para visualizar las repeticiones del eco
L_pulso  = round(0.015 * Fs);
t_pulso  = (0:(L_pulso - 1)) / Fs;
w_p      = 0.5 * (1 - cos(2 * pi * (0:(L_pulso - 1)) / (L_pulso - 1)));
x_in_eco = zeros(1, round(0.18 * Fs));
x_in_eco(1:L_pulso) = w_p .* cos(2 * pi * 600 * t_pulso);

% Aplicacion del efecto mediante convolucion discreta y[n] = (x * h)[n]
y_out_eco = conv(x_in_eco, h_eco);
y_out_eco = y_out_eco(1:length(x_in_eco));
t_eco_ms  = (0:(length(x_in_eco) - 1)) / Fs * 1000;

fprintf('[E1 - Eco LTI] H(z) = 1 + %.2f*z^(-%d) + %.2f*z^(-%d) (Retardo = %d ms)\n', ...
        alpha_eco, D_eco, alpha_eco^2, 2 * D_eco, retardo_ms);

figure('Name', 'Etapa 1 - Figura 2: Respuesta al Impulso h[n] y Efecto Eco', ...
       'Color', 'w', 'Position', [70, 80, 1080, 620]);

subplot(3, 1, 1);
stem(t_h_ms, h_eco, 'b', 'filled', 'LineWidth', 1.3, 'MarkerSize', 5);
grid on; xlim([-5 110]); ylim([0 1.15]);
xlabel('Tiempo [ms]'); ylabel('h[n]');
title(sprintf('Respuesta al Impulso h[n] del Efecto Eco (D = %d muestras = %d ms, alpha = %.1f)', ...
      D_eco, retardo_ms, alpha_eco));

subplot(3, 1, 2);
plot(f_eco, abs(H_eco), 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
grid on; xlim([0 500]);
xlabel('Frecuencia [Hz]'); ylabel('|H(f)|');
title('Magnitud de la Funcion de Transferencia |H(f)| (Efecto Filtro Peine en 0-500 Hz)');

subplot(3, 1, 3);
plot(t_eco_ms, x_in_eco, 'b-', 'LineWidth', 1.3); hold on;
plot(t_eco_ms, y_out_eco, 'r--', 'LineWidth', 1.2);
grid on; xlim([0 180]); ylim([-1.1 1.1]);
xlabel('Tiempo [ms]'); ylabel('Amplitud');
title('Efecto Eco mediante Convolucion: y[n] = x[n] * h[n]');
legend('Entrada original x[n]', 'Salida con eco y[n]', 'Location', 'northeast');

% 1.3 Prueba Experimental de Linealidad (Aditividad y Homogeneidad)
% Verifica: T{a*x1[n] + b*x2[n]} == a*T{x1[n]} + b*T{x2[n]}
a_lin = 1.5;
b_lin = -0.8;

x1 = zeros(1, round(0.18 * Fs));
x2 = zeros(1, round(0.18 * Fs));
x1(1:L_pulso) = w_p .* cos(2 * pi * 500 * t_pulso);
desp = round(0.010 * Fs);
x2(desp + (1:L_pulso)) = w_p .* sin(2 * pi * 1200 * t_pulso);

y1 = conv(x1, h_eco);
y2 = conv(x2, h_eco);

y_comb_salidas = a_lin * y1 + b_lin * y2;              % a*T{x1} + b*T{x2}
y_sistema_suma = conv(a_lin * x1 + b_lin * x2, h_eco); % T{a*x1 + b*x2}

err_linealidad = abs(y_sistema_suma - y_comb_salidas);
err_lin_max    = max(err_linealidad);
t_lin_ms       = (0:(length(y_sistema_suma) - 1)) / Fs * 1000;

fprintf('[E1 - Linealidad] Error max |T{a*x1+b*x2} - (a*T{x1}+b*T{x2})| = %.2e (LTI verificado)\n\n', ...
        err_lin_max);

figure('Name', 'Etapa 1 - Figura 3: Verificacion de Linealidad (Superposicion)', ...
       'Color', 'w', 'Position', [100, 100, 1080, 560]);

subplot(2, 1, 1);
plot(t_lin_ms, y_sistema_suma, 'b-', 'LineWidth', 1.6); hold on;
plot(t_lin_ms, y_comb_salidas, 'r--', 'LineWidth', 1.4);
grid on; xlim([0 180]);
xlabel('Tiempo [ms]'); ylabel('Amplitud');
title(sprintf('Prueba de Superposicion (a = %.1f, b = %.1f)', a_lin, b_lin));
legend('T\{a*x_1[n] + b*x_2[n]\}', 'a*T\{x_1[n]\} + b*T\{x_2[n]\}', 'Location', 'northeast');

subplot(2, 1, 2);
plot(t_lin_ms, err_linealidad, 'k-', 'LineWidth', 1.2);
grid on; xlim([0 180]);
xlabel('Tiempo [ms]'); ylabel('Error Absoluto');
title(sprintf('Error Residual de Linealidad (Max = %.2e -> Precision de Maquina)', err_lin_max));


%  ETAPA 2: FFT, VENTANEO, STFT, SENAL NO ESTACIONARIA Y DETECTOR DE NOTAS
fprintf('--- ETAPA 2: ANALISIS ESPECTRAL (FFT, VENTANAS, STFT Y DETECTOR) ---------\n');

% 2.1 Validacion FFT ESP32 vs Referencia MATLAB (Tareas 1, 2 y 3)
f_prueba = 1000; % Tono puro de 1000 Hz (Bin k = 64 exacto)
x_ref    = cos(2 * pi * f_prueba * t_fft);

% Emulacion del pipeline numerico del ESP32-S3: cuantizacion 16 bits + float32 (esp-dsp)
x_esp32  = single(round(x_ref * 32767) / 32767);
X_ref    = abs(fft(x_ref)) / (N_fft / 2);
X_ref    = X_ref(1:N_fft/2);
X_esp32  = double(abs(fft(x_esp32))) / (N_fft / 2);
X_esp32  = X_esp32(1:N_fft/2);

[mag_pico, idx_pico] = max(X_esp32);
f_pico      = f_eje(idx_pico);
err_fft_abs = abs(X_ref - X_esp32);
err_fft_max = max(err_fft_abs);

fprintf('[E2 - Validacion FFT] Tono %d Hz | Pico = %.1f Hz | Error max = %.2e\n', ...
        f_prueba, f_pico, err_fft_max);

figure('Name', 'Etapa 2 - Figura 4: Validacion FFT (ESP32 vs MATLAB)', ...
       'Color', 'w', 'Position', [130, 110, 1080, 560]);

subplot(2, 1, 1);
plot(f_eje, X_ref, 'b-', 'LineWidth', 1.6); hold on;
plot(f_eje, X_esp32, 'r--', 'LineWidth', 1.5);
plot(f_pico, mag_pico, 'go', 'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'k', 'MarkerSize', 7);
grid on; xlim([0 4000]); ylim([0 1.05]);
xlabel('Frecuencia [Hz]'); ylabel('Magnitud Lineal');
title(sprintf('Analizador de Espectro y Validacion FFT (Tono de %d Hz, Pico en %.1f Hz)', ...
      f_prueba, f_pico));
legend('Referencia MATLAB (double)', 'Salida ESP32 (esp-dsp float32)', ...
       'Pico detectado', 'Location', 'northeast');

subplot(2, 1, 2);
plot(f_eje, err_fft_abs, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.4);
grid on; xlim([0 4000]);
xlabel('Frecuencia [Hz]'); ylabel('Diferencia');
title(sprintf('Error Absoluto entre Espectro ESP32 y Referencia MATLAB (Max = %.2e)', err_fft_max));

% 2.2 Comparacion de Ventanas sobre la Misma Senal (Tarea 4)
w_rect = ones(1, N_fft);
w_hann = 0.5 * (1 - cos(2 * pi * n_fft / (N_fft - 1)));
w_hamm = 0.54 - 0.46 * cos(2 * pi * n_fft / (N_fft - 1));

% Frecuencia entre bins (64.5 * 15.625 = 1007.8125 Hz) para evidenciar leakage
f_leak = 64.5 * delta_f;
x_leak = cos(2 * pi * f_leak * t_fft);

M_rect = abs(fft(x_leak .* w_rect)); M_rect = M_rect(1:N_fft/2);
M_hann = abs(fft(x_leak .* w_hann)); M_hann = M_hann(1:N_fft/2);
M_hamm = abs(fft(x_leak .* w_hamm)); M_hamm = M_hamm(1:N_fft/2);

M_rect_dB = 20 * log10(M_rect / max(M_rect) + 1e-12);
M_hann_dB = 20 * log10(M_hann / max(M_hann) + 1e-12);
M_hamm_dB = 20 * log10(M_hamm / max(M_hamm) + 1e-12);

[~, idx_lat] = min(abs(f_eje - 1156.25));
fprintf('[E2 - Ventanas] Fuga lateral en 1156 Hz -> Rect: %.1f dB | Hann: %.1f dB | Hamm: %.1f dB\n', ...
        M_rect_dB(idx_lat), M_hann_dB(idx_lat), M_hamm_dB(idx_lat));

figure('Name', 'Etapa 2 - Figura 5: Comparacion de Ventanas', ...
       'Color', 'w', 'Position', [160, 120, 1080, 560]);

subplot(2, 1, 1);
plot(n_fft, w_rect, 'k--', 'LineWidth', 1.4); hold on;
plot(n_fft, w_hann, 'b-',  'LineWidth', 1.5);
plot(n_fft, w_hamm, 'r-',  'LineWidth', 1.5);
grid on; xlim([0 1100]); ylim([0 1.1]);
xlabel('Muestras [n]'); ylabel('Amplitud');
title(sprintf('Ventanas en el Dominio del Tiempo (N = %d)', N_fft));
legend('Rectangular', 'Hann', 'Hamming', 'Location', 'northeast');

subplot(2, 1, 2);
plot(f_eje, M_rect_dB, 'k--', 'LineWidth', 1.4); hold on;
plot(f_eje, M_hann_dB, 'b-',  'LineWidth', 1.5);
plot(f_eje, M_hamm_dB, 'r-',  'LineWidth', 1.5);
grid on; xlim([600 1400]); ylim([-80 5]);
xlabel('Frecuencia [Hz]'); ylabel('Magnitud [dB]');
title(sprintf('Reduccion de Fuga Espectral (Leakage) para f = %.2f Hz', f_leak));
legend('Rectangular (Alta fuga lateral)', 'Hann (Caida rapida)', ...
       'Hamming (Menor primer lobulo)', 'Location', 'northeast');

% 2.3 STFT con Solapamiento (Hop) y Espectrograma de un Chirp (Tarea 5)
N_stft = 512;
hop    = 256; % 50% de solapamiento
w_stft = 0.5 * (1 - cos(2 * pi * (0:(N_stft - 1)) / (N_stft - 1)));

T_chirp  = 1.0;
t_chirp  = (0:(Fs * T_chirp - 1)) / Fs;
f0_chirp = 400;
f1_chirp = 6000;
k_chirp  = (f1_chirp - f0_chirp) / T_chirp;
x_chirp  = cos(2 * pi * (f0_chirp * t_chirp + 0.5 * k_chirp * t_chirp.^2));

[S_chirp_dB, f_stft, t_stft] = calcular_stft(x_chirp, Fs, N_stft, hop, w_stft);

fprintf('[E2 - STFT Chirp] %d Hz -> %d Hz | N_stft = %d | Hop = %d | Cuadros = %d\n', ...
        f0_chirp, f1_chirp, N_stft, hop, length(t_stft));

figure('Name', 'Etapa 2 - Figura 6: Espectrograma STFT (Chirp)', ...
       'Color', 'w', 'Position', [190, 130, 1080, 540]);
imagesc(t_stft, f_stft, S_chirp_dB);
axis xy; colormap(jet); colorbar;
set(gca, 'CLim', [-60 0]); ylim([0 F_nyquist]);
xlabel('Tiempo [s]'); ylabel('Frecuencia [Hz]');
title(sprintf('Espectrograma (STFT) de un Barrido Lineal (Chirp: %d Hz a %d Hz)', ...
      f0_chirp, f1_chirp));

% 2.4 Analisis de Senal No Estacionaria (Tarea 6)
notas_ne = [523.25, 659.25, 783.99, 1046.50]; % Do5, Mi5, Sol5, Do6
T_seg    = 0.25;
M_seg    = round(Fs * T_seg);
t_seg    = (0:(M_seg - 1)) / Fs;
x_no_est = zeros(1, M_seg * length(notas_ne));

for i = 1:length(notas_ne)
    f_fund = notas_ne(i);
    seg    = cos(2 * pi * f_fund * t_seg) + 0.4 * cos(2 * pi * (2 * f_fund) * t_seg);
    x_no_est((i - 1) * M_seg + (1:M_seg)) = seg;
end

t_no_est = (0:(length(x_no_est) - 1)) / Fs;
[S_ne_dB, f_stft_ne, t_stft_ne] = calcular_stft(x_no_est, Fs, N_stft, hop, w_stft);

figure('Name', 'Etapa 2 - Figura 7: Senal No Estacionaria', ...
       'Color', 'w', 'Position', [220, 140, 1080, 560]);

subplot(2, 1, 1);
plot(t_no_est, x_no_est, 'b-');
grid on; xlim([0 1]); ylim([-1.2 1.5]);
xlabel('Tiempo [s]'); ylabel('Amplitud');
title('Senal No Estacionaria en el Tiempo (4 Notas Musicales Sucesivas)');

subplot(2, 1, 2);
imagesc(t_stft_ne, f_stft_ne, S_ne_dB);
axis xy; colormap(jet); colorbar;
set(gca, 'CLim', [-55 0]); ylim([0 3000]);
xlabel('Tiempo [s]'); ylabel('Frecuencia [Hz]');
title('Evolucion Espectral en el Tiempo (Fundamental y 2do Armonico cada 0.25 s)');

% 2.5 Aplicacion: Detector de Notas Musicales (Tarea 7)
nombres_notas   = {'Do4 (C4)', 'Re4 (D4)', 'Mi4 (E4)', 'Fa4 (F4)', ...
                   'Sol4 (G4)', 'La4 (A4)', 'Si4 (B4)'};
frec_reales     = [261.63, 293.66, 329.63, 349.23, 392.00, 440.00, 493.88];
num_notas       = length(frec_reales);
frec_detectadas = zeros(1, num_notas);
aciertos        = 0;

for i = 1:num_notas
    x_nota = cos(2 * pi * frec_reales(i) * t_fft) .* w_hann;
    X_nota = abs(fft(x_nota));
    [~, idx_max] = max(X_nota(1:N_fft/2));
    f_det = f_eje(idx_max);
    frec_detectadas(i) = f_det;

    [~, idx_clas] = min(abs(frec_reales - f_det));
    if idx_clas == i
        aciertos = aciertos + 1;
    end
end
exactitud_notas = (aciertos / num_notas) * 100;

fprintf('[E2 - Detector Notas] Exactitud reportada = %.1f%% (%d/%d notas Do4-Si4)\n\n', ...
        exactitud_notas, aciertos, num_notas);

figure('Name', 'Etapa 2 - Figura 8: Detector de Notas Musicales', ...
       'Color', 'w', 'Position', [250, 150, 1080, 500]);
b_bar = bar(1:num_notas, [frec_reales(:), frec_detectadas(:)]);
b_bar(1).FaceColor = [0.00 0.45 0.74];
b_bar(2).FaceColor = [0.85 0.33 0.10];
grid on; ylim([0 520]);
set(gca, 'XTick', 1:num_notas, 'XTickLabel', nombres_notas);
ylabel('Frecuencia [Hz]');
title(sprintf('Desempeno del Detector de Tonos (Exactitud = %.1f%%, Resolucion = %.2f Hz)', ...
      exactitud_notas, delta_f));
legend('Frecuencia Real de la Nota', 'Frecuencia Pico Detectada (FFT)', 'Location', 'northeast');


%  ETAPA 3: DISENO DE FILTROS DIGITALES FIR E IIR, COMPARACION E INTEGRACION
fprintf('--- ETAPA 3: FILTROS DIGITALES FIR E IIR E INTEGRACION -------------------\n');

% 3.1 Tabla de Especificaciones del Filtro Objetivo (Tarea 1)
% Filtro Pasa-Bajos para preservar voz/notas fundamentales (< 1.5 kHz)
% y suprimir ruido/interferencias de alta frecuencia (> 3.5 kHz).
fp_spec = 1500;                    % Borde de banda de paso [Hz]
fs_spec = 3500;                    % Inicio de banda de rechazo [Hz]
Rp_spec = 1.0;                     % Rizado/atenuacion maxima en banda de paso [dB]
As_spec = 40.0;                    % Atenuacion minima en banda de rechazo [dB]
fc_fir  = (fp_spec + fs_spec) / 2; % Frecuencia de corte nominal FIR = 2500 Hz

fprintf('[E3 - Especificaciones Filtro Pasa-Bajos]\n');
fprintf('  Tipo: Pasa-Bajos | Fs = %d Hz | fp = %d Hz | fs = %d Hz | Rp <= %.1f dB | As >= %.1f dB\n\n', ...
        Fs, fp_spec, fs_spec, Rp_spec, As_spec);

% 3.2 Diseno de Filtro FIR por Ventana Hamming (Tarea 2)
% Orden par M = 36 (37 coeficientes, Tipo I -> fase lineal exacta, retardo = M/2 = 18 muestras)
M_fir  = 36;
n_fir  = 0:M_fir;
wc_fir = 2 * pi * fc_fir / Fs;

m_desp  = n_fir - M_fir / 2;
h_ideal = zeros(1, M_fir + 1);
for i = 1:(M_fir + 1)
    if m_desp(i) == 0
        h_ideal(i) = wc_fir / pi;
    else
        h_ideal(i) = sin(wc_fir * m_desp(i)) / (pi * m_desp(i));
    end
end
w_hamm_fir = 0.54 - 0.46 * cos(2 * pi * n_fir / M_fir);
b_fir      = h_ideal .* w_hamm_fir;
b_fir      = b_fir / sum(b_fir); % Normalizacion de ganancia unitaria en DC
a_fir      = 1;

[H_fir, f_filt, tau_fir] = calcular_respuesta_frecuencia(b_fir, a_fir, 2048, Fs);
H_fir_dB = 20 * log10(abs(H_fir) + 1e-12);
fase_fir = unwrap(angle(H_fir));

[~, idx_fp] = min(abs(f_filt - fp_spec));
[~, idx_fs] = min(abs(f_filt - fs_spec));
aten_fp_fir = -H_fir_dB(idx_fp);
aten_fs_fir = -max(H_fir_dB(idx_fs:end));

figure('Name', 'Etapa 3 - Figura 9: Diseno de Filtro FIR (Ventana Hamming)', ...
       'Color', 'w', 'Position', [60, 70, 1080, 620]);

subplot(3, 1, 1);
stem(n_fir, b_fir, 'b', 'filled', 'LineWidth', 1.2, 'MarkerSize', 4);
grid on; xlim([0 M_fir]);
xlabel('Indice n'); ylabel('h_{FIR}[n]');
title(sprintf('Coeficientes Simetricos del Filtro FIR (Orden M = %d, %d taps, Ventana Hamming)', ...
      M_fir, M_fir + 1));

subplot(3, 1, 2);
plot(f_filt, H_fir_dB, 'b-', 'LineWidth', 1.6); hold on;
plot([0 fp_spec fp_spec], [-Rp_spec -Rp_spec -80], 'r--', 'LineWidth', 1.1);
plot([fs_spec fs_spec F_nyquist], [0 -As_spec -As_spec], 'r--', 'LineWidth', 1.1);
grid on; xlim([0 F_nyquist]); ylim([-80 5]);
xlabel('Frecuencia [Hz]'); ylabel('Magnitud [dB]');
title(sprintf('Respuesta en Magnitud |H_{FIR}(f)| (Aten. en fp=%.2f dB | Min. en fs=%.1f dB)', ...
      aten_fp_fir, aten_fs_fir));
legend('|H_{FIR}(f)|', 'Mascara de especificaciones', 'Location', 'southwest');

subplot(3, 1, 3);
plot(f_filt, fase_fir, 'b-', 'LineWidth', 1.5);
grid on; xlim([0 fp_spec]);
xlabel('Frecuencia [Hz]'); ylabel('Fase [rad]');
title(sprintf('Verificacion de Fase Lineal en Banda de Paso (Retardo Constante = %.1f muestras = %.3f ms)', ...
      M_fir / 2, (M_fir / 2) / Fs * 1000));

% 3.3 Diseno de Filtro IIR Butterworth por Transformada Bilineal (Tarea 3)
[b_iir, a_iir, N_iir, polos_iir, ceros_iir, fc_iir] = ...
    disenar_butterworth_bilineal(Fs, fp_spec, fs_spec, Rp_spec, As_spec);

[H_iir, ~, tau_iir] = calcular_respuesta_frecuencia(b_iir, a_iir, 2048, Fs);
H_iir_dB = 20 * log10(abs(H_iir) + 1e-12);
fase_iir = unwrap(angle(H_iir));

max_radio_polo = max(abs(polos_iir));
if max_radio_polo < 1.0
    estado_estab = 'ESTABLE';
else
    estado_estab = 'INESTABLE';
end
aten_fp_iir = -H_iir_dB(idx_fp);
aten_fs_iir = -max(H_iir_dB(idx_fs:end));

figure('Name', 'Etapa 3 - Figura 10: Diseno de Filtro IIR Butterworth (Bilineal)', ...
       'Color', 'w', 'Position', [90, 80, 1080, 580]);

subplot(2, 2, [1 2]);
plot(f_filt, H_iir_dB, 'r-', 'LineWidth', 1.6); hold on;
plot([0 fp_spec fp_spec], [-Rp_spec -Rp_spec -80], 'k--', 'LineWidth', 1.1);
plot([fs_spec fs_spec F_nyquist], [0 -As_spec -As_spec], 'k--', 'LineWidth', 1.1);
grid on; xlim([0 F_nyquist]); ylim([-80 5]);
xlabel('Frecuencia [Hz]'); ylabel('Magnitud [dB]');
title(sprintf('IIR Butterworth Orden %d (fc = %.1f Hz | Aten. fp = %.2f dB | Min. fs = %.1f dB)', ...
      N_iir, fc_iir, aten_fp_iir, aten_fs_iir));
legend('|H_{IIR}(f)|', 'Mascara de especificaciones', 'Location', 'southwest');

subplot(2, 2, 3);
plot(f_filt, fase_iir, 'r-', 'LineWidth', 1.5);
grid on; xlim([0 F_nyquist]);
xlabel('Frecuencia [Hz]'); ylabel('Fase [rad]');
title('Respuesta de Fase No Lineal del Filtro IIR');

subplot(2, 2, 4);
theta_u = linspace(0, 2 * pi, 300);
plot(cos(theta_u), sin(theta_u), 'k--', 'LineWidth', 1.0); hold on;
plot(real(ceros_iir), imag(ceros_iir), 'bo', 'MarkerSize', 8, 'LineWidth', 1.6);
plot(real(polos_iir), imag(polos_iir), 'rx', 'MarkerSize', 9, 'LineWidth', 1.8);
grid on; axis equal; xlim([-1.3 1.3]); ylim([-1.3 1.3]);
xlabel('Parte Real'); ylabel('Parte Imaginaria');
title(sprintf('Diagrama Polos y Ceros (max|p| = %.4f < 1 -> %s)', max_radio_polo, estado_estab));
legend('Circulo unitario', sprintf('%d Ceros en z = -1', N_iir), ...
       sprintf('%d Polos', N_iir), 'Location', 'northeast');

% 3.4 Validacion de Filtrado y Comparacion FIR vs IIR (Tareas 4 y 5)
% Senal bitonal: 1000 Hz (banda de paso) + 4000 Hz (banda de rechazo)
f_pass_test = 1000;
f_stop_test = 4000;
t_val       = (0:(4 * N_fft - 1)) / Fs;
x_bitono    = cos(2 * pi * f_pass_test * t_val) + cos(2 * pi * f_stop_test * t_val);

y_bitono_fir = filter(b_fir, a_fir, x_bitono);
y_bitono_iir = filter(b_iir, a_iir, x_bitono);

% Bloque en estado estacionario normalizado por ganancia coherente de Hann
norm_hann = sum(w_hann) / 2;
seg_in    = x_bitono(2*N_fft + (1:N_fft)) .* w_hann;
seg_fir   = y_bitono_fir(2*N_fft + (1:N_fft)) .* w_hann;
seg_iir   = y_bitono_iir(2*N_fft + (1:N_fft)) .* w_hann;

S_in_dB  = 20 * log10(abs(fft(seg_in))  / norm_hann + 1e-12);
S_fir_dB = 20 * log10(abs(fft(seg_fir)) / norm_hann + 1e-12);
S_iir_dB = 20 * log10(abs(fft(seg_iir)) / norm_hann + 1e-12);

[~, k_pass] = min(abs(f_eje - f_pass_test));
[~, k_stop] = min(abs(f_eje - f_stop_test));

aten_med_fir_pass = S_in_dB(k_pass) - S_fir_dB(k_pass);
aten_med_fir_stop = S_in_dB(k_stop) - S_fir_dB(k_stop);
aten_med_iir_pass = S_in_dB(k_pass) - S_iir_dB(k_pass);
aten_med_iir_stop = S_in_dB(k_stop) - S_iir_dB(k_stop);

% Medicion de costo computacional sobre 10 s de audio (160,000 muestras)
x_bench = randn(1, 10 * Fs);
tic; filter(b_fir, a_fir, x_bench); t_cpu_fir = toc * 1000;
tic; filter(b_iir, a_iir, x_bench); t_cpu_iir = toc * 1000;

ops_mac_fir = length(b_fir);                     % M + 1 multiplicaciones/muestra
ops_mac_iir = length(b_iir) + length(a_iir) - 1; % 2*N + 1 multiplicaciones/muestra

% Tabla comparativa en consola
fprintf('================== TABLA COMPARATIVA FIR vs IIR ==========================\n');
fprintf('%-34s | %-18s | %-18s\n', 'Metrica', 'FIR (Hamming)', 'IIR (Butterworth)');
fprintf('--------------------------------------------------------------------------\n');
fprintf('%-34s | %-18d | %-18d\n', 'Orden del filtro', M_fir, N_iir);
fprintf('%-34s | %-18d | %-18d\n', 'Operaciones MAC / muestra', ops_mac_fir, ops_mac_iir);
fprintf('%-34s | %-18s | %-18s\n', 'Tipo de fase', 'Lineal exacta', 'No lineal');
fprintf('%-34s | %-18s | %-18s\n', 'Retardo de grupo en fp (muestras)', ...
        sprintf('%.2f (constante)', tau_fir(idx_fp)), ...
        sprintf('%.2f (variable)', tau_iir(idx_fp)));
fprintf('%-34s | %-18s | %-18s\n', 'Estabilidad', 'Siempre (todo ceros)', ...
        sprintf('%s (max|p|=%.3f)', estado_estab, max_radio_polo));
fprintf('%-34s | %-18s | %-18s\n', 'Atenuacion medida en 1000 Hz', ...
        sprintf('%.2f dB', aten_med_fir_pass), sprintf('%.2f dB', aten_med_iir_pass));
fprintf('%-34s | %-18s | %-18s\n', 'Atenuacion medida en 4000 Hz', ...
        sprintf('%.1f dB (>= %.0f)', aten_med_fir_stop, As_spec), ...
        sprintf('%.1f dB (>= %.0f)', aten_med_iir_stop, As_spec));
fprintf('%-34s | %-18s | %-18s\n', 'Tiempo ejecucion (10 s audio)', ...
        sprintf('%.2f ms', t_cpu_fir), sprintf('%.2f ms', t_cpu_iir));
fprintf('==========================================================================\n\n');

% Impresion completa de coeficientes FIR e IIR para portar a C/C++ (ESP32-S3)
fprintf('[Coeficientes FIR Hamming Orden %d (%d taps)]\n', M_fir, length(b_fir));
fprintf('  b_fir = [');
for idx_c = 1:length(b_fir)
    fprintf(' %.6e', b_fir(idx_c));
    if mod(idx_c, 6) == 0 && idx_c < length(b_fir)
        fprintf('\n           ');
    end
end
fprintf(' ]\n\n');

fprintf('[Coeficientes IIR Butterworth Orden %d]\n', N_iir);
fprintf('  b_iir = ['); fprintf(' %.6e', b_iir); fprintf(' ]\n');
fprintf('  a_iir = ['); fprintf(' %.6e', a_iir); fprintf(' ]\n\n');

figure('Name', 'Etapa 3 - Figura 11: Comparacion FIR vs IIR y Validacion de Atenuacion', ...
       'Color', 'w', 'Position', [120, 90, 1080, 600]);

subplot(2, 2, 1);
plot(f_filt, H_fir_dB, 'b-', 'LineWidth', 1.6); hold on;
plot(f_filt, H_iir_dB, 'r--', 'LineWidth', 1.6);
plot([0 fp_spec fp_spec], [-Rp_spec -Rp_spec -80], 'k:', 'LineWidth', 1.1);
plot([fs_spec fs_spec F_nyquist], [0 -As_spec -As_spec], 'k:', 'LineWidth', 1.1);
grid on; xlim([0 F_nyquist]); ylim([-80 5]);
xlabel('Frecuencia [Hz]'); ylabel('Magnitud [dB]');
title('Comparacion de Magnitud |H(f)|');
legend(sprintf('FIR Orden %d', M_fir), sprintf('IIR Orden %d', N_iir), 'Especificacion', ...
       'Location', 'southwest');

subplot(2, 2, 2);
plot(f_filt, tau_fir, 'b-', 'LineWidth', 1.6); hold on;
plot(f_filt, tau_iir, 'r--', 'LineWidth', 1.6);
grid on; xlim([0 fs_spec]); ylim([0 max(max(tau_iir(1:idx_fs)), M_fir/2) + 4]);
xlabel('Frecuencia [Hz]'); ylabel('Retardo [muestras]');
title('Retardo de Grupo \tau_g(f) (Banda de Paso y Transicion)');
legend(sprintf('FIR (Constante = %.0f muestras)', M_fir / 2), ...
       'IIR (Variable / Distorsion de fase)', 'Location', 'northeast');

subplot(2, 1, 2);
plot(f_eje, S_in_dB(1:N_fft/2),  'k-',  'LineWidth', 1.2); hold on;
plot(f_eje, S_fir_dB(1:N_fft/2), 'b--', 'LineWidth', 1.5);
plot(f_eje, S_iir_dB(1:N_fft/2), 'r:',  'LineWidth', 1.7);
grid on; xlim([0 6000]); ylim([-85 5]);
xlabel('Frecuencia [Hz]'); ylabel('Magnitud [dB]');
title(sprintf('Validacion sobre Senal Bitonal (%d Hz + %d Hz): Aten. 4 kHz -> FIR: %.1f dB | IIR: %.1f dB', ...
      f_pass_test, f_stop_test, aten_med_fir_stop, aten_med_iir_stop));
legend('Entrada sin filtrar', 'Salida FIR (Hamming)', 'Salida IIR (Butterworth)', ...
       'Location', 'southwest');

% 3.5 Integracion Completa de Extremo a Extremo (Tarea 6)
% Cadena completa: Senal musical (4 notas de Etapa 2) + interferencias en 4200 y 5500 Hz
x_ruido_hf = 0.7 * cos(2 * pi * 4200 * t_no_est) + 0.5 * cos(2 * pi * 5500 * t_no_est);
x_sistema  = x_no_est + x_ruido_hf;

y_sist_fir = filter(b_fir, a_fir, x_sistema);
y_sist_iir = filter(b_iir, a_iir, x_sistema);

[S_sis_in,  f_int, t_int] = calcular_stft(x_sistema,  Fs, N_stft, hop, w_stft);
[S_sis_fir, ~,     ~]     = calcular_stft(y_sist_fir, Fs, N_stft, hop, w_stft);
[S_sis_iir, ~,     ~]     = calcular_stft(y_sist_iir, Fs, N_stft, hop, w_stft);

figure('Name', 'Etapa 3 - Figura 12: Sistema Integrado (Analisis + Filtrado FIR/IIR)', ...
       'Color', 'w', 'Position', [150, 70, 1080, 640]);

subplot(3, 1, 1);
imagesc(t_int, f_int, S_sis_in);
axis xy; colormap(jet); colorbar; set(gca, 'CLim', [-60 0]); ylim([0 6500]);
ylabel('Frec [Hz]');
title('1) Entrada al Sistema: 4 Notas Musicales + Interferencias en 4200 Hz y 5500 Hz');

subplot(3, 1, 2);
imagesc(t_int, f_int, S_sis_fir);
axis xy; colormap(jet); colorbar; set(gca, 'CLim', [-60 0]); ylim([0 6500]);
ylabel('Frec [Hz]');
title(sprintf('2) Salida Filtrada con FIR (Hamming Orden %d): Interferencias Suprimidas', M_fir));

subplot(3, 1, 3);
imagesc(t_int, f_int, S_sis_iir);
axis xy; colormap(jet); colorbar; set(gca, 'CLim', [-60 0]); ylim([0 6500]);
xlabel('Tiempo [s]'); ylabel('Frec [Hz]');
title(sprintf('3) Salida Filtrada con IIR (Butterworth Orden %d): Interferencias Suprimidas', N_iir));

fprintf('Ejecucion finalizada correctamente. 12 figuras generadas sin dependencias externas.\n');


%  FUNCIONES LOCALES (SOLO MATLAB BASE - SIN DEPENDENCIA DE TOOLBOXES)

function [S_dB, f_vec, t_vec] = calcular_stft(x, Fs, N_win, hop, win)
% Calcula la STFT con solapamiento y retorna la magnitud normalizada en dB
    x   = x(:).';
    win = win(:).';
    L   = length(x);

    num_cuadros = floor((L - N_win) / hop) + 1;
    S_mag = zeros(N_win / 2, num_cuadros);
    t_vec = zeros(1, num_cuadros);

    for c = 1:num_cuadros
        ini    = (c - 1) * hop + 1;
        fin    = ini + N_win - 1;
        bloque = x(ini:fin) .* win;
        X_b    = abs(fft(bloque)) / (N_win / 2);
        S_mag(:, c) = X_b(1:N_win/2).';
        t_vec(c)    = (ini + N_win / 2 - 1) / Fs;
    end

    S_dB  = 20 * log10(S_mag / max(S_mag(:)) + 1e-12);
    f_vec = (0:(N_win/2 - 1)) * (Fs / N_win);
end

function [H, f_vec, tau_g] = calcular_respuesta_frecuencia(b, a, N_freq, Fs)
% Evalua H(e^jw) y calcula el retardo de grupo analitico en muestras
    b     = b(:).';
    a     = a(:).';
    w     = linspace(0, pi, N_freq);
    f_vec = w * Fs / (2 * pi);

    n_b = (0:(length(b) - 1)).';
    n_a = (0:(length(a) - 1)).';

    E_b = exp(-1j * n_b * w);
    E_a = exp(-1j * n_a * w);

    B = b * E_b;
    A = a * E_a;
    H = B ./ A;

    % Retardo de grupo analitico: Re{B1/B} - Re{A1/A}
    B1 = (b .* n_b.') * E_b;
    A1 = (a .* n_a.') * E_a;

    tau_b = zeros(size(w));
    vb    = abs(B) > 1e-10;
    tau_b(vb) = real(B1(vb) ./ B(vb));

    tau_a = zeros(size(w));
    va    = abs(A) > 1e-10;
    tau_a(va) = real(A1(va) ./ A(va));

    tau_g = tau_b - tau_a;
end

function [b, a, N_ord, poles_z, zeros_z, fc_dig] = disenar_butterworth_bilineal(Fs, fp, fs, Rp, As)
% Disena un filtro pasa-bajos IIR Butterworth mediante transformada bilineal
% con pre-distorsion (pre-warping) exacta de frecuencias
    c  = 2 * Fs;
    Wp = c * tan(pi * fp / Fs);
    Ws = c * tan(pi * fs / Fs);

    ep    = sqrt(10^(Rp / 10) - 1);
    es    = sqrt(10^(As / 10) - 1);
    N_ord = ceil(log10(es / ep) / log10(Ws / Wp));

    Wc     = Wp / (ep^(1 / N_ord));
    fc_dig = (Fs / pi) * atan(Wc / c);

    % Polos analogicos Butterworth en el semiplano izquierdo
    k       = 1:N_ord;
    s_poles = Wc * exp(1j * pi * (2 * k + N_ord - 1) / (2 * N_ord));

    % Transformacion bilineal al plano Z
    poles_z = (c + s_poles) ./ (c - s_poles);
    zeros_z = -ones(1, N_ord);

    % Coeficientes normalizados a ganancia unitaria en DC (z = 1)
    a = real(poly(poles_z));
    b = real(poly(zeros_z));
    b = b * (sum(a) / sum(b));
end