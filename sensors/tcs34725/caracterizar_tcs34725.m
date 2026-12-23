%% Caracterización del sensor de color TCS34725
% El sensor queda mirando hacia arriba, al aire, y la pieza se apoya encima (a 2 mm o menos).
% Cada lectura del firmware se hace con el LED del módulo apagado y luego encendido, y se
% resta la primera: así queda solo la luz del LED reflejada en la pieza, sin la luz del cuarto.
% Sin pieza, esa luz reflejada es casi cero, y con eso se detecta si hay pieza.
%
% El script saca: estadística de cada color, ruido, cuánto pesa la luz del cuarto,
% el umbral para detectar pieza, la linealidad con el tiempo de integración y un
% clasificador por color con su matriz de confusión.
%
% Antes de correrlo:
%   - Carga el firmware nuevo y conecta el pin LED del módulo a PF2.
%   - Cierra ControlServosGUI (usa el mismo puerto serial).
%   - Apoya cada pieza sobre el sensor como va a quedar en el robot.
% Para probar el script sin el sensor, pon cfg.simular = true.

clear; clc; close all;
delete(serialportfind);             % libera puertos que hayan quedado abiertos en esta sesión

%% Configuración
cfg.puerto     = "COM1";            % puerto del adaptador USB-serial (PD5/PD6)
cfg.baud       = 115200;
cfg.simular    = false;             % true: datos sintéticos, sin sensor
cfg.muestras   = 50;                % lecturas por pieza
cfg.tiempo_ms  = 148.8;             % tiempo con el LED encendido (2.4 a 614.4 ms); 148.8 ms ≈ 3 veces 50 ms
cfg.ganancia   = 4;                 % 1, 4, 16 o 60
cfg.piezas     = ["Rojo", "Verde", "Azul"];
cfg.muestras_vacio = 100;           % lecturas sin pieza (prende y apaga la luz del cuarto mientras tanto)

cfg.probar_linealidad = true;       % barrido de tiempo de integración con una pieza
cfg.color_linealidad  = "Rojo";
cfg.tiempos_ms        = [24 50 101 154 240 300 400];
cfg.muestras_lin      = 10;

carpeta = fullfile(fileparts(mfilename('fullpath')), "resultados_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmm')));
if ~isfolder(carpeta), mkdir(carpeta); end

%% Conexión
s = [];
if ~cfg.simular
    s = serialport(cfg.puerto, cfg.baud, 'Timeout', 1);
    configureTerminator(s, "CR/LF");
    pause(0.3); flush(s);
    verificarConexion(s, cfg);
    disp(comando(s, "COL:DIF:1"));
    disp(comando(s, "COL:T:" + cfg.tiempo_ms));
    disp(comando(s, "COL:G:" + cfg.ganancia));
end

%% Prueba 1: sin pieza y cada pieza
clases = ["Sin pieza", cfg.piezas];
nC = numel(clases);
datos = struct('color', cell(1, nC), 'crgb', [], 'amb', [], 'tiempo_ms', [], 'ganancia', []);
for k = 1:nC
    if k == 1
        esperar(cfg, "Deja el sensor descubierto, como va a quedar en el robot, y presiona Enter." + newline + ...
            "Mientras mide, prende y apaga la luz del cuarto, pero no pongas la mano encima:" + newline + ...
            "la mano refleja la luz del LED igual que una pieza.");
        n = cfg.muestras_vacio;
    else
        esperar(cfg, "Apoya la pieza '" + clases(k) + "' sobre el sensor y presiona Enter.");
        n = cfg.muestras;
    end
    crgb = zeros(n, 4); amb = zeros(n, 4);
    for i = 1:n
        [crgb(i, :), t_ms, g, amb(i, :)] = leerColor(s, cfg, clases(k), cfg.tiempo_ms, cfg.ganancia, i);
    end
    datos(k).color = clases(k);
    datos(k).crgb = crgb;
    datos(k).amb = amb;
    datos(k).tiempo_ms = t_ms;
    datos(k).ganancia = g;
    fprintf('%-10s C = %7.1f ± %5.1f   R = %7.1f   G = %7.1f   B = %7.1f   (luz del cuarto: C = %6.1f a %6.1f)\n', ...
        clases(k), mean(crgb(:, 1)), std(crgb(:, 1)), mean(crgb(:, 2)), mean(crgb(:, 3)), mean(crgb(:, 4)), ...
        min(amb(:, 1)), max(amb(:, 1)));
end

%% Estadística y características
% Cromaticidad: r = R/(R+G+B), g = G/(R+G+B), b = B/(R+G+B). Brillo: C relativo al blanco.
iBlanco = find(clases == "Blanco", 1);
if ~isempty(iBlanco)
    C_ref = mean(datos(iBlanco).crgb(:, 1));                    % brillo 1 = blanco
else
    C_ref = max(arrayfun(@(d) mean(d.crgb(:, 1)), datos(2:end)));
end

tabla = table('Size', [nC 15], 'VariableTypes', ["string", repmat("double", 1, 14)], ...
    'VariableNames', ["Color", "C_media", "C_desv", "R_media", "R_desv", "G_media", "G_desv", ...
                      "B_media", "B_desv", "r", "g", "b", "CV_C_pct", "Camb_min", "Camb_max"]);
for k = 1:nC
    X = datos(k).crgb;
    f = caracteristicas(X, C_ref);
    datos(k).f = f;
    m = mean(X); d = std(X);
    tabla(k, :) = {datos(k).color, m(1), d(1), m(2), d(2), m(3), d(3), m(4), d(4), ...
                   mean(f(:, 1)), mean(f(:, 2)), mean(f(:, 3)), 100 * d(1) / max(m(1), eps), ...
                   min(datos(k).amb(:, 1)), max(datos(k).amb(:, 1))};
end
disp(tabla);
writetable(tabla, fullfile(carpeta, "estadistica_colores.csv"));

%% Detección de pieza
% Con la luz ambiente restada, sin pieza queda casi cero y con pieza sube. El umbral queda
% en la media geométrica entre lo más alto sin pieza y lo más bajo con pieza.
C_vacio = datos(1).crgb(:, 1);
C_piezas = vertcat(datos(2:end).crgb); C_piezas = C_piezas(:, 1);
alto_vacio = max(prctile(C_vacio, 99.5), 1);
bajo_pieza = max(prctile(C_piezas, 0.5), 1);
umbral_pres = sqrt(alto_vacio * bajo_pieza);
margen = bajo_pieza / alto_vacio;
fprintf('\nDetección de pieza: sin pieza llega hasta C = %.0f, con pieza baja hasta C = %.0f\n', alto_vacio, bajo_pieza);
fprintf('Umbral: C > %.0f  ->  hay pieza   (margen x%.1f; más de x3 es cómodo)\n', umbral_pres, margen);
if margen < 1.5
    warning('La pieza más oscura y el sensor descubierto se parecen: revisa el LED en PF2 o sube el tiempo o la ganancia.');
end

%% Clasificador de color (solo con pieza)
% 1. Saturación: qué tan lejos está la cromaticidad del blanco. Si es baja, la pieza es
%    acromática (blanco, negro) y se decide por el brillo.
% 2. Si no, se decide por la cromaticidad (r, g, b).
% Las distancias se miden en desviaciones del ruido (desviación combinada de todas las piezas).
P = datos(2:end);
centroides = cell2mat(arrayfun(@(d) mean(d.f, 1), P, 'UniformOutput', false)');
escala = sqrt(mean(cell2mat(arrayfun(@(d) var(d.f, 0, 1), P, 'UniformOutput', false)'), 1)) + 1e-6;
if ~isempty(iBlanco), neutro = centroides(iBlanco - 1, 1:3); else, neutro = [1 1 1] / 3; end
satC = vecnorm(centroides(:, 1:3) - neutro, 2, 2);
acromatico = ismember(cfg.piezas, ["Blanco", "Negro", "Gris"])';    % piezas sin color: se separan por brillo
if all(acromatico) || ~any(acromatico)
    umbral_sat = 0.06;
else
    umbral_sat = (max(satC(acromatico)) + min(satC(~acromatico))) / 2;
end
clasificador = struct('clases', clases, 'piezas', cfg.piezas, 'centroides', centroides, 'escala', escala, ...
    'neutro', neutro, 'umbral_sat', umbral_sat, 'acromatico', acromatico, 'C_ref', C_ref, ...
    'umbral_presencia', umbral_pres, 'tiempo_ms', cfg.tiempo_ms, 'ganancia', cfg.ganancia);
fprintf('\nAcromáticos (se separan por brillo): %s\n', strjoin(cfg.piezas(acromatico), ", "));
fprintf('Umbral de saturación: %.3f\n', umbral_sat);

% Validación dejando una muestra fuera: el centroide de su pieza se recalcula sin ella
etiquetas = repelem(1:nC, arrayfun(@(d) size(d.crgb, 1), datos))';
X_todo = vertcat(datos.crgb);
F = vertcat(datos.f);
pred = zeros(size(etiquetas));
for i = 1:numel(etiquetas)
    c = clasificador;
    k = etiquetas(i);
    if k > 1
        otros = find(etiquetas == k); otros(otros == i) = [];
        c.centroides(k - 1, :) = mean(F(otros, :), 1);
    end
    pred(i) = clasificarTodo(X_todo(i, :), F(i, :), c);
end
confusion = accumarray([etiquetas pred], 1, [nC nC]);
exactitud = 100 * trace(confusion) / numel(etiquetas);
fprintf('Exactitud (detección + color, dejando una muestra fuera): %.1f %%\n', exactitud);

% Separación entre piezas parecidas, en desviaciones del ruido
nP = numel(cfg.piezas);
pares = {};
for a = 1:nP
    for b = a + 1:nP
        if acromatico(a) ~= acromatico(b), continue; end
        cols = 1:3; if acromatico(a), cols = 4; end
        pares(end + 1, :) = {cfg.piezas(a), cfg.piezas(b), norm((centroides(a, cols) - centroides(b, cols)) ./ escala(cols))}; %#ok<SAGROW>
    end
end
if ~isempty(pares)
    [~, o] = sort(cell2mat(pares(:, 3)));
    fprintf('Pares más parecidos (separación en desviaciones del ruido; > 6 es cómodo):\n');
    for i = o(1:min(3, numel(o)))'
        fprintf('  %-10s - %-10s %6.1f\n', pares{i, 1}, pares{i, 2}, pares{i, 3});
    end
end

%% Prueba 2: linealidad con el tiempo de integración
lin = [];
if cfg.probar_linealidad
    esperar(cfg, "Linealidad: apoya la pieza '" + cfg.color_linealidad + "' y presiona Enter.");
    nT = numel(cfg.tiempos_ms);
    lin.t_ms = zeros(nT, 1); lin.crgb = zeros(nT, 4); lin.desv = zeros(nT, 4); lin.max = zeros(nT, 1);
    for j = 1:nT
        if ~cfg.simular, comando(s, "COL:T:" + cfg.tiempos_ms(j)); end
        X = zeros(cfg.muestras_lin, 4);
        for i = 1:cfg.muestras_lin
            [X(i, :), t_ms] = leerColor(s, cfg, cfg.color_linealidad, cfg.tiempos_ms(j), cfg.ganancia, i);
        end
        lin.t_ms(j) = t_ms;
        lin.crgb(j, :) = mean(X); lin.desv(j, :) = std(X);
        lin.max(j) = min(65535, 1024 * round(t_ms / 2.4));   % cuenta máxima posible
    end
    if ~cfg.simular, comando(s, "COL:T:" + cfg.tiempo_ms); end
    sinSat = lin.crgb(:, 1) < 0.9 * lin.max;
    p = polyfit(lin.t_ms(sinSat), lin.crgb(sinSat, 1), 1);
    yfit = polyval(p, lin.t_ms(sinSat));
    lin.pendiente = p(1); lin.offset = p(2);
    lin.R2 = 1 - sum((lin.crgb(sinSat, 1) - yfit).^2) / sum((lin.crgb(sinSat, 1) - mean(lin.crgb(sinSat, 1))).^2);
    fprintf('\nLinealidad de C: %.2f cuentas/ms, offset %.1f, R² = %.5f\n', lin.pendiente, lin.offset, lin.R2);
    if any(~sinSat)
        fprintf('Satura (>90 %% de la cuenta máxima) desde %.1f ms\n', min(lin.t_ms(~sinSat)));
    end
end

%% Gráficas
colPlot = colorDeGrafica(clases);

% 1. Cuentas medias de cada clase (solo luz del LED)
f1 = nuevaFigura('Cuentas por color', [60 60 900 420]);
M = cell2mat(arrayfun(@(d) mean(d.crgb, 1), datos, 'UniformOutput', false)');
D = cell2mat(arrayfun(@(d) std(d.crgb, 0, 1), datos, 'UniformOutput', false)');
hb = bar(M); hold on;
for j = 1:4
    errorbar(hb(j).XEndPoints, M(:, j), D(:, j), 'k.', 'LineWidth', 1);
end
set(hb, {'FaceColor'}, {[0.4 0.4 0.4]; [0.85 0.2 0.2]; [0.2 0.65 0.25]; [0.2 0.35 0.85]});
set(gca, 'XTickLabel', clases); grid on;
ylabel('Cuentas (LED, sin luz ambiente)'); legend(["C", "R", "G", "B"], 'Location', 'northwest');
title(sprintf('Cuentas medias ± desviación (%.1f ms, ganancia %dx)', cfg.tiempo_ms, cfg.ganancia));

% 2. Plano de cromaticidad r-g (solo piezas)
f2 = nuevaFigura('Cromaticidad', [80 80 640 560]); hold on; grid on; axis equal;
for k = 2:nC
    scatter(datos(k).f(:, 1), datos(k).f(:, 2), 14, colPlot(k, :), 'filled', 'MarkerFaceAlpha', 0.5);
end
for k = 2:nC
    plot(centroides(k - 1, 1), centroides(k - 1, 2), 'kp', 'MarkerSize', 14, 'MarkerFaceColor', colPlot(k, :));
    text(centroides(k - 1, 1) + 0.006, centroides(k - 1, 2) + 0.006 + 0.014 * mod(k, 3), clases(k), 'FontWeight', 'bold');
end
xlabel('r = R / (R + G + B)'); ylabel('g = G / (R + G + B)');
title('Cromaticidad de cada muestra y centroides');

% 3. Ruido: C de cada pieza en el tiempo
f3 = nuevaFigura('Ruido', [100 100 900 380]); hold on; grid on;
for k = 2:nC
    plot(datos(k).crgb(:, 1), '-', 'Color', colPlot(k, :), 'LineWidth', 1.2);
end
xlabel('Muestra'); ylabel('C (cuentas)'); legend(clases(2:end), 'Location', 'eastoutside');
title('Estabilidad de la lectura C con la pieza encima');

% 4. Matriz de confusión
f4 = nuevaFigura('Confusion', [120 120 620 520]);
imagesc(confusion); colormap(flipud(gray)); axis equal tight;
set(gca, 'XTick', 1:nC, 'XTickLabel', clases, 'YTick', 1:nC, 'YTickLabel', clases);
xtickangle(30);
for a = 1:nC
    for b = 1:nC
        text(b, a, string(confusion(a, b)), 'HorizontalAlignment', 'center', ...
            'Color', ifelse(confusion(a, b) > max(confusion(:)) / 2, 'w', 'k'), 'FontWeight', 'bold');
    end
end
xlabel('Predicho'); ylabel('Real');
title(sprintf('Matriz de confusión (exactitud %.1f %%)', exactitud));

% 5. Detección de pieza: luz del LED frente a luz del cuarto
f5 = nuevaFigura('Deteccion de pieza', [140 140 900 420]); hold on; grid on;
for k = 1:nC
    x = k + 0.15 * (rand(size(datos(k).crgb, 1), 1) - 0.5);
    scatter(x, max(datos(k).crgb(:, 1), 1), 12, colPlot(k, :), 'filled', 'MarkerFaceAlpha', 0.6);
    scatter(x + 0.3, max(datos(k).amb(:, 1), 1), 12, [0.55 0.55 0.55], 'MarkerFaceAlpha', 0.4);
end
yline(umbral_pres, 'k--', sprintf('Umbral %.0f', umbral_pres), 'LineWidth', 1.3);
set(gca, 'YScale', 'log', 'XTick', 1:nC, 'XTickLabel', clases); xlim([0.5 nC + 0.8]);
ylabel('C (cuentas, escala log)');
legend(["Luz del LED (color)", "Luz del cuarto (gris)"], 'Location', 'southeast');
title(sprintf('Detección de pieza: margen x%.1f entre sin pieza y la pieza más oscura', margen));

figs = {f1, f2, f3, f4, f5}; nombres = ["1_cuentas", "2_cromaticidad", "3_ruido", "4_confusion", "5_deteccion_pieza"];

% 6. Linealidad
if ~isempty(lin)
    f6 = nuevaFigura('Linealidad', [160 160 720 460]); hold on; grid on;
    cl = {[0.4 0.4 0.4], [0.85 0.2 0.2], [0.2 0.65 0.25], [0.2 0.35 0.85]};
    for j = 1:4
        errorbar(lin.t_ms, lin.crgb(:, j), lin.desv(:, j), 'o-', 'Color', cl{j}, 'LineWidth', 1.3, 'MarkerFaceColor', cl{j});
    end
    plot(lin.t_ms, polyval([lin.pendiente lin.offset], lin.t_ms), 'k--');
    plot(lin.t_ms, lin.max, ':', 'Color', [0.6 0.6 0.6]);
    xlabel('Tiempo de integración (ms)'); ylabel('Cuentas');
    legend(["C", "R", "G", "B", sprintf('Ajuste C: %.1f·t + %.1f (R² = %.4f)', lin.pendiente, lin.offset, lin.R2), "Cuenta máxima"], 'Location', 'northwest');
    title("Linealidad con el tiempo de integración (" + cfg.color_linealidad + ", ganancia " + cfg.ganancia + "x)");
    figs{end + 1} = f6; nombres(end + 1) = "6_linealidad";
end

for i = 1:numel(figs)
    exportgraphics(figs{i}, fullfile(carpeta, nombres(i) + ".png"), 'Resolution', 150);
end

%% Guardar
save(fullfile(carpeta, "caracterizacion_tcs34725.mat"), 'cfg', 'datos', 'tabla', 'clasificador', ...
    'confusion', 'exactitud', 'lin');
todas = array2table([etiquetas, F, X_todo, vertcat(datos.amb)], 'VariableNames', ...
    ["clase", "r", "g", "b", "brillo", "C", "R", "G", "B", "C_amb", "R_amb", "G_amb", "B_amb"]);
todas.color = clases(etiquetas)';
writetable(todas, fullfile(carpeta, "muestras.csv"));

% Tabla para pegar en el firmware si luego se clasifica en la STM32
fprintf('\n// Clasificador TCS34725 (%.1f ms, %dx, luz ambiente restada)\n', cfg.tiempo_ms, cfg.ganancia);
fprintf('// Hay pieza si C > col_umbral_pieza. Caracteristicas: r, g, b y brillo = C / %.0f\n', C_ref);
fprintf('static const float col_umbral_pieza = %.1ff;\n', umbral_pres);
fprintf('static const float col_C_ref = %.1ff;\n', C_ref);
fprintf('static const float col_neutro[3] = { %.5ff, %.5ff, %.5ff };\n', neutro);
fprintf('static const float col_umbral_sat = %.4ff;\n', umbral_sat);
fprintf('static const float col_escala[4] = { %.5ff, %.5ff, %.5ff, %.5ff };\n', escala);
fprintf('static const float col_centro[%d][4] = {\n', nP);
for k = 1:nP
    fprintf('    { %.5ff, %.5ff, %.5ff, %.5ff },   // %s%s\n', centroides(k, :), cfg.piezas(k), ifelse(acromatico(k), " (acromatico)", ""));
end
fprintf('};\n');

fprintf('\nResultados guardados en %s\n', carpeta);
if ~isempty(s), delete(s); end


%% ========================================================================
%% Funciones
%% ========================================================================
function k = clasificarTodo(crgb, f, c)
    % Devuelve el indice en c.clases: 1 = sin pieza, 2.. = cada pieza
    if crgb(1) <= c.umbral_presencia
        k = 1;
        return;
    end
    sat = norm(f(1:3) - c.neutro);
    if sat < c.umbral_sat && any(c.acromatico)
        cand = find(c.acromatico); cols = 4;
    else
        cand = find(~c.acromatico); cols = 1:3;
        if isempty(cand), cand = 1:numel(c.piezas); end
    end
    [~, j] = min(vecnorm((f(cols) - c.centroides(cand, cols)) ./ c.escala(cols), 2, 2));
    k = cand(j) + 1;
end

function f = caracteristicas(X, C_ref)
    % X = [C R G B] por fila -> [r g b brillo]
    suma = max(sum(X(:, 2:4), 2), 1);
    f = [X(:, 2) ./ suma, X(:, 3) ./ suma, X(:, 4) ./ suma, X(:, 1) / max(C_ref, 1)];
end

function [resp, recibido] = comando(s, txt, espera_s)
    % Manda un comando y devuelve la primera linea "[COL] ...". Solo lee cuando hay
    % bytes disponibles, asi no se queda bloqueado si la placa no contesta.
    % 'recibido' guarda todo lo demas que llego, para diagnosticar.
    if nargin < 3, espera_s = 1.5; end
    flush(s);
    writeline(s, txt);
    resp = ""; recibido = strings(0, 1);
    t0 = tic;
    while toc(t0) < espera_s
        if s.NumBytesAvailable == 0
            pause(0.01);
            continue;
        end
        l = readline(s);
        if isempty(l), continue; end
        l = strtrim(string(l));
        if startsWith(l, "[COL]"), resp = l; return; end
        if strlength(l) > 0, recibido(end + 1) = l; end %#ok<AGROW>
    end
end

function verificarConexion(s, cfg)
    % Revisa que la placa conteste los comandos COL antes de empezar
    [resp, otro] = comando(s, "COL:ID", 2);
    if resp ~= ""
        disp(resp);
        if contains(resp, "Sin respuesta")
            error(['La STM32 contesta, pero no encuentra el TCS34725. Revisa VIN = 3.3 V, GND, ' ...
                   'SDA en PF0 y SCL en PF1 (no cruzados), y reinicia la placa.']);
        end
        return;
    end
    if isempty(otro)
        error(['No llegó nada por %s. Revisa: (1) que sea el puerto del adaptador USB-serial ' ...
               'conectado a PD5 (TX de la STM) y PD6 (RX), con TX y RX cruzados y GND común; ' ...
               '(2) que la interfaz de MATLAB esté cerrada; (3) que la placa esté encendida.'], cfg.puerto);
    end
    error(['La placa contesta pero no reconoce los comandos COL (llegó: "%s"). ' ...
           'Carga el firmware nuevo de Brazo/main.cpp desde Keil (Download) y reinicia la placa.'], strjoin(otro, " | "));
end

function [crgb, t_ms, g, amb] = leerColor(s, cfg, color, t_sim, g_sim, i)
    % crgb: luz del LED (ambiente restada); amb: luz del cuarto en el mismo tiempo
    if cfg.simular
        [crgb, t_ms, g, amb] = simular(color, t_sim, g_sim, i);
        return;
    end
    for intento = 1:3
        l = comando(s, "COL?");
        v = sscanf(char(l), '[COL] %f,%f,%f,%f,%f,%f,%f,%f,%f,%f');
        if numel(v) >= 6
            crgb = v(1:4)'; t_ms = v(5); g = v(6);
            amb = zeros(1, 4);
            if numel(v) == 10, amb = v(7:10)'; end
            return;
        end
    end
    error('No llegó una lectura del sensor. Revisa el puerto y la conexión (PF0 = SDA, PF1 = SCL, LED en PF2).');
end

function [crgb, t_ms, g, amb] = simular(color, t_ms, g, i)
    % Reflectancia aproximada [R G B] de cada pieza bajo el LED del módulo; la luz del
    % cuarto varía (alguien pasa la mano, se prende una lámpara) y se resta casi toda.
    refl = dictionary(["Sin pieza", "Rojo", "Verde", "Azul", "Amarillo", "Blanco", "Negro"], ...
        {[0.003 0.003 0.003], [0.70 0.12 0.10], [0.15 0.55 0.20], [0.10 0.18 0.62], [0.75 0.65 0.15], [0.85 0.85 0.85], [0.06 0.06 0.06]});
    if isKey(refl, color), rr = refl{color}; else, rr = [0.4 0.4 0.4]; end
    led = [1.25 1.0 0.7];                                    % LED algo rojizo
    k = 9 * t_ms * g / 4;
    if color == "Sin pieza"
        cuarto = 900 * (1 + 0.6 * sin(i / 9)) * [1 1 0.9];  % luz del cuarto variable
    else
        cuarto = 25 * [1 1 0.9];                            % la pieza tapa casi toda la luz
    end
    amb = cuarto * t_ms / 153.6 .* (1 + 0.05 * randn(1, 3));
    rgb_led = k * rr .* led .* (1 + 0.01 * randn(1, 3)) + 2 * randn(1, 3);
    rgb_led = rgb_led + 0.03 * amb .* randn(1, 3);           % la resta no es perfecta
    crgb = max(round([sum(rgb_led) * 0.95 + 3 * randn, rgb_led]), 0);
    amb = round([sum(amb) * 0.95, amb]);
end

function esperar(cfg, msg)
    fprintf('\n%s\n', msg);
    if ~cfg.simular, input('', 's'); end
end

function c = colorDeGrafica(nombres)
    tabla = dictionary(["Sin pieza", "Rojo", "Verde", "Azul", "Amarillo", "Blanco", "Negro"], ...
        {[0.6 0.6 0.6], [0.85 0.15 0.15], [0.15 0.65 0.2], [0.15 0.3 0.85], [0.95 0.8 0.1], [0.75 0.75 0.75], [0.1 0.1 0.1]});
    c = zeros(numel(nombres), 3);
    for i = 1:numel(nombres)
        if isKey(tabla, nombres(i)), c(i, :) = tabla{nombres(i)}; else, c(i, :) = rand(1, 3); end
    end
end

function f = nuevaFigura(nombre, pos)
    % Figuras en tema claro para que se lean bien en el informe
    f = figure('Name', nombre, 'Color', 'w', 'Position', pos);
    try
        f.Theme = "light";
    catch
    end
end

function v = ifelse(cond, a, b)
    if cond, v = a; else, v = b; end
end
