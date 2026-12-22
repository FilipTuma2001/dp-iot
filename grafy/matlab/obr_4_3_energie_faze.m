%OBR_4_3_ENERGIE_FAZE  Obr. 4.3 -- energie fází jednoho cyklu režimu A.
%   Vodorovné skládané sloupce, jeden na kombinaci PLMN x RAT. Fáze přenosu
%   (TLS, MQTT, publish, ukončení) šedě, čekání do uvolnění spojení modře.
%   Data: data/energie_faze.csv -- mediány pwr.ph.*_mj z telemetrie FW 12.2
%         (dp-iot data/telemetry.csv, export 6. 12. 2026, cykly 28. 11. až
%         6. 12. 2026, n = 232 až 258 na kombinaci; jen cykly, které mají
%         fáze tls, pub, close a tail).
%         Fázi kratší než 0,3 s firmware nehlásí (vzorky 10 Hz). Na Cat-M je
%         to skoro vždy MQTT, proto je její energie v CSV dopočtená v každém
%         cyklu jako pwr.e_tx_mj - (tls + pub + close); na NB-IoT to dává
%         přesně hlášenou hodnotu. Doba MQTT na Cat-M v CSV chybí.
%         Energie celého kitu z INA219 v 5V větvi, ne samotného modulu.
%         Popisek na konci sloupce = součet mediánů fází (= délka sloupce).
%   Výstup: obrazky/obr_4_3_energie_faze.pdf
%
%   Spuštění: v MATLABu otevřít složku matlab/ a zadat  obr_4_3_energie_faze

clear; close all;
s = dp_styl();

koren = fileparts(fileparts(mfilename('fullpath')));
d = readtable(fullfile(koren, 'data', 'energie_faze.csv'), 'TextType', 'string', ...
              'Delimiter', ',', 'ReadVariableNames', true);
d.plmn = string(d.plmn);

faze   = ["tls", "mqtt", "pub", "close", "tail"];
popisy = ["TLS", "MQTT", "publish", "ukončení", "čekání na uvolnění"];
barvy  = [0.35 0.35 0.35; 0.55 0.55 0.55; 0.72 0.72 0.72; 0.86 0.86 0.86; s.barva.treti];

komb = unique(d(:, {'plmn', 'rat'}), 'rows', 'stable');
nk = height(komb);
E = zeros(nk, numel(faze));
lab = strings(nk, 1);
for i = 1:nk
    k = dp_kombinace(komb.plmn(i), komb.rat(i));
    r = d(d.plmn == komb.plmn(i) & d.rat == komb.rat(i), :);
    lab(i) = k.popis;                                 % n je v popisku obrázku
    fprintf('%s: n = %d\n', k.popis, max(r.n));
    for j = 1:numel(faze)
        m = r.e_mj(r.faze == faze(j));
        if ~isempty(m), E(i, j) = m / 1000; end      % mJ -> J
    end
end

[fig, ax] = dp_obr(s.sirka, max(s.vyska_nizka, 2.0 + 1.2 * nk));
b = barh(ax, 1:nk, E, 0.55, 'stacked', 'EdgeColor', s.barva.osy, 'LineWidth', s.cara_tenka);
for j = 1:numel(b), b(j).FaceColor = barvy(j, :); end
yticks(ax, 1:nk);  yticklabels(ax, lab);  set(ax, 'YDir', 'reverse', 'YGrid', 'off');
ylim(ax, [0.5 nk + 0.5]);
xlabel(ax, '{\it E} [J]');
% legenda vpravo nahoře uvnitř os (dp_ulozit text mimo osy ořízne); místo
% nad krátkými sloupci T-Mobile CZ, nejdelší sloupec (Vodafone CZ, NB-IoT)
% je až třetí, pod legendou. Kdyby legenda zasahovala do sloupce, zvětšit
% koeficient u xlim (1.25 -> 1.4).
xlim(ax, [0 ceil(1.25 * max(sum(E, 2)))]);
legend(ax, b, popisy, 'Location', 'northeast', ...
       'FontSize', s.vel_osy, 'FontName', s.pismo, 'EdgeColor', s.barva.mrizka);

% součet na konci sloupce
for i = 1:nk
    text(ax, sum(E(i, :)) + 0.15, i, strrep(sprintf('%.1f J', sum(E(i, :))), '.', ','), ...
         'FontName', s.pismo, 'FontSize', s.vel_osy, 'Color', s.barva.text, ...
         'VerticalAlignment', 'middle');
end

dp_ulozit(fig, 'obr_4_3_energie_faze');
