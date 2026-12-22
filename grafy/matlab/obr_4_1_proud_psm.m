%OBR_4_1_PROUD_PSM  Obr. 4.1 -- odběr prototypu při přechodu do PSM.
%   T-Mobile CZ (23001), NB-IoT, požadavek T3412 = 4200 s, T3324 = 30 s.
%   Data: data/proud_psm_tmcz_nb.csv -- výřez 0 až 90 s z dp-iot
%         logs/tmcz_psm_4200_30.csv (INA219 v 5V větvi kitu, okna 100 ms:
%         střední hodnota mean_mA a maximum max_mA).
%   URC:  logs/tmcz_psm_4200_30_urc.txt
%         5,1 s  +QCSCON: 1,0 a +QPSMTIMER: 4200,30;  35,9 s  PSM POWER DOWN
%   Výstup: obrazky/obr_4_1_proud_psm.pdf
%
%   Rozvržení: všechny popisky uvnitř os (dp_ulozit roztáhne osy na 15 cm).
%   Horní pás nad 160 mA nese URC u hranic stavů, názvy stavů jsou dole,
%   kde je v grafu volné místo. Legenda je vpravo uprostřed (Location east),
%   aby nepřekrývala popisek PSM POWER DOWN v horním pásu.
%
%   Spuštění: v MATLABu otevřít složku matlab/ a zadat  obr_4_1_proud_psm

clear; close all;
s = dp_styl();
k = dp_kombinace('23001', 'nbiot');      % barva podle operátora, čára podle RAT

koren = fileparts(fileparts(mfilename('fullpath')));
d = readtable(fullfile(koren, 'data', 'proud_psm_tmcz_nb.csv'));

t_rrc = 5.1;    % uvolnění RRC (+QCSCON: 1,0)
t_psm = 35.9;   % vstup do PSM (PSM POWER DOWN)
ymax  = 175;    % 0-160 data, 160-175 pás pro URC

[fig, ax] = dp_obr(s.sirka, s.vyska);

% hranice stavů
xline(ax, [t_rrc t_psm], '--', 'Color', s.barva.hranice, 'LineWidth', s.cara_tenka, ...
      'HandleVisibility', 'off');

% průběhy: nejdřív pomocné maximum, navrch střední hodnota
h_max = plot(ax, d.t_s, d.max_mA, '-', 'Color', s.barva.seda, 'LineWidth', s.cara_tenka);
h_str = plot(ax, d.t_s, d.mean_mA, k.cara, 'Color', k.barva, 'LineWidth', s.cara);

xlim(ax, [0 90]);  ylim(ax, [0 ymax]);
xticks(ax, 0:10:90);  yticks(ax, 0:20:160);
xlabel(ax, '{\it t} [s]');
ylabel(ax, '{\it I} [mA]');

% legenda vpravo uprostřed: nahoře by překryla popisek PSM POWER DOWN,
% vpravo od 36 s je nad klidovým odběrem volné místo
legend(ax, [h_str h_max], {'střední hodnota v okně 100 ms', 'maximum v okně 100 ms'}, ...
       'Location', 'east', 'FontSize', s.vel_osy, 'FontName', s.pismo, ...
       'EdgeColor', s.barva.mrizka);

txt = @(x, y, str, varargin) text(ax, x, y, str, 'FontName', s.pismo, ...
          'FontSize', s.vel_osy, 'Color', s.barva.text, varargin{:});

% URC v horním pásu, od hranice doprava
urc = @(x, str) text(ax, x + 0.6, 167.5, str, 'FontName', s.pismo, ...
          'FontSize', s.vel_mala, 'Color', s.barva.hranice, 'Interpreter', 'none', ...
          'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle');
urc(t_rrc, '+QCSCON: 1,0');
urc(t_psm, 'PSM POWER DOWN');

% názvy stavů dole, kde je volno
txt(t_rrc/2, 8, 'RRC Connected', 'Rotation', 90, ...
    'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle');
txt((t_rrc + t_psm)/2, 24, 'RRC Idle, {\itT}3324 = 30 s', 'HorizontalAlignment', 'center');

% PSM a klidový odběr sestavy (znak ≈ v písmu LM Roman není, proto slovně)
podlaha = median(d.mean_mA(d.t_s > t_psm + 1));
txt(63, 44, 'PSM', 'HorizontalAlignment', 'center');
txt(63, 29, sprintf('klidový odběr sestavy %s mA (medián)', ...
    strrep(sprintf('%.1f', podlaha), '.', ',')), 'HorizontalAlignment', 'center');

dp_ulozit(fig, 'obr_4_1_proud_psm');
