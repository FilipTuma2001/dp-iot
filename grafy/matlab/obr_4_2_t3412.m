%OBR_4_2_T3412  Obr. 4.2 -- požadovaná a přidělená T3412 podle kombinace.
%   Čtyři panely (T-Mobile CZ nahoře, Vodafone CZ dole; NB-IoT vlevo,
%   Cat-M vpravo), obě osy logaritmické. Čárkovaná diagonála = síť přijala
%   požadavek beze změny; bod nad ní = síť přidělila delší hodnotu, pod ní
%   kratší. Plné značky = profil sítě (režim C uvnitř P), kroužky = režim B
%   (vždy požadavek 70 min) větším kroužkem navrch. Stejný bod z více měření
%   se kreslí jednou. T3412 je název časovače, proto v popiscích stojatě.
%   Panel bez bodů = síť PSM na žádný požadavek nepřidělila. U požadavku
%   70 min s více než dvěma různými odpověďmi popisek s jejich rozsahem
%   (nad body). Název kombinace vpravo dole.
%
%   Data: data/t3412_pridel.csv -- připraví data/priprav_t3412.py z exportu
%         dp-iot (range_probe.csv a snapshot.csv), sloupce plmn, rat, zdroj
%         (profil | rezim_b), req_s, granted_s, stav (prijato | posunuto |
%         odmitnuto), legacy (síť odpověděla původním T3412), n.
%   Výstup: obrazky/obr_4_2_t3412.pdf
%
%   Spuštění: v MATLABu otevřít složku matlab/ a zadat  obr_4_2_t3412

clear; close all;
s = dp_styl();

koren = fileparts(fileparts(mfilename('fullpath')));
d = readtable(fullfile(koren, 'data', 't3412_pridel.csv'), 'TextType', 'string', ...
              'Delimiter', ',', 'ReadVariableNames', true);
d.plmn = string(d.plmn);
d.rat  = string(d.rat);

komb = ["23001" "nbiot"; "23001" "catm"; "23003" "nbiot"; "23003" "catm"];
lim  = [1 1e7];                                   % 1 s až 116 d
tick = [1 60 3600 86400 30*86400];
tlab = {'1 s', '1 min', '1 h', '1 d', '30 d'};
vel_zn = s.znacka + 1.5;

fig = figure('Units', 'centimeters', 'Position', [2 2 s.sirka 10.5], ...
             'Color', 'w', 'InvertHardcopy', 'off');
t = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

for i = 1:size(komb, 1)
    ax = nexttile(t);
    hold(ax, 'on');  box(ax, 'on');
    set(ax, 'XScale', 'log', 'YScale', 'log', ...
            'FontName', s.pismo, 'FontSize', s.vel_osy, ...
            'LineWidth', s.cara_tenka, 'TickDir', 'out', 'TickLength', [0.012 0.012], ...
            'XColor', s.barva.osy, 'YColor', s.barva.osy, ...
            'XGrid', 'on', 'YGrid', 'on', 'XMinorGrid', 'off', 'YMinorGrid', 'off', ...
            'XMinorTick', 'off', 'YMinorTick', 'off', ...
            'GridColor', s.barva.mrizka, 'GridAlpha', 1, 'GridLineStyle', '-', ...
            'Layer', 'bottom', 'TickLabelInterpreter', 'tex');
    k = dp_kombinace(komb(i, 1), komb(i, 2));

    hD = plot(ax, lim, lim, '--', 'Color', s.barva.seda, 'LineWidth', s.cara_tenka);

    r  = d(d.plmn == komb(i, 1) & d.rat == komb(i, 2), :);
    ok = r.stav ~= "odmitnuto";
    pr = ok & r.zdroj == "profil";
    rb = ok & r.zdroj == "rezim_b";
    % profil plnou značkou, režim B větším kroužkem navrch: kde obojí dalo
    % stejnou hodnotu, je kroužek kolem plné značky; jinak samotný kroužek
    plot(ax, r.req_s(pr), r.granted_s(pr), 'LineStyle', 'none', 'Marker', k.znacka, ...
         'MarkerSize', vel_zn, 'MarkerEdgeColor', k.barva, 'MarkerFaceColor', k.barva);
    plot(ax, r.req_s(rb), r.granted_s(rb), 'LineStyle', 'none', 'Marker', k.znacka, ...
         'MarkerSize', vel_zn + 3.5, 'MarkerEdgeColor', k.barva, 'MarkerFaceColor', 'none', ...
         'LineWidth', s.cara);
    fprintf('%s: %d bodů, %d měření, %d odmítnutých\n', k.popis, sum(ok), ...
            sum(r.n(ok)), sum(r.n(~ok)));

    % proměnlivé přidělení (Vodafone CZ, Cat-M): stejný požadavek 70 min,
    % různé odpovědi -- na logaritmické ose splývají, proto rozsah popiskem
    g = unique(r.granted_s(ok & r.req_s == 4200));
    if numel(g) > 2
        slovo = 'hodnot';  if numel(g) < 5, slovo = 'hodnoty'; end
        text(ax, 4200, max(g) * 4, ...
             sprintf('%d %s\n%d až %d min', numel(g), slovo, round(min(g) / 60), round(max(g) / 60)), ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
             'FontName', s.pismo, 'FontSize', s.vel_osy, 'Color', s.barva.text);
    end

    if isempty(r)
        text(ax, 3e3, 10, 'bez dat', 'HorizontalAlignment', 'center', ...
             'FontName', s.pismo, 'FontSize', s.vel_osy, 'Color', s.barva.seda);
    elseif ~any(ok)
        text(ax, 2, 3e4, 'síť PSM nepřidělila', 'HorizontalAlignment', 'left', ...
             'FontName', s.pismo, 'FontSize', s.vel_osy, 'Color', s.barva.text);
    end

    % název kombinace vpravo dole uvnitř panelu: pod diagonálou (síť přidělí
    % kratší, než se žádá) nejsou u velkých požadavků žádné body
    text(ax, 7e6, 2.2, k.popis, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', ...
         'FontName', s.pismo, 'FontSize', s.vel, 'Color', k.barva);

    xlim(ax, lim);  ylim(ax, lim);
    xticks(ax, tick);  yticks(ax, tick);
    if i <= 2, xticklabels(ax, {}); else, xticklabels(ax, tlab); end
    if mod(i, 2) == 0, yticklabels(ax, {}); else, yticklabels(ax, tlab); end
    if i == 1, ax1 = ax; end
end

xlabel(t, 'požadovaný T3412', 'FontName', s.pismo, 'FontSize', s.vel);
ylabel(t, 'přidělený T3412', 'FontName', s.pismo, 'FontSize', s.vel);

% společná legenda nad panely (šedé značky = druh měření, ne kombinace)
hP = plot(ax1, NaN, NaN, 'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', vel_zn, ...
          'MarkerEdgeColor', s.barva.osy, 'MarkerFaceColor', s.barva.osy);
hB = plot(ax1, NaN, NaN, 'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', vel_zn + 3.5, ...
          'MarkerEdgeColor', s.barva.osy, 'MarkerFaceColor', 'none', 'LineWidth', s.cara);
hD = plot(ax1, NaN, NaN, '--', 'Color', s.barva.seda, 'LineWidth', s.cara_tenka);
lg = legend(ax1, [hP hB hD], {'profil sítě', 'režim B', 'přijato beze změny'}, ...
            'Orientation', 'horizontal', 'FontName', s.pismo, 'FontSize', s.vel_osy, ...
            'EdgeColor', s.barva.mrizka);
lg.Layout.Tile = 'north';      % nad panely, osa x zůstane dole

dp_ulozit(fig, 'obr_4_2_t3412');
