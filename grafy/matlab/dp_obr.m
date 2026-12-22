function [fig, ax] = dp_obr(sirka, vyska)
%DP_OBR Nový obrázek a osy ve stylu práce.
%   [fig, ax] = dp_obr()               15 x 6,5 cm
%   [fig, ax] = dp_obr(sirka, vyska)   rozměr v cm (viz dp_styl)
%
%   Graf nemá titulek -- název nese \caption v LaTeXu.

    s = dp_styl();
    if nargin < 1 || isempty(sirka), sirka = s.sirka; end
    if nargin < 2 || isempty(vyska), vyska = s.vyska; end

    fig = figure('Units', 'centimeters', 'Position', [2 2 sirka vyska], ...
                 'Color', 'w', 'InvertHardcopy', 'off');
    ax = axes(fig);
    hold(ax, 'on');
    box(ax, 'on');
    set(ax, 'FontName', s.pismo, 'FontSize', s.vel_osy, ...
            'LabelFontSizeMultiplier', s.vel / s.vel_osy, ...
            'LineWidth', s.cara_tenka, 'TickDir', 'out', 'TickLength', [0.008 0.008], ...
            'XColor', s.barva.osy, 'YColor', s.barva.osy, ...
            'XGrid', 'on', 'YGrid', 'on', 'GridColor', s.barva.mrizka, 'GridAlpha', 1, ...
            'GridLineStyle', '-', 'Layer', 'bottom', 'TickLabelInterpreter', 'tex');
end
