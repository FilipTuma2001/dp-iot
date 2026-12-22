function dp_ulozit(fig, nazev)
%DP_ULOZIT Uloží obrázek jako vektorové PDF do složky obrazky/.
%   dp_ulozit(fig, 'obr_4_1_proud_psm')  ->  obrazky/obr_4_1_proud_psm.pdf
%
%   Před uložením převede čísla na lineárních osách na desetinnou čárku
%   a od 10 000 je odsadí mezerou (14 400). V LaTeXu vkládat bez width:
%       \includegraphics{obrazky/obr_4_1_proud_psm}

    koren = fileparts(fileparts(mfilename('fullpath')));
    cil = fullfile(koren, 'obrazky', [nazev '.pdf']);

    drawnow;
    osy = findall(fig, 'Type', 'axes');

    % Jedny osy: roztáhnout přes celý obrázek (exportgraphics ořízne bílé okraje,
    % bez roztažení by graf vyšel užší než 15 cm). Všechny popisky musí být
    % uvnitř os -- text mimo osy by se ořízl.
    if isscalar(osy)
        osy.Units = 'normalized';
        ti = osy.TightInset;  okraj = 0.004;
        osy.Position = [ti(1) + okraj, ti(2) + okraj, ...
                        1 - ti(1) - ti(3) - 2*okraj, 1 - ti(2) - ti(4) - 2*okraj];
        drawnow;
    end

    % jen automatické popisky -- vlastní text (např. názvy kombinací
    % u sloupcového grafu, yticklabels) se nepřepisuje
    for a = reshape(osy, 1, [])
        if strcmp(a.XScale, 'linear') && strcmp(a.XTickLabelMode, 'auto')
            a.XTick = a.XTick; a.XTickLabel = cisla(a.XTick);
        end
        if strcmp(a.YScale, 'linear') && strcmp(a.YTickLabelMode, 'auto')
            a.YTick = a.YTick; a.YTickLabel = cisla(a.YTick);
        end
    end

    exportgraphics(fig, cil, 'ContentType', 'vector', 'BackgroundColor', 'white');
    fprintf('Uloženo: %s\n', cil);
end

function c = cisla(v)
    c = arrayfun(@cislo, v, 'UniformOutput', false);
end

function t = cislo(x)
    if abs(x - round(x)) < 1e-9
        t = sprintf('%d', round(x));
    else
        t = regexprep(sprintf('%.3f', x), '0+$', '');
    end
    t = strrep(t, '.', ',');
    % tisíce oddělit mezerou až od 10 000 (čtyřmístná čísla zůstávají celá)
    cela = regexp(t, '^-?\d+', 'match', 'once');
    if numel(strrep(cela, '-', '')) >= 5
        zbytek = t(numel(cela)+1:end);
        znam = ''; if cela(1) == '-', znam = '-'; cela = cela(2:end); end
        cela = fliplr(regexprep(fliplr(cela), '(\d{3})(?=\d)', '$1 '));
        t = [znam cela zbytek];
    end
end
