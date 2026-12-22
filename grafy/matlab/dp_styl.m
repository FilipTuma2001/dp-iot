function s = dp_styl()
%DP_STYL Společný styl všech grafů diplomové práce.
%   s = dp_styl() vrátí strukturu s rozměry, písmem, barvami a čarami.
%   Měnit jen tady, ať všechny grafy zůstanou jednotné.
%
%   Rozměry vycházejí ze šablony FEKT: \textwidth = 150 mm, základní
%   písmo 12 pt Latin Modern. Obrázek se do LaTeXu vkládá v přirozené
%   velikosti (bez width=...), takže písmo v grafu má vždy stejnou velikost.

    % --- rozměry [cm] ------------------------------------------------------
    s.sirka      = 15.0;   % přes celou šířku textu
    s.sirka_pul  = 7.3;    % dva grafy vedle sebe
    s.vyska      = 6.5;    % běžná výška
    s.vyska_nizka = 4.5;   % nízký graf (časová osa, schematický průběh)

    % --- písmo -------------------------------------------------------------
    % Latin Modern = písmo textu práce (optická velikost 10 pro 9-10 pt).
    % MATLAB nevidí OpenType s obrysy CFF (soubory .otf z GUST), proto se
    % používá TrueType převod "LM Roman 10 TT" (LMRoman10TT-Regular.ttf
    % a -Italic.ttf, instalovat pro všechny uživatele, pak restart MATLABu).
    % Bere se první nainstalované písmo ze seznamu (viz konec souboru).
    s.pismo      = vyber_pismo({'LM Roman 10 TT', 'LM Roman 10', 'Latin Modern Roman', 'CMU Serif'});
    s.vel        = 10;     % popisky os, legenda, texty v grafu [pt]
    s.vel_osy    = 9;      % čísla na osách [pt]
    s.vel_mala   = 8;      % drobné poznámky (URC, značky) [pt]

    % --- čáry [pt] ---------------------------------------------------------
    s.cara       = 1.0;    % hlavní průběh
    s.cara_tenka = 0.5;    % pomocný průběh, mřížka, osy
    s.znacka     = 4;      % velikost značky

    % --- barvy -------------------------------------------------------------
    % Barva = operátor (podle barev značek), styl čáry a značka = technologie
    % (viz dp_kombinace). T-Mobile má přesně firemní magentu; červená Vodafonu
    % je ztmavená z #e60000, jinak by se od magenty nedala spolehlivě rozlišit
    % (ověřeno validátorem palety: normální vidění dE 17,3, barvoslepost dE 14,6).
    s.barva.tmcz   = hex2rgb('#e20074');  % T-Mobile CZ (23001), magenta
    s.barva.vf     = hex2rgb('#a80000');  % Vodafone CZ (23003), tmavě červená
    s.barva.treti  = hex2rgb('#2a78d6');  % další operátor (zahraničí), modrá
    s.barva.ctvrta = hex2rgb('#1baf7a');  % další operátor, zelená
    s.barva.seda   = hex2rgb('#9e9e9e');  % pomocný průběh (např. maximum v okně)
    s.barva.mrizka = hex2rgb('#e0e0e0');
    s.barva.osy    = hex2rgb('#262626');
    s.barva.text   = hex2rgb('#1a1a1a');
    s.barva.hranice = hex2rgb('#595959'); % svislé čáry hranic stavů

    % --- styl technologie --------------------------------------------------
    s.styl.nbiot = '-';   s.zn.nbiot = 'o';
    s.styl.catm  = '--';  s.zn.catm  = 's';

end

function p = vyber_pismo(kandidati)
    % Vybere první nainstalované písmo; výsledek si pamatuje (listfonts je pomalé).
    persistent vybrane
    if ~isempty(vybrane), p = vybrane; return; end
    nalez = find(ismember(lower(kandidati), lower(listfonts)), 1);
    if isempty(nalez)
        p = kandidati{1};
        f = listfonts;
        podobna = f(contains(lower(f), {'lm ', 'latin', 'cmu'}));
        warning('dp_styl:pismo', ['MATLAB nevidí žádné z písem: %s. ', ...
            'Použije náhradní a graf nebude sedět k textu práce. ', ...
            'Písmo instalovat pro všechny uživatele a MATLAB restartovat. ', ...
            'Podobná písma, která MATLAB vidí: %s'], strjoin(kandidati, ', '), ...
            strjoin(podobna, ', '));
    else
        p = kandidati{nalez};
        fprintf('dp_styl: písmo %s\n', p);
    end
    vybrane = p;
end

function c = hex2rgb(h)
    h = char(h); if h(1) == '#', h = h(2:end); end
    c = double([hex2dec(h(1:2)) hex2dec(h(3:4)) hex2dec(h(5:6))]) / 255;
end
