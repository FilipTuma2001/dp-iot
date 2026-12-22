function k = dp_kombinace(plmn, rat)
%DP_KOMBINACE Barva, styl čáry, značka a popisek pro kombinaci PLMN x RAT.
%   k = dp_kombinace('23001', 'nbiot')
%   Stejná kombinace má ve všech grafech práce stejný vzhled:
%   barva = operátor, čára a značka = technologie.

    s = dp_styl();
    switch char(plmn)
        case '23001', k.barva = s.barva.tmcz; op = 'T-Mobile CZ';
        case '23003', k.barva = s.barva.vf;   op = 'Vodafone CZ';
        otherwise,    k.barva = s.barva.treti; op = char(plmn);  % další operátoři: treti, ctvrta
    end
    switch lower(char(rat))
        case 'nbiot', k.cara = s.styl.nbiot; k.znacka = s.zn.nbiot; tech = 'NB-IoT';
        case 'catm',  k.cara = s.styl.catm;  k.znacka = s.zn.catm;  tech = 'Cat-M';
        otherwise,    k.cara = ':';          k.znacka = 'd';        tech = char(rat);
    end
    k.popis = sprintf('%s, %s', op, tech);
end
