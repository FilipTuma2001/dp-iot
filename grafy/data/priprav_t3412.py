"""Připraví data/t3412_pridel.csv pro obr. 4.3 (požadovaná a přidělená T3412).

Vstup: export z dp-iot (tools/export_dat.py) -- range_probe.csv (režim C
uvnitř profilu P) a snapshot.csv (režim B). Výstup obsahuje jen PLMN, RAT,
požadovanou a přidělenou hodnotu a počet výskytů (bez identifikátorů buňky,
polohy a zařízení).

Spuštění (z kořene dp-iot-text):
    python data/priprav_t3412.py ../dp-iot/data
"""
import csv, os, sys
from collections import Counter

src = sys.argv[1] if len(sys.argv) > 1 else os.path.join('..', 'dp-iot', 'data')
cil = os.path.join(os.path.dirname(os.path.abspath(__file__)), 't3412_pridel.csv')


def cislo(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def zaznam(zdroj, plmn, rat, req, gr, nw, clamp, legacy, cas):
    req, gr = cislo(req), cislo(gr)
    if req is None:
        return None
    if clamp == 'rejected' or nw == 'false':
        stav, gr = 'odmitnuto', None
    elif nw == 'true' and gr is not None:
        stav = 'prijato' if abs(gr - req) < 0.5 else 'posunuto'
    else:
        return None                       # bez odpovědi sítě: nevykreslovat
    return (plmn, rat, zdroj, int(req), '' if gr is None else int(gr), stav,
            1 if legacy == 'true' else 0), cas[:10]


body, casy = Counter(), []
with open(os.path.join(src, 'range_probe.csv'), encoding='utf-8') as f:
    for r in csv.DictReader(f):
        if r.get('skipped') == 'true' or r.get('param') not in ('psm_tau', 'psm_act'):
            continue
        if r.get('why') == 'camped_no_granted':      # modul odpověď sítě nezachytil
            continue
        z = zaznam('profil', r['plmn'], r['rat'], r['req_tau_s'], r['granted_tau_s'],
                   r['nw_granted'], r['clamp'], r['tau_legacy'], r['_time'])
        if z:
            body[z[0]] += 1; casy.append(z[1])
with open(os.path.join(src, 'snapshot.csv'), encoding='utf-8') as f:
    for r in csv.DictReader(f):
        z = zaznam('rezim_b', r['plmn'], r['rat'], r['psm.req_tau_s'], r['psm.granted_tau_s'],
                   r['psm.nw_granted'], '', r['psm.tau_legacy'], r['_time'])
        if z:
            body[z[0]] += 1; casy.append(z[1])

with open(cil, 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f)
    w.writerow(['plmn', 'rat', 'zdroj', 'req_s', 'granted_s', 'stav', 'legacy', 'n'])
    for k in sorted(body, key=lambda k: (k[0], k[1], k[2], k[3], str(k[4]))):
        w.writerow(list(k) + [body[k]])
print('%s: %d bodů, %d měření, %s až %s' % (cil, len(body), sum(body.values()), min(casy), max(casy)))
