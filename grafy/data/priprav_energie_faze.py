"""Připraví data/energie_faze.csv pro obr. 4.3 (energie fází cyklu režimu A).

Vstup: telemetry.csv z exportu dp-iot, jen firmware 12.2 (fáze pwr.ph.*).
Bere cykly, které mají fáze tls, pub, close a tail. Energii MQTT dopočte
v každém cyklu jako pwr.e_tx_mj - (tls + pub + close): na Cat-M firmware
fázi kratší než 0,3 s nehlásí, na NB-IoT to dává hlášenou hodnotu.
Zprávy s plmn = unknown (síť nepotvrzena, camped_plmn známé) se přiřadí
podle camped_plmn. Výstup: mediány po kombinacích a fázích.

Spuštění (z kořene dp-iot-text):
    python data/priprav_energie_faze.py ../dp-iot/data
"""
import os, sys
import pandas as pd

src = sys.argv[1] if len(sys.argv) > 1 else os.path.join('..', 'dp-iot', 'data')
cil = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'energie_faze.csv')

t = pd.read_csv(os.path.join(src, 'telemetry.csv'), low_memory=False)
t = t[t['ops.fw'].astype(str) == '12.2'].copy()
nezn = t['plmn'].astype(str) == 'unknown'
t.loc[nezn, 'plmn'] = t.loc[nezn, 'camped_plmn'].astype('Int64').astype(str)
t['plmn'] = t['plmn'].astype(str).str.replace(r'\.0$', '', regex=True)

need = ['pwr.ph.%s_mj' % f for f in ('tls', 'pub', 'close', 'tail')]
c = t.dropna(subset=need + ['pwr.e_tx_mj']).copy()
c['pwr.ph.mqtt_mj'] = c['pwr.e_tx_mj'] - c[need[:3]].sum(axis=1)

rows = []
for (p, r), g in c.groupby(['plmn', 'rat'], sort=False):
    for f in ('tls', 'mqtt', 'pub', 'close', 'tail'):
        ts = g['pwr.ph.%s_s' % f].median() if f != 'mqtt' or r == 'nbiot' else None
        rows.append(dict(plmn=p, rat=r, faze=f, e_mj=round(g['pwr.ph.%s_mj' % f].median(), 1),
                         t_s='' if ts is None or pd.isna(ts) else round(ts, 2), n=len(g)))
poradi = {('23001', 'nbiot'): 0, ('23001', 'catm'): 1, ('23003', 'nbiot'): 2, ('23003', 'catm'): 3}
out = pd.DataFrame(rows)
out['k'] = [poradi.get((a, b), 9) for a, b in zip(out.plmn, out.rat)]
out = out.sort_values('k', kind='stable').drop(columns='k')
out.to_csv(cil, index=False)
print('%s: %s až %s, n = %d až %d' % (cil, str(c['_time'].min())[:10], str(c['_time'].max())[:10],
                                       out.n.min(), out.n.max()))
