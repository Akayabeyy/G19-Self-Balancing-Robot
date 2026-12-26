"""45–55 ms aralığında ek gecikme deneyi."""
from design_twin import trial, MODES, SEEDS, DELAY_FIELDS, save_csv
from pathlib import Path

def main():
    rows = []
    for delay in (45, 50, 55):
        for mode in MODES:
            group = []
            for seed in SEEDS:
                t = trial(mode, 'delay', seed, delay_override=delay)
                group.append(dict(zip(DELAY_FIELDS,[mode,seed,delay,t[3],t[4],t[6],t[16],t[9],t[17]])))
            print(delay, mode, sum(not r['fell'] for r in group))
            rows.extend(group)
    save_csv(rows, DELAY_FIELDS, Path(__file__).resolve().parents[1]/'results'/'EkGecikme.csv')

if __name__ == '__main__':
    main()
