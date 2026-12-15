# Worm-like chemotaxis on the zombiebubble swarm

Does coupling *C. elegans*-like agents by flocking forces, or letting them share
what they sense, change how well they find (or avoid) a source?

- [`PROTOCOL.md`](PROTOCOL.md): model, parameters, hypotheses, fixed before the run.
- [`RESULTS.md`](RESULTS.md), `results.csv`: all registered conditions.
- [`EXPLORATORY.md`](EXPLORATORY.md): post-hoc separation of the three forces.

## Run

```sh
zig build pip-lib -Doptimize=ReleaseSafe      # Zig 0.15.2
cp zig-out/lib/libzombiebubble.so zombiebubble/
pip install numpy pytest
export PYTHONPATH=$PWD
python3 -m pytest experiments/worm_chemotaxis
python3 experiments/worm_chemotaxis/run.py       # about 2 minutes
python3 experiments/worm_chemotaxis/explore.py   # about 30 seconds
```

## Findings

Chemotaxis index, mean of 40 plates:

| Agents | Attraction | Avoidance |
| --- | --- | --- |
| no response | 0.00 | 0.00 |
| pirouette only | 0.46 | -0.09 |
| weathervane only | 0.09 | -0.04 |
| both | 0.56 | -0.10 |
| both, three forces, k = 0.003 | 0.73 | -0.11 |
| both, sharing alpha = 0.5, no forces | 0.46 | -0.10 |

| Hypothesis | Outcome |
| --- | --- |
| H0: no response gives no index | Consistent with the data. |
| H1: both responses beat each one alone | Holds for attraction. For avoidance, "both" is not distinguishable from "pirouette only". |
| H2: flocking changes the index | Raises it for attraction at every `k`. For avoidance only the strongest `k` differs, and it weakens avoidance. |
| H3: sharing changes the index | Lowers it for attraction. For avoidance, one of four conditions differs slightly. |

Post hoc: cohesion alone accounts for most of the gain (0.70 at `k = 0.003`,
0.95 at `k = 0.01`), alignment for a little, separation for none. This was not
predicted and needs a registered replication.

## Limits

- **`alpha = 1.0` is not sharing.** With the edge weights used here it replaces
  an agent's own signal by the mean of its neighbours' (two neighbours swap
  values). This was a flaw of the protocol; read `alpha = 0.5` as the sharing
  condition.
- At `k >= 0.01` most of the plate moves as one cluster, so a plate behaves like
  a single individual and the spread between plates grows.
- Cohesion without separation lets point agents overlap, which worms cannot do.
- The index is not symmetric: attraction gathers agents into the counted disc,
  avoidance spreads them, so the two signs cannot be compared by magnitude.
- The avoidance model is a sign reversal, and the pirouette exit heading is
  uniform (see the protocol).
- The social layer is an assumption. Nothing here is fitted to, or compared
  with, data on groups of worms.
- `explore.py` needed a per-force ratio in `model.py`, added after the
  registered run. The registered results were rerun and are identical.

## Next

1. Register the cohesion effect and repeat it with new seeds, with a minimum
   body distance.
2. Replace cohesion by the neighbour-taxis, reversal and speed rules of the
   aggregation model of Ding et al. (eLife 8:e43318, 2019).
