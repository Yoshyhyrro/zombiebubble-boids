# Protocol: worm-like chemotaxis on the zombiebubble swarm

This file was written and committed before the conditions below were run.

## Question

Does a point-agent model of *C. elegans* salt chemotaxis keep, gain or lose
efficiency when the agents are coupled by zombiebubble's flocking forces, or
when they share what they sense over the graph Laplacian?

## Single-agent model

Re-implementation of the point model of Iino and Yoshida, "Parallel use of two
behavioral mechanisms for chemotaxis in *Caenorhabditis elegans*",
J. Neurosci. 29 (2009) 5370 (<https://pmc.ncbi.nlm.nih.gov/articles/PMC6665864>).

| Quantity | Value |
| --- | --- |
| Update interval | 0.6 s |
| Speed | 0.12 mm/s, constant |
| Random curving | normal, SD 32.3 deg/mm, new value every 12 s, linear in between |
| Weathervane bias | 12.7 (deg/mm) per (mM/mm) of the gradient normal to the heading |
| Pirouette rate, basal | 0.0197 /s |
| Pirouette rate, responsive | 0.023 / (0.40 + exp(140 dC/dt)) + 0.0033 /s |
| Salt field | two spots of 2.5 umol NaCl, 19 h and 4 h old, D = 1.5e-3 mm2/s, agar 1.8 mm |

Deviations from the paper:

- The heading after a pirouette is uniform. The paper biases it by the bearing
  of the source, using a distribution published only as a figure. This should
  lower the efficiency of the model.
- Avoidance is modelled by reversing the sign of both responses. The paper
  reports such a reversal after salt conditioning, but with a weaker pirouette
  response; the magnitude is not reproduced here.

## Social layer (assumptions, not measurements)

- Cohesion radius 5 mm, separation radius 1 mm (about one body length).
- Force weights `k * (1.0, 0.6, 1.5)` in mm/s2. The forces change the heading
  only; the speed stays 0.12 mm/s.
- Sharing: each agent's `dC/dt` is diffused once per step over the neighbourhood
  graph with coefficient `alpha`, using `GraphLaplacian.diffuseScalar` from
  `src/math.zig`. Only the pirouette response reads the shared value.

## Assay

30 agents start in a disc of radius 2 mm at the centre of a plate of radius
45 mm. The source is 22 mm away, and the control point is its mirror image.
The run lasts 20 minutes. 40 plates per condition; plate *i* uses the same
random numbers in every condition, so that conditions can be compared in pairs.

## Metrics

- Primary: chemotaxis index at 20 minutes,
  `(agents within 10 mm of the source - agents within 10 mm of the control) / 30`.
- Secondary: mean displacement towards the source, as a fraction of 22 mm.
- Check of the coupling: mean number of neighbours within 5 mm at 20 minutes,
  and the number of graph edges dropped (an adjacency row holds 32).

## Conditions

Each for attraction and for avoidance.

1. Validation, no coupling: no response, pirouette only, weathervane only, both.
2. Flocking: both responses, `k` in {0.0003, 0.001, 0.003, 0.01, 0.03}.
3. Sharing: both responses, `alpha` in {0.5, 1.0}, at `k` in {0, 0.003}.

## Hypotheses and decision rule

- H0: without any response the chemotaxis index is compatible with zero.
- H1: with both responses it is positive for attraction and negative for
  avoidance, and larger in magnitude than with either response alone.
- H2: flocking changes the index relative to independent agents (two-sided).
- H3: sharing changes the index relative to the same `k` without sharing
  (two-sided).

An effect is reported when the 95 % confidence interval of the paired
difference over the 40 plates excludes zero. All conditions are reported. No
parameter is tuned on the outcome; any later change is to be listed in the
README as such. With this many comparisons, an interval that only just excludes
zero is weak evidence.
