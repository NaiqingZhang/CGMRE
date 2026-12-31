# CGMRE

Credit-Guided Multi-Route Evolution (CGMRE) is a MATLAB algorithm for constrained multi-objective optimization. It divides each generation's evaluation budget between barrier crossing, feasible refinement and coverage recovery. CGMRE supports 33 PlatEMO benchmark problems and includes 11 multi-UAV semantic edge computing scenarios.

## Installation

CGMRE was tested with MATLAB R2024a and Statistics and Machine Learning Toolbox. Keep the MATLAB JVM enabled for the UAV-MEC configuration checks.

1. Download **Source code (zip)** from the [official PlatEMO v4.15 release](https://github.com/BIMK/PlatEMO/releases/tag/v4.15) and extract it outside this repository.
2. In MATLAB, open the folder containing [run_cgmre.m](run_cgmre.m). Run the following command and select the extracted folder named `PlatEMO-4.15`.

```matlab
setup_platemo
```

For a noninteractive installation, use `setup_platemo('path/to/PlatEMO-4.15')` with the actual extracted path. The [setup script](setup_platemo.m) copies 43 required files into `third_party/PlatEMO/` locally. It leaves the downloaded source files intact and does not change your permanent MATLAB path.

## Quick start

```matlab
verify_installation
r = run_cgmre;                     % CF1 demo with 600 evaluations
ax = plot_pareto_front(r);
```

The check verifies the dependencies and benchmark files, validates all 11 scenario configurations, and runs short CF1 and UAV-MEC examples. It restores your search path and random stream. Use `ok = verify_installation();` to get a logical status in a script.

## Choose a problem

```matlab
cases = run_cgmre("list")           % All case names, dimensions and budgets
r2 = run_cgmre("CF1");              % One run with the default budget
r3 = run_cgmre("LIRCMOP13", 50, 5000);
plot_pareto_front(r3);
uav = run_cgmre("typical");
plot_pareto_front(uav);
```

In `run_cgmre(name, N, maxFE)`, use a population size of at least 3 and a positive evaluation budget divisible by `N`. Each named case has the following defaults.

| Case | Decision variables | Population | Evaluations |
| --- | ---: | ---: | ---: |
| DASCMOP1–9 | 30 | 100 | 100,000 |
| CF1–10 | 10 | 100 | 100,000 |
| LIRCMOP1–14 | 30 | 100 | 300,000 |
| UAV-MEC | Varies by scenario | 60 | 60,000 |

The DASCMOP difficulty factors are `[0, 0.5, 0.5]` for problems 1–2 and `[0.5, 0.5, 0.5]` for problems 3–9.

The [UAV-MEC inputs](src/UAV_MEC/configs) include `typical` (18 terminals and 6 UAVs), deployments `S1`–`S4`, CPU headroom variants `cpu_060`, `cpu_080`, `cpu_120`, and distortion limit variants `distortion_050`, `distortion_075`, `distortion_125`.

## Read and plot results

Each call uses the current MATLAB random stream. Results can vary across runs. The returned structure describes one run. The short examples check execution and do not reproduce multi-run statistics.

- `Front` contains feasible nondominated objective vectors from the final population. Row `i` corresponds to row `i` of `Decisions`.
- `FE` counts evaluations. `MinCV` is the smallest total constraint violation in the final population.
- Standard benchmarks report `IGD` and `HV` using PlatEMO. Both are `NaN` if the front is empty. The plot overlays the same `ReferenceFront` samples used for these metrics.
- UAV-MEC minimizes mean normalized latency and mean semantic distortion. No reference front is assumed. `HV` uses the reference point `[1.05, 0.50]` and is zero for an empty front. `FirstFeasibleFE` is `NaN` if no feasible solution was evaluated.

[plot_pareto_front.m](plot_pareto_front.m) chooses a 2D or 3D scatter plot from the objective count. A short run may end with no feasible solutions. The plot reports this explicitly. Use a larger budget to continue testing.

The runner and plotter leave results in memory. To hide the reference sample or save a figure and its underlying result, use the following commands.

```matlab
ax = plot_pareto_front(r, 'ShowReference', false);
exportgraphics(ax, 'CF1.png', 'Resolution', 300);
save('CF1.mat', 'r');
```

## Source and attribution

- [CGMRE.m](src/CGMRE.m) implements the three search routes, archive updates and online credit estimation.
- [UAV_MEC](src/UAV_MEC) contains the application model, decoder and evaluation functions.
- [PlatEMO v4.15](https://github.com/BIMK/PlatEMO/tree/v4.15) supplies the framework, variation operators, metrics and 33 benchmark problems. Install it separately as described above. Its original notices and terms apply. The [MIT license](LICENSE) covers the CGMRE code and scenario files.

Please acknowledge PlatEMO when using its code in research. Y. Tian, R. Cheng, X. Zhang and Y. Jin, “PlatEMO: A MATLAB Platform for Evolutionary Multi-Objective Optimization,” *IEEE Computational Intelligence Magazine*, 12(4), 73–87, 2017.
