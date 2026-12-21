# del-planner

Planner for Dynamic Epistemic Logic (DEL) tasks over $S5_n$ and $KD45_n$ frames, written in C++23 at UNAM–FI (Artificial Intelligence Microsoft Lab). The version entered in the International Epistemic Planning Competition (IεPC 2026), Basic and Intermediate tracks, under the name Aletheia, is kept at [ipc2026-epistemic/Aletheia](https://github.com/ipc2026-epistemic/Aletheia).

[![Release](https://github.com/HanielUlises/del-planner/actions/workflows/release.yml/badge.svg)](https://github.com/HanielUlises/del-planner/actions/workflows/release.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![C++23](https://img.shields.io/badge/C%2B%2B-23-blue.svg)](https://en.cppreference.com/w/cpp/23)
[![ICAPS 2026](https://img.shields.io/badge/ICAPS-2026%20Workshop-orange.svg)](https://www.icaps-conference.org/)

A search state is a multi-pointed Kripke model. Expanding a node applies a product update, contracts the result up to bisimulation and evaluates modal formulas on it; most of the running time goes to these three steps.

## Design

- **Successor-set tables.** Each agent maps every world to one of the model's distinct successor sets, stored once as a sorted list. On K45 frames the sets of one agent are pairwise equal or disjoint, so a model takes $O(\lvert Ag\rvert \cdot \lvert W\rvert)$ space and $[i]\varphi$ is decided once per set.
- **Satisfaction sets.** For each subformula the model checker computes the set of worlds where it holds, as a bit set, over the whole model at once. Formulas are hash-consed, so results are shared by every occurrence in the task. Common knowledge is one greatest fixed point.
- **Canonical contraction.** Bisimulation contraction numbers worlds by the structure of the model alone. Bisimilar states serialise to the same bytes, and the closed list stores 128-bit fingerprints.
- **Search.** Greedy best-first search, enforced hill climbing, and iterative-deepening AND-OR search for sensing actions. The AND-OR memo of solved and refuted states persists across iterations, and an iteration that never reaches its depth bound proves the task unsolvable.
- **Heuristics.** Goal-decomposition estimates (`ug`, `ed`, `ks`) and a relaxation over knowledge literals (`kadd`, `kff`). A rule table over task features picks the heuristic and the search algorithm; it is read at run time.
- **Symbolic states.** With `--symbolic`, large states are held as BDDs, as in the knowledge structures of SMCDEL, and are updated, contracted and compared exactly within the same search.

## Results

Compared with the previous implementation, the largest solved instance went from 151 s and 21 GB to 40 ms and 7.3 MB, and AND-OR iteration throughput on an unsolved instance rose by a factor of 19.8. On IεPC hard gossip (impostor, KD45) the explicit engine solves up to 16 agents; the symbolic engine solves 32 agents ($1.2 \cdot 10^{11}$ worlds) in 77 s and 0.5 GB.

## Build and run

```sh
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
build/epistemic_planner --task <task.json> --plan <plan.json>
```

Requires a C++23 compiler, CMake 3.16 or later and nlohmann/json.

## Documentation

- [docs/usage.md](docs/usage.md): requirements, options, the rule table, use as a library.
- [docs/evaluation.md](docs/evaluation.md): measurements.
- [docs/symbolic.md](docs/symbolic.md): the BDD representation.
- [docs/kd45.md](docs/kd45.md): doxastic domains and seriality repair.

## Limitations

- The bound on $\lvert W\rvert \cdot \lvert E\rvert$ is checked before preconditions are applied and prunes branches outright, so greedy search and hill climbing are incomplete.
- Successor generation runs on one thread.

## License

Apache License 2.0
