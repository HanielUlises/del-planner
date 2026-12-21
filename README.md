# del-planner

[![Release](https://github.com/HanielUlises/del-planner/actions/workflows/release.yml/badge.svg)](https://github.com/HanielUlises/del-planner/actions/workflows/release.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![C++23](https://img.shields.io/badge/C%2B%2B-23-blue.svg)](https://en.cppreference.com/w/cpp/23)

del-planner is a planner for tasks in Dynamic Epistemic Logic (DEL) over $S5_n$ and $KD45_n$ frames, written in C++23 at UNAM–FI (Artificial Intelligence Microsoft Lab). The version entered in the International Epistemic Planning Competition (IεPC 2026), in the Basic and Intermediate tracks, under the name Aletheia, is preserved at [ipc2026-epistemic/Aletheia](https://github.com/ipc2026-epistemic/Aletheia).

## Overview

A planning task consists of an initial multi-pointed Kripke model, a set of event models and a modal goal formula. The search space is therefore a space of Kripke models, and the expansion of a single node involves three operations whose cost grows with the size of the model: the product update with an event model, the contraction of the result up to bisimulation, and the evaluation of preconditions, guards and goals on the contracted model. The implementation is organised around making each of these operations cheap.

## Representation and model checking

Each agent maps every world to one of the distinct successor sets of the model, and each such set is stored once as a sorted list of worlds. On K45 frames, which include $S5$ and $KD45$, two successor sets of the same agent are either equal or disjoint, so the size of a model is linear in the number of worlds for each agent. Both the product update with K45 event relations and the bisimulation quotient preserve this property, and the representation remains linear throughout a search.

Formulas are hash-consed, so that structurally equal formulas share one identifier. The model checker computes, for each subformula, the set of worlds at which it holds, represented as a bit set and computed bottom-up over the whole model. The resulting table is shared by every occurrence of a subformula among the preconditions, observability guards and goal conjuncts of a task. A box modality is decided once per successor set, and common knowledge is computed as a single greatest fixed point.

## Contraction and duplicate detection

Contraction first restricts the model to the worlds reachable from the designated ones and then refines a partition in rounds, assigning class identifiers in an order that depends only on the structure of the model. The quotient is numbered by those identifiers. As a consequence, bisimilar states produce identical byte images, and the closed list identifies a state by a 128-bit fingerprint of that image.

## Search and heuristics

Three search algorithms are available: greedy best-first search, enforced hill climbing, and an iterative-deepening AND-OR search that produces conditional plans for tasks with sensing actions. The AND-OR search keeps its tables of solved and refuted states across iterations, and it reports a task as unsolvable when an iteration completes without any branch having been cut by the depth bound.

The heuristics comprise goal-decomposition estimates (`ug`, `ed`, `ks`) and two estimates derived from a relaxation over knowledge literals (`kadd`, `kff`). The choice of heuristic and search algorithm for a given task is made by a table of rules over features of the task, which is read at run time and can be changed without recompiling.

When the option `--symbolic` is given, states that are too large to store explicitly are represented by binary decision diagrams, following the knowledge structures of SMCDEL. Symbolic states are updated, contracted and compared exactly, and they share the open and closed lists of the explicit search.

## Performance

Measured against the previous implementation on the same benchmark set, the largest solved instance went from 151 s and 21 GB of resident memory to 40 ms and 7.3 MB, and the iteration throughput of the AND-OR search on an unsolved instance increased by a factor of 19.8. The complete measurements are reported in [docs/evaluation.md](docs/evaluation.md).

## Building and running

The planner requires a C++23 compiler, CMake 3.16 or later, and nlohmann/json.

```sh
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
build/epistemic_planner --task <task.json> --plan <plan.json>
```

The available options, the rule table and the use of the planner as a library are described in [docs/usage.md](docs/usage.md). The symbolic representation is documented in [docs/symbolic.md](docs/symbolic.md), and the treatment of doxastic domains and seriality repair in [docs/kd45.md](docs/kd45.md).

## Limitations

The bound on the size of a product update is checked against $\lvert W\rvert \cdot \lvert E\rvert$ before preconditions are applied, and branches that exceed it are discarded without being deferred. Greedy best-first search and enforced hill climbing are therefore incomplete. Successor generation is currently performed on a single thread.

## License

Apache License 2.0
