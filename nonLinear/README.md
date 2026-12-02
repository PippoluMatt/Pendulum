# NLPMC — controllore non lineare predittivo per il pendolo di Furuta

Un unico controllore **NMPC (Nonlinear Model Predictive Control)** che
sostituisce i due controllori del repository `furuta/` — swing-up a energia e
LQR — unendoli in una sola legge non lineare:

```
u(x) = sat( u_nom(x) + Δu*(x) )
```

- `u_nom(x)` è il blend liscio **energia ↔ LQR** (nessuna macchina a stati):
  il pompaggio energetico domina lontano dalla verticale, l'LQR prende il
  sopravvento in prossimità dell'equilibrio;
- `Δu*(x)` è la correzione calcolata online da acados sul modello non lineare
  del pendolo, con costo di stadio tipo LQR e costo terminale `½ eᵀP e` dalla
  soluzione di Riccati (schema *quasi-infinite horizon*).

Per il perché delle scelte di progetto e lo studio dei paper:
[`docs/design.md`](docs/design.md) e
[`docs/literature.md`](docs/literature.md). I PDF scaricati sono in
`/tmp/non-linear/` (fuori dal repository, come richiesto).

## Comportamento verificato (simulazione non lineare, RK4 + catena motore)

| Requisito | Risultato |
|---|---|
| swing-up da appeso fino alla verticale | cattura **3.68 s**, assetto **4.14 s** (~4 s richiesti) |
| swing-up da una spinta di 20° | cattura **2.94 s**, assetto **3.40 s** |
| impulso esterno in verticale (Δα̇ ≈ 1 rad/s) | **controbilanciato in 0.46 s** (deviazione 0.08 rad) |
| caduta da un calcio forte | **recupero in 2.26 s** |
| rilascio dall'orizzontale | cattura **1.64 s** |
| fallback del QP | 0% nei casi principali |
| tempo di solve (host) | 0.18 ms medi, 2.1 ms max |

![Swing-up da appeso](results/swingup_hanging.png)

## Avvio rapido

Requisiti: il venv del repository (CasADi 3.8.1, `acados_template`) e acados
compilato in `~/acados` (vedi `DEPENDENCIES.md` §4). Lo script imposta da solo
`ACADOS_SOURCE_DIR` e `LD_LIBRARY_PATH` e rilancia l'interprete.

```bash
cd /home/davide/pendulum
.venv/bin/python nonLinear/scripts/run_requirements.py
```

Lo script:

1. costruisce il solver acados (la prima volta compila il codegen, ~2 s);
2. esegue gli scenari di swing-up, reiezione impulsi, caduta e recupero;
3. stampa PASS/FAIL con i numeri misurati;
4. salva i grafici in `nonLinear/results/`;
5. termina con codice ≠ 0 se un requisito fallisce.

Uso da Python:

```python
import numpy as np
from nonLinear.nlpmc import NlpmcController, simulate, Disturbance

controller = NlpmcController()          # 50 Hz, orizzonte 1 s
trace = simulate(controller, x0=[0.0, 0.01, 0.0, 0.0], duration=10.0)
print(trace.capture_time(), trace.settle_time())

# impulso sul perno del pendolo
trace = simulate(controller, x0=[0.0, np.pi, 0.0, 0.0], duration=8.0,
                 disturbances=[Disturbance(3.0, 3.1, alpha_torque=0.001)])
```

## Struttura

```
nonLinear/
├── README.md
├── docs/
│   ├── design.md                 # formulazione NLPMC, parametri, verifiche
│   └── literature.md             # paper scaricati + sintesi dello studio
├── nlpmc/
│   ├── params.py                 # parametri (mirror di parameters.hpp)
│   ├── model.py                  # dinamica, energia, linearizzazione (numpy)
│   ├── controller.py             # legge nominale + OCP acados + fallback
│   └── simulate.py               # pianta RK4, disturbi, metriche
├── scripts/
│   └── run_requirements.py       # verifica requisiti + grafici
├── results/                      # grafici (PNG)
└── build/                        # codegen acados (ignorato da git)
```

## Note importanti

- **Nome**: `NLPMC` qui sta per *Nonlinear Model Predictive Control*
  (`NMPC`). La formulazione unisce letteralmente i due controllori del
  repository: la legge energetica e l'LQR vivono nella legge nominale e nella
  struttura del costo (stessi pesi `Q`, `R` e stesso costo terminale).
- **Attriti non identificati**: `furuta/include/furuta/parameters.hpp`
  contiene `b₁ = b₂ = 0.0010` come placeholder. Con `b₂ = 0.0010` la
  dissipazione alla cerniera supera la potenza di pompaggio consentita dal
  limite di tensione di 2 V e lo swing-up è fisicamente impossibile (README
  §7.5). Il pacchetto usa i valori dei test non lineari del repository
  (`b₁ = 0.0006`, `b₂ = 2·10⁻⁵`); l'identificazione sul banco è il passo
  successivo. Vedi `docs/design.md` §2.
- **Guadagni LQR**: `furuta/include/furuta/lqr.hpp` contiene guadagni riferiti
  a `b₂ = 0.0006`, mentre `parameters.hpp` da un commit successivo ha
  `b₂ = 0.0010`. Il NLPMC ricalcola `K` e `P` dai parametri correnti
  all'avvio; i guadagni del firmware andrebbero rigenerati con
  `tools/lqr_design.cpp` dopo l'identificazione.
- **Protezione del braccio**: la logica `RETURN_LIMIT` di `SwingSequence` non
  è replicata qui (l'NMPC usa un costo di centratura forte su `θ`). In un
  deploy reale va mantenuta o tradotta in un vincolo di stato morbido.
- **Firma di `Nonlinear Model`**: il costo di stadio è `NONLINEAR_LS` con la
  saturazione `tanh` sull'ingresso totale, così il modello di predizione
  coincide con il comando applicato e il QP resta ben condizionato.
