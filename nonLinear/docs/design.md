# NLPMC — progetto del controllore

## 0. Nome e interpretazione

`NLPMC` è qui inteso come **Nonlinear Model Predictive Control** (NMPC) per
il pendolo di Furuta. Il vincolo del progetto è che un unico controllore
non lineare sostituisca la coppia

- `furuta/include/furuta/energy_swing_up.hpp` (swing-up a energia),
- `furuta/include/furuta/lqr.hpp` + `swing_sequence.hpp` (LQR + macchina a
  stati),

mantenendo i comportamenti richiesti: swing-up in circa 4 s, reiezione di
impulsi in verticale, recupero rapido dopo una caduta.

## 1. Architettura

Il controllore è una singola legge non lineare con una parte nominale e una
correzione predittiva:

```
u(x) = sat( u_nom(x) + Δu*(x) ),        |Δu*| ≤ Δu_max
```

dove

- `u_nom(x)` è il **blend liscio** tra legge di swing-up a energia e LQR
  (la "unione" dei due controllori esistenti, senza macchina a stati);
- `Δu*(x)` è la **correzione ottima** del problema di controllo ottimo
  nonlinear sui vincoli (la parte predittiva);
- `sat(u) = u_max · tanh(u / u_max)` è una saturazione liscia: il modello di
  predizione usa esattamente il comando applicato alla pianta (`u_max = 25
  rad/s²`, come `SwingSequence::maxAcceleration`).

Se la soluzione del QP non è disponibile (fallback), `u = sat(u_nom)`: il
comportamento nominale è garantito comunque.

### 1.1 Legge nominale (energy ↔ LQR)

Stato `x = [θ, α, θ̇, α̇]`. Con l'errore verticale periodico

```
e_up(α) = 2 sin((α - π)/2)       (= α - π vicino alla verticale, |e_up| ≤ 2)
```

la legge energetica e quella LQR sono

```
u_E = -k_E (E* - E) α̇ cosα - k_θ θ - k_θ̇ θ̇,     E = ½ J₂ α̇² + m₂gl₂(1-cosα)
u_L = -K [θ, e_up, θ̇, α̇]ᵀ
```

Il gate che le fonde è

```
g = ½[1 - tanh((|e_up| - b_a)/s_a)] · ½[1 - tanh((|E-E*|/E* - b_E)/s_E)]
u_nom = g u_L + (1-g) u_E
```

`g → 1` solo se il pendolo è vicino alla verticale **e** l'energia è vicina
`E*`; altrimenti `u_nom → u_E`. I parametri tarati sono in
`nlpmc/controller.py` (`BlendGains`): `k_E = 500`, `b_a = 0.7`,
`s_a = 0.12`, `b_E = 0.3`, `s_E = 0.08`, `k_θ = 4`, `k_θ̇ = 1`.

Perché funziona: con `e_up` periodico il gate è continuo su tutto il cerchio
e non ha minimi spuri nella posizione appesa (a differenza di
`wrap(α - π)`); il termine energetico ha la condizione di fase corretta
(derivata nel README §7.2).

### 1.2 Problema di controllo ottimo (correzione)

A ogni campione `t_k` (dt = 20 ms, 50 Hz) si risolve con acados:

```
min_{Δu_0..N-1}  Σ_{k=0}^{N-1} ℓ(x_k, Δu_k) + m(x_N)

x_{k+1} = f(x_k, sat(u_nom(x_k) + Δu_k))          (RK4, ZOH)
|Δu_k| ≤ Δu_max = 5 rad/s²

ℓ = ½ ( w_u e_up² + w_θ θ² + w_θ̇ θ̇² + w_α̇ α̇² + w_Δ Δu² )
m = ½ eᵀ P e,      e = [θ, e_up, θ̇, α̇]ᵀ
```

- `f` è il modello `lumped` con ingresso `θ̈` (sezione 2), identico a
  `furuta/include/furuta/dynamics.hpp`;
- `P` è la soluzione dell'equazione di Riccati continua per
  `Q = diag(1,100,1,1)`, `R = 0.1`, calcolata dai parametri correnti (costo
  terminale *quasi-infinite horizon*, Chen & Allgöwer 1998);
- orizzonte `N = 50`, `Tf = 1.0 s`;
- pesi di stadio: `w_u = 100`, `w_θ = 50`, `w_θ̇ = 0.1`, `w_α̇ = 0.1`,
  `w_Δ = 5` (l'energia è già nella nominale);
- solver: `SQP_RTI`, `PARTIAL_CONDENSING_HPIPM`, `GAUSS_NEWTON`,
  integratore `ERK` (RK4), costo `NONLINEAR_LS`, `W = I`.

Il costo di stadio è la versione locale dell'LQR di progetto; il costo
terminale è il suo valore `½ eᵀPe`. Il residuo `e_up = 2 sin((α-π)/2)` evita
il taglio di `atan2` e mantiene il costo limitato anche a pendolo appeso.

### 1.3 Modello di predizione

Con `c = m₂L₁l₂`, `J₂ = Ĵ₂`, `mgl = m₂gl₂`:

```
θ̈ = u
α̈ = -(c cosα · u - ½ J₂ sin(2α) θ̇² + b₂ α̇ + mgl sinα) / J₂
```

L'ingresso è l'accelerazione del braccio (stessa interfaccia dell'LQR
esistente e del PI di velocità SimpleFOC). La coppia implicita è calcolata
dalla stessa inversa usata da `FurutaDynamics::torqueForArmAcceleration`,
quindi la catena `θ̈ → τ → i → V` resta quella del firmware.

### 1.4 Seed e fallback

- `reset(x0)` semina l'orizzonte simulando la legge nominale per `N` passi con
  `Δu = 0`: il punto di linearizzazione è una traiettoria *sensata* e
  consistente, non lo stato appeso (dove tutti i gradienti del costo sono
  nulli).
- A ogni campione `command` fissa `x(0)` con `set(0, "lbx"/"ubx", x)` e
  risolve. Se lo stato restituito è `≠ 0` (successo) o `2` (max iter), usa la
  correzione; altrimenti restituisce `sat(u_nom)`.
- La correzione è saturata a `±Δu_max` prima della somma.

## 2. Parametri

| Grandezza | Valore | Fonte |
|---|---|---|
| geometria e inerzie | `nlpmc/params.py` | `furuta/include/furuta/parameters.hpp` |
| `b₁`, `b₂` | 0.0006, 2·10⁻⁵ | valori dei test non lineari del repository (`lqr_test.cpp`); **non identificati** |
| `Q`, `R` LQR | diag(1,100,1,1), 0.1 | `furuta/tools/lqr_design.cpp` |
| `u_max` | 25 rad/s² | `SwingSequence::maxAcceleration` |
| `Δu_max` | 5 rad/s² | compromesso autorità/condizionamento |
| tensione massima | 2 V | limite firmware (`SWING_VOLTAGE_LIMIT`) |
| `dt`, `N` | 20 ms, 50 | 50 Hz, orizzonte 1 s |

**Attenzione**: `parameters.hpp` riporta oggi `b₁ = b₂ = 0.0010` (placeholder
non identificati, commit "added friction parameters"). Con `b₂ = 0.0010` la
dissipazione alla cerniera supera la potenza di pompaggio massima consentita
dal limite di tensione, quindi **nessun controllore** può fare swing-up (README
§7.5). La simulazione del NLPMC usa i valori dei test; un'identificazione
sul banco è prerequisito per la validazione hardware.

## 3. Verifica (simulazione non lineare)

Pianta: RK4 con `h = 0.2 ms`, ZOH sul comando, catena realistica
`θ̈ → τ → i → V` con `V` limitata a ±2 V. Comando `run_requirements.py`.

| Scenario | Risultato | Requisito |
|---|---|---|
| swing-up da appeso (α = 0.01 rad) | cattura 3.68 s, assetto 4.14 s, `max|θ| = 3.5 rad` | ~4 s |
| swing-up da spinta 20° | cattura 2.94 s, assetto 3.40 s, `max|θ| = 2.4 rad` | ~4 s |
| impulso 0.001 N·m · 0.1 s (Δα̇ ≈ 1 rad/s) | deviazione 0.08 rad, recupero 0.46 s | controbilanciare |
| calcio 0.02 N·m · 0.2 s (caduta) | recupero 2.26 s, assetto finale 0 | recupero rapido |
| rilascio da orizzontale | cattura 1.64 s, assetto 2.10 s | recupero rapido |
| fallback QP | 0% nei casi principali | robustezza |
| tempo di solve su host | media 0.18 ms, max 2.1 ms | real-time host |

Note fisiche: con `|θ̈| ≤ 25 rad/s²` e i guadagni LQR dati, una perturbazione
in verticale è arrestabile localmente solo fino a `Δα̇ ≲ 1 rad/s`; oltre
l'autorità, il NLPMC lascia cadere il pendolo e lo recupera con un nuovo
swing-up (2–3 s), che è la strategia osservata anche nel repository.

## 4. Rapporto con il codice esistente

- Il modello e i parametri vengono da `furuta/include/furuta/` (nessuna
  modifica ai sorgenti C++).
- La legge nominale incorpora la legge di
  `EnergySwingUpController::compute` (stesso segno) e i guadagni di
  `LqrController` (ricalcolati per `b₂` corrente).
- L'uscita `u` è `θ̈`, la stessa grandezza di `SwingSequence::acceleration`,
  quindi il percorso `dynamics.torqueForArmAcceleration` → `Motor` → PI resta
  valido.
- Il NLPMC non implementa la protezione del braccio (`RETURN_LIMIT`): in un
  deploy reale va mantenuta, oppure aggiunto un vincolo di stato morbido su
  `|θ| < 2π − 0.5` nell'OCP.

## 5. Deploy embedded (indicazioni)

- acados genera codice C ANSI (`build/nlpmc_*/c_generated_code`) compilabile
  per la board (embedded workflow nei doc acados), con `SQP_RTI` e HPIPM.
- Per stare nei tempi su ESP32-S3: orizzonte più corto (N = 15–25), `dt = 40
  ms`, input move-blocking (`nmpc_suboptimal_input_moves_2021.pdf`) e
  `PARTIAL_CONDENSING_HPIPM`; il controllo di velocità SimpleFOC resta a 1
  kHz e riceve il riferimento integrato da `u`.
- In alternativa, la sola legge nominale è un controllore non lineare già
  validato (cattura 3.56 s da appeso, 0 fallback) che gira a 1 kHz in poche
  righe di C++: utile come fallback embedded.

## 6. File

```
nonLinear/
├── README.md                     # panoramica e istruzioni
├── docs/
│   ├── design.md                 # questo documento
│   └── literature.md             # paper scaricati e studio
├── nlpmc/
│   ├── params.py                 # parametri della pianta
│   ├── model.py                  # dinamica, energia, linearizzazione (numpy)
│   ├── controller.py             # legge nominale + OCP acados + fallback
│   └── simulate.py               # pianta RK4, disturbi, metriche
├── scripts/run_requirements.py   # verifica dei requisiti + grafici
├── results/                      # grafici generati
└── build/                        # codegen acados (ignorato da git)
```
