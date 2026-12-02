# Studi sui controlli non lineari (NLPMC)

Raccolta dei paper scaricati e studio ragionato in funzione del pendolo di
Furuta. I PDF sono in `/tmp/non-linear/pdfs` (testo estratto in
`/tmp/non-linear/txt`); questa nota resta nel repository come sintesi
permanente. Il download è stato fatto con gli script
`/tmp/non-linear/fetch_papers.py` e `/tmp/non-linear/fetch_arxiv.py`
(OpenAlex/arXiv per le copie open access).

## 1. Corpus

### 1.1 Pendolo di Furuta, swing-up e stabilizzazione

| File (`/tmp/non-linear/pdfs`) | Lavoro | Perché conta |
|---|---|---|
| `cazzolato2011_furuta_dynamics.pdf` | Cazzolato & Prime, *On the Dynamics of the Furuta Pendulum*, J. Control Sci. Eng. 2011 | Derivazione lagrangiana completa; convenzioni e modello *lumped* già adottati da `furuta/dynamics.hpp`. |
| `acosta2010_furuta_conservative.pdf` | Acosta, *Furuta's Pendulum: A Conservative Nonlinear Model*, Math. Probl. Eng. 2010 | Modello conservativo e analisi energetica; riferimento per la verifica passiva del modello. |
| `astrom2000_swinging_energy.pdf` | Åström & Furuta, *Swinging up a pendulum by energy control* (IFAC 1996 / Automatica 2000) | Legge di swing-up a energia e condizione di fase di pompaggio; base della componente energy del NLPMC. |
| `reachability_cartpole_swingup_2026.pdf` | Jaffar, *Reachability Guarantees for Cart-Pole Swing-Up and Stabilization* (2026) | Analisi di raggiabilità di un controllore *switched* energy+LQR: invarianza di LaSalle, regione di attrazione ellissoidale dell'LQR, handoff certificato. Formalizza l'idea di unire i due controllori. |
| `furuta_mpc_swingup_stabilization_2013.pdf` | Seman et al., *Swinging up the Furuta Pendulum and its Stabilization via MPC*, J. Electr. Eng. 2013 | Due swing-up (energia e `|θ^n| sign(α̇ cosα)`) + dual-mode MPC (`u = Kx + c`, QP qpOASES, limiti di coppia) sul banco. Precursore diretto del presente lavoro. |
| `furuta_two_stage_controller_2025.pdf` | Pintor et al., *Two-Stage Controller for Balancing and Stabilizing the Furuta Pendulum*, SOIC 2026 | Energia + MPC su QUANSER; confronto con state feedback, ITAE, test di disturbi. Architettura a due stadi ancora dominante in letteratura. |
| `mpc_rotary_inverted_pendulum_2025.pdf` | Hoang et al., *Model Predictive Control for Rotary Inverted Pendulum*, JST 2025 | MPC lineare con compensazione di incertezza su QUBE-Servo2; limiti pratici di coppia e modello. |
| `furuta_control__non_smooth_approach_for_contact_dynamics_and_impulse_based_c.pdf` | Tesi, *Non-smooth Approach for Contact Dynamics and Impulse-based Control of Frictional Furuta Pendulum* (2014) | Controllo a impulsi e attrito; utile per il requisito di reiezione di disturbi impulsivi. |
| `furuta_experimental_emulation_2014.pdf` | Pujol et al., *Experimental realization of the Furuta pendulum to emulate Segway motion* (2014) | Identificazione e attuazione reale; attriti e catena motore. |
| `furuta_waleswski_method_2019.pdf` | Polekhin, *On the Application of the Ważewski Method to Global Stabilization* (2019) | Metodo topologico per la stabilizzazione globale; alternativo a Lyapunov. |
| `swingup_weakly_actuated_double_pendulum_2024.pdf` | *Swing-Up of a Weakly Actuated Double Pendulum* (2024) | Swing-up con autorità limitata; legami con saturazione e durata del pompaggio. |
| `entropy_energy_swingup_2019.pdf` | Lee & Chang, *Enhancement of Energy-Based Swing-Up via Entropy Search* (2019) | Ottimizzazione del guadagno della legge energetica; mostra la sensibilità della taratura. |
| `nonsmooth_optimal_pendulum_neural_2023.pdf` | Han & Yang, *Nonsmooth Geometry and Neural Approximation of the Optimal Value Function of Infinite-Horizon Pendulum Swing-Up* (2024) | Valore ottimo infinito-orizzonte non liscio: spiega perché una legge liscia (blend + NMPC) approssima bene ma non è esattamente ottima al tempo minimo. |
| `ilqr_variational_equations_2024.pdf` | Shigematsu et al., *iLQR with Variational Equation-Based Discretization* (2024) | Discretizzazione accurata per iLQR applicata allo swing-up di un pendolo inverso; alternativa all'NMPC per tempi di calcolo. |
| `structure_preserving_timeoptimal_maneuvers_2017.pdf` | *Structure-preserving discrete-time optimal maneuvers* (2017) | Manovre a tempo minimo con struttura conservativa; riferimento per il recupero rapido. |
| `lqr_smc_pendulum_platforms_2020.pdf` | Arévalo-Castiblanco et al., *Controlador LQR y SMC aplicado a plataformas pendulares* (2020) | Confronto LQR vs sliding mode su RotPen/NxtWay; pro e contro del SMC. |
| `robust_energy_shaping_inverted_pendulum_2026.pdf` | Harandi & Namvar, *Robust Energy Shaping Control of an Underactuated Inverted Pendulum* (2026) | IDA-PBC con PDE risolte analiticamente; energia + robustezza. |

### 1.2 Controllo non lineare generale

| File | Lavoro | Perché conta |
|---|---|---|
| `energy_shaping_one_degree_underactuation_2010.pdf` | Gharesifard, *Stabilization with One Degree of Underactuation, a Geometric Approach* (2010) | Formulazione geometrica dell'energy shaping per sistemi con 1 grado di sottoattuazione (il caso Furuta). |
| `matched_disturbance_rejection_energy_shaping_2017.pdf` | Ferguson et al., *Matched disturbance rejection for energy-shaping controlled underactuated systems* (2017) | Integral action su IDA-PBC per disturbi *matched*: rilevante per la reiezione degli impulsi. |
| `timeoptimal_smc_underactuated_2017.pdf` | Azimi et al., *Adaptive Fuzzy Sliding Mode for Underactuated Systems* (2017) | Robustezza a incertezze tempo-varianti; confronto con la robustezza implicita dell'NMPC. |
| `second_order_smc_integral_surface_2022.pdf` | *Integral Surface Based Second-Order Sliding Mode Controller* (2022) | Chattering e convergenza in tempo finito; metodo alternativo per il recupero. |
| `utkin_sliding_mode_overview.pdf` | *Terminal Sliding Mode Control – An Overview* (2020) | Stato dell'arte SMC a tempo finito. |
| `feedback_linearization__modeling_and_nonlinear_control_of_gantry_crane_using_feedbac.pdf` | Omidi, *Feedback Linearization of a Gantry Crane* (2014) | Esempio di linearizzazione esatta per un sistema sottoattuato; non usata qui perché il Furuta non è linearizzabile esattamente via feedback statico su tutto lo spazio. |
| `backstepping_pendulum__further_results_on_synergistic_lyapunov_functions_and_hybrid.pdf` | Mayhew et al., *Synergistic Lyapunov functions and hybrid feedback via backstepping* (2020) | Backstepping ibrido con funzioni di Lyapunov sinergiche: cornice formale per leggi commutate. |
| `passivity_networked_euler_lagrange_2018.pdf` | Reyes-Báez et al., *Passivity-based tracking of networked Euler-Lagrange systems* (2018) | Passività su sistemi Euler-Lagrange; sfondo dell'IDA-PBC. |
| `stochastic_nonlinear_stabilization_2001.pdf` | *Stabilization of stochastic nonlinear systems* (2001) | Stabilità non lineare con rumore; sfondo teorico. |
| `clf_stabilization__control_lyapunov_function_design_via_configuration_constrain.pdf` | Houska et al., *CLF Design via Configuration-Constrained Polyhedral Computing* (2025) | Certificazione di CLF via ottimizzazione: strumento per regioni di attrazione (non usato nel lavoro). |
| `tedrake_underactuated.pdf` | Tedrake, *Underactuated Robotics* (2023) | Testo di riferimento per energy shaping, LQR, TVLQR, pianificazione e MPC per sistemi sottoattuati (337 pp.). |

### 1.3 NMPC: teoria, numerica e strumenti

| File | Lavoro | Perché conta |
|---|---|---|
| `rawlings_mpc_book2e.pdf` | Rawlings, Mayne & Diehl, *Model Predictive Control: Theory, Computation, and Design*, 2ª ed. | Testo di riferimento: stabilità con costo terminale, vincoli terminali, quasi-infinite horizon, robustezza. |
| `mpc_engineering_perspective_survey_2021.pdf` | *Review on MPC: an engineering perspective* (2021) | Panoramica pratica, taratura, implementazione. |
| `camacho2010_mpc_hybrid_systems_survey.pdf` | Camacho et al., *MPC techniques for Hybrid Systems* (2010) | MPC per sistemi ibridi; utile per la commutazione swing/balance. |
| `stochastic_mpc_overview_2016.pdf` | *Stochastic MPC: overview* (2016) | Disturbi e incertezza in MPC. |
| `nmpc_step_by_step_2025.pdf` | Benders, Ferranti & Köhler, *A Step-by-step Guide on NMPC* (2025) | Formulazione NMPC, ingredienti terminali, robustezza, contrazione: guida applicata. |
| `nmpc_online_weight_adaptive_2020.pdf` | Kostadinov & Scaramuzza, *Online Weight-adaptive NMPC* (2020) | Adattamento online dei pesi; alternativa alla taratura fissa. |
| `nmpc_suboptimal_input_moves_2021.pdf` | Makarow et al., *Suboptimal NMPC with input move-blocking* (2021) | Riduzione del carico di calcolo per l'embedded (bloccare le mosse di ingresso). |
| `realtime_gradient_method_nmpc_2012.pdf` | Graichen & Käpernick, *A Real-Time Gradient Method for NMPC* (2012) | Metodo a gradiente in tempo reale; alternativa a SQP-RTI. |
| `diehl2002_rti.pdf` | Diehl et al., *Real-time optimization and NMPC of processes governed by DAEs* (2002) | Real-Time Iteration (RTI): un passo SQP per campione; schema usato da acados SQP-RTI. |
| `diehl2009_nmpc_numerics.pdf` | Haverbeke, *Efficient Numerical Methods for Moving Horizon Estimation* (tesi, 2011) | Numerica di MHE/NMPC (gruppo di Diehl); condizionamento, struttura, codice. |
| `bock1984_multiple_shooting.pdf` | Tesi, *Global Optimal Control Using Direct Multiple Shooting* (2015) | Direct multiple shooting: base della discretizzazione di acados. |
| `verschueren2022_acados.pdf` | Verschueren et al., *acados — modular open-source framework for fast embedded optimal control* (2022) | Il framework usato per l'OCP del NLPMC; codegen C, embedded workflow. |
| `frison2020_hpipm.pdf` | Frison & Diehl, *HPIPM: high-performance QP framework for MPC* (2020) | Solver QP usato nei test; struttura e condizionamento. |
| `robust_economic_mpc_no_terminal_constraint_2019.pdf` | Schwenkel et al., *Robust Economic MPC without Terminal Conditions* (2019) | Stabilità senza vincolo terminale; sfondo per l'uso del solo costo terminale. |

### 1.4 Classici non open access (citati, non scaricati)

| Lavoro | Nota |
|---|---|
| Mayne, Rawlings, Rao, Scokaert, *Constrained MPC: stability and optimality*, Automatica 2000 | Coperto dal libro di Rawlings; base teorica del costo terminale. |
| Chen & Allgöwer, *A quasi-infinite horizon NMPC scheme with guaranteed stability*, Automatica 1998 | Origine del costo terminale con la soluzione di Riccati usata qui. |
| Spong, *Energy based control of a class of underactuated mechanical systems*, IFAC 1996 | Estende l'energy shaping all'acrobot/pendubot; coperto da Åström & Furuta. |
| Furuta, Yamakita, Kobayashi, *Swing-up control ... pseudo-state feedback*, 1992 | Origine storica della strategia; riassunta in `furuta_mpc_swingup_stabilization_2013`. |
| Borrelli, Bemporad, Morari, *Predictive Control for Linear and Hybrid Systems* | Testo; coperto da Rawlings e dalla survey ibrida. |
| Grüne & Pannek, *Nonlinear Model Predictive Control: Theory and Algorithms* | Testo; il gradiente real-time scaricato ne copre una parte. |

## 2. Sintesi per il progetto

### 2.1 Modello e swing-up a energia

Il modello *lumped* di Cazzolato & Prime è quello già implementato in
`furuta/include/furuta/dynamics.hpp`. Con la cerniera passiva, l'equazione del
pendolo scritta nell'ingresso accelerazione del braccio `u = θ̈` è

```
α̈ = -(c cosα · u - ½ J₂ sin(2α) θ̇² + b₂ α̇ + m₂ g l₂ sinα) / J₂ ,   c = m₂ L₁ l₂
```

che è il modello di predizione del NLPMC. La potenza di pompaggio è

```
Ė = -c cosα · u · α̇ + ½ J₂ sin(2α) θ̇² α̇
```

da cui la legge di Åström & Furuta `u = -k (E* - E) α̇ cosα` (segno derivato in
`README.md` §7.2). Conseguenze rilevanti:

- la zona morta `cosα = 0` (pendolo orizzontale) è fisiologica;
- con attrito alla cerniera `b₂` troppo grande la potenza di pompaggio
  disponibile non copre la dissipazione: con i valori attuali di
  `parameters.hpp` (`b₂ = 0.0010`) lo swing-up è **impossibile** con il limite
  di tensione del firmware (verificato numericamente, coerente con README
  §7.5); i test del repository usano `b₂ = 2·10⁻⁵`;
- la durata del pompaggio è proporzionale a `1/k`: il target ~4 s si ottiene
  con la legge a energia e l'autorità del firmware.

La letteratura conferma che la legge energetica è robusta e semplice ma non
gestisce autonomamente la cattura: serve l'LQR (o un costo terminale
equivalente).

### 2.2 LQR, cattura e commutazione

La linearizzazione in `α = π` con ingresso `θ̈` è quella di
`furuta/include/furuta/lqr.hpp`:

```
A = [[0,0,1,0],[0,0,0,1],[0,0,0,0],[0, g_p/J₂, 0, -b₂/J₂]],
B = [0,0,1,c/J₂]ᵀ,  Q = diag(1,100,1,1),  R = 0.1
```

La soluzione di Riccati `P` fornisce sia il guadagno `K = R⁻¹BᵀP` sia il costo
terminale `½ eᵀP e` del NMPC (schema *quasi-infinite horizon*, Chen & Allgöwer
1998; capitolo NMPC di Rawlings). Il paper di raggiabilità sul cart-pole
(Jaffar 2026) mostra la struttura della dimostrazione per un controllore
commutato energy/LQR: la legge energetica porta lo stato sull'orbita
omoclina, una funzione di Lyapunov aumentata regola la velocità del braccio e
l'LQR stabilizza con una regione di attrazione ellissoidale certificata
`eᵀP e ≤ ρ`. Il NLPMC sostituisce la commutazione con un blend liscio e
affida al costo terminale `½ eᵀP e` il ruolo di "bacino di cattura".

### 2.3 NMPC: perché questa formulazione

La teoria (Rawlings; Mayne 2000; Chen & Allgöwer 1998) dice che un NMPC con
costo terminale `½ eᵀP e` e orizzonte sufficientemente lungo stabilizza
localmente l'equilibrio, mentre il costo di stadio guida il transitorio.
La pratica (acados; Diehl RTI; guida step-by-step 2025) suggerisce:

- **SQP-RTI** (un QP per campione) per il tempo reale embedded, con
  linearizzazione lungo la traiettoria precedente;
- **Gauss-Newton** su costi least-squares, che mantiene i QP convessi;
- **costo di stadio least-squares** con residui `[errore verticale, θ, θ̇, α̇, u]`
  per rispettare la struttura `NONLINEAR_LS`;
- **input move-blocking** e orizzonti ridotti se serve girare sulla board;
- **fallback** a una legge nominale se il QP fallisce.

Il tentativo — documentato nel percorso di sviluppo — di formulare l'NMPC con
il solo costo energia+LQR come unico obiettivo si è scontrato con la miopia
dell'orizzonte (il beneficio del pompaggio sta oltre l'orizzonte) e con il
cattivo condizionamento del QP quando la legge energetica (bang-bang) è
linearizzata. La soluzione adottata è la *nominal + correction*: la legge
nominale unificata (energia↔LQR liscio) è **dentro** il modello di
predizione, e l'NMPC ottimizza una correzione limitata `Δu`. Questo mantiene
la garanzia di comportamento della legge nominale e lascia all'ottimizzatore
il compito di anticipare, correggere e reiettare i disturbi. È la stessa idea
dei paper MPC industriali (controllore di base + ottimizzazione) applicata
alla coppia energy/LQR.

### 2.4 Reiezione dei disturbi e recupero rapido

- Il controllo energetico è naturalmente passivo rispetto ai disturbi
  *matched* (Ferguson 2017; Harandi 2026): il termine di pompaggio ristabilisce
  l'energia dopo una perturbazione.
- La letteratura sul valore ottimo del pendolo (Han & Yang 2024) mostra che la
  funzione valore è non liscia e la politica ottima è bang-bang a tratti: una
  legge liscia con saturazione `tanh` approssima il tempo minimo senza
  chattering, che è il compromesso scelto qui.
- Il recupero dopo una caduta è un problema di swing-up con stato iniziale a
  energia più alta: il NLPMC lo tratta come un transitorio ordinario, senza
  logica di modo dedicata.
- Rispetto a SMC e backstepping (survey scaricate), l'NMPC evita chattering e
  non richiede una legge di commutazione esplicita, al prezzo di un onere
  computazionale che su host è di frazioni di millisecondo.

### 2.5 Implicazioni di progetto

1. Usare il modello `lumped` con ingresso `θ̈` (stessa interfaccia dell'LQR e
   del PI di velocità del firmware).
2. Incorporare la legge energetica nel modello di predizione come *nominale*,
   con blend liscio verso l'LQR vicino alla verticale.
3. Costo terminale `½ eᵀP e` con `P` dalla Riccati del modello reale (non i
   guadagni LQR storici, che sono riferiti a `b₂ = 0.0006`).
4. Saturare in modo liscio l'ingresso totale e limitare la correzione.
5. Seed dell'orizzonte con la stessa legge nominale e fallback su di essa se
   il QP fallisce: il controllo non si interrompe mai.
6. Verificare con la catena realistica `θ̈ → τ → i → V` con limite di tensione
   del firmware.

## 3. Limiti dello studio

- Alcuni classici sono paywalled e sono stati sostituiti da fonti open access
  equivalenti (libro di Rawlings, survey, tesi).
- Gli attriti `b₁`, `b₂` e la resistenza di fase non sono identificati sul
  banco: i risultati di simulazione valgono per i parametri dei test del
  repository (`b₁ = 0.0006`, `b₂ = 2·10⁻⁵`), non per il banco reale.
- Le prestazioni di reiezione dei disturbi dipendono dall'autorità di
  accelerazione `|θ̈| ≤ 25 rad/s²` e dal limite di tensione di 2 V del
  firmware: perturbazioni al di sopra di tale autorità richiedono un nuovo
  swing-up, non una correzione locale.
