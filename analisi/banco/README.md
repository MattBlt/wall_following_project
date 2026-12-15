# Spigoli convessi: perché l'orbita si allarga e come si corregge

Analisi del 9/12/2026, dopo l'incontro con il relatore (punto 1). File di questa cartella:

| file | cosa fa |
|---|---|
| `banco_cinematico.py` | banco di prova senza ROS: stanza di Gazebo, LiDAR simulato e **codice vero** di `wall_detection` e del controllore, su un modello d'attuatore a quattro parametri |
| `identifica_attuatore.py` | ricava i quattro parametri dalle bag (Gazebo e robot reale) |
| `orbita_convessa.py` | figure e tabella di questa nota, in `dati/fase1_wall_following/orbita_spigoli_convessi/` |
| `stima_resa.py` | prova della stima in linea della resa (sezione 7) |

```bash
cd analisi
env -u PYTHONPATH uv run banco/orbita_convessa.py --gazebo dati/fase3_slam/dataset/wf_v040_01/distanza_vera.csv
env -u PYTHONPATH uv run banco/identifica_attuatore.py --gazebo dati/fase3_slam/dataset/wf_v040_01
```

---

## 1. Il sintomo

In Gazebo, a 0.4 m/s, la distanza dal vertice durante l'orbita parte giusta (0.30 m) e cresce
in modo regolare per tutti i 90°: 0.33 m dopo 20°, 0.44 m dopo 50°, 0.52 m alla fine. Non è
un'oscillazione e non è rumore: è una **spirale verso l'esterno**, identica in tutti gli 8
passaggi delle 5 prove della fase 3 (massimo 0.52–0.54 m).

## 2. Perché sulla carta l'orbita è esatta

Spigolo $C$ a distanza $d$ dal robot e angolo $\varphi$ fra la direzione di marcia e la tangente
al cerchio attorno a $C$ ($\varphi > 0$: lo spigolo resta indietro). Per un **uniciclo**
(velocità solo lungo l'asse del robot):

$$
\dot d = v \sin\varphi, \qquad \dot\varphi = \frac{v\cos\varphi}{d} - \omega
$$

La legge dell'orbita (parete a sinistra) è il PD sulla distanza più il feedforward di curvatura:

$$
\omega = K_d\,(d - d_{ref}) + K_\psi\,\varphi + \frac{v}{d}
$$

Sostituendo, il feedforward cancella esattamente il termine $v\cos\varphi/d$ per $\varphi$
piccolo, e con $e = d - d_{ref}$ resta

$$
\ddot e + K_\psi\,\dot e + v K_d\, e = 0
$$

lo stesso secondo ordine della parete dritta, con equilibrio in $e = 0$. **Con un uniciclo
ideale l'orbita ha raggio $d_{ref}$ senza errore**: il banco lo conferma (curva nera di
`decomposizione.png`, 0.29–0.30 m per tutta l'orbita). L'errore viene quindi dal robot, non
dalla legge.

## 3. Il robot non è un uniciclo: tre effetti misurati

Il LIMO in configurazione differenziale è un robot **a slittamento** (skid-steer): quattro
ruote fisse, per girare devono strisciare di lato. Dalla bag `wf_v040_01` (in Gazebo `/odom`
è la verità) e dalle bag del laboratorio (giroscopio e ICP fra scansioni), con
`identifica_attuatore.py`:

| parametro | simbolo | Gazebo | LIMO reale (3/12) |
|---|---|---|---|
| resa in rotazione ($\omega_{vera}/\omega_{cmd}$) | $k$ | **0.77** | **0.89** (0.87–0.90) |
| ritardo puro + costante di tempo | $\tau + T_1$ | 0.06 + 0.08 s | ~0 + 0.10 s |
| centro di rotazione davanti a `base_link` | $x_{ICR}$ | **0.098 m** | **0.085 m** (0.077–0.092) |

Il terzo è il meno ovvio. In Gazebo la velocità laterale di `base_link` segue

$$
v_y = -x_{ICR}\,\omega
$$

con un residuo di soli 6 mm/s su 3447 campioni: il robot **non ruota attorno a `base_link` ma
attorno a un punto 10 cm più avanti**, quasi sull'asse anteriore. Nel modello cinematico dei
robot a slittamento (Martínez et al. 2005; Mandow et al. 2007) è la coordinata
longitudinale del centro di istantanea rotazione; la resa $k$ è l'altra faccia dello stesso
fenomeno (i punti di contatto "equivalenti" delle ruote sono più distanti della carreggiata
vera). Sul robot reale l'ICP fra scansioni dà lo stesso ordine di grandezza (8 cm).

### 3.1 Resa $k < 1$

Il robot esegue $k\,\omega$. Nell'orbita:

$$
\dot\varphi = \frac{v}{d} - k\left(K_d e + K_\psi\varphi + \frac{v}{d}\right)
\;\Rightarrow\; \text{disturbo costante } (1-k)\,\frac{v}{d}
$$

all'equilibrio $\varphi = 0$ serve $K_d\,e = \frac{1-k}{k}\frac{v}{d}$, cioè

$$
e_{ss} = \frac{1-k}{k}\,\frac{v}{K_d\, d}\;\approx\; 0.09\ \text{m}\quad (k = 0.77,\ v = 0.3,\ K_d = 2.5,\ d = 0.3)
$$

È il 23% di feedforward che manca e che il proporzionale deve produrre con un errore.

### 3.2 Centro di rotazione avanti di $x_{ICR}$

Con la velocità laterale la prima equazione diventa

$$
\dot d = v\sin\varphi - v_y\cos\varphi = v\sin\varphi + x_{ICR}\,\omega\cos\varphi
$$

In orbita $\omega \approx v/d$, quindi a $\varphi = 0$: $\dot d = x_{ICR}\,v/d$, ovvero

$$
\frac{\mathrm{d}d}{\mathrm{d}\theta} = x_{ICR}
$$

**ad anello aperto il raggio cresce di $x_{ICR}$ per ogni radiante girato**: +15 cm su 90°. È
una spirale, ed è proprio la forma osservata. In anello chiuso la retroazione la contiene,
ma per fermarla deve tenere il robot puntato verso lo spigolo ($\varphi = -x_{ICR}/d$, circa
−18°), e quel termine $K_\psi\varphi$ va compensato da un errore di distanza:
$e_{ss} \approx K_\psi x_{ICR}/(K_d d) \approx 0.26$ m a regime. L'orbita dura troppo poco per
arrivarci, ma è l'effetto più grande dei tre (curva arancione: 0.43 m alla fine).

Lo stesso spostamento laterale fa anche uscire lo spigolo dal campo visivo: il LiDAR è a
$x = 0.103$ m e vede fino a ±114.6°, quindi uno spigolo al traverso di `base_link` è già a
109° dal sensore. Basta che `base_link` superi lo spigolo di 3.5 cm senza girare perché il
vertice finisca nella zona cieca posteriore; il riferimento salta allora al punto visibile più
vicino, più lontano del vertice (nella bag: `ref_distance` 0.36–0.47 m con distanza vera
0.30–0.34 m).

### 3.3 Ritardo dell'attuatore

Il feedforward si accende quando il robot ha già superato lo spigolo, ma la rotazione vera
arriva dopo $\tau + T_1 \approx 0.14$ s: intanto il robot prosegue dritto per
$v(\tau + T_1) \approx 5$ cm. In più il comando satura a `max_omega` nel primo tratto.

### 3.4 Insieme

Gli effetti non si sommano, si **amplificano**: il ritardo porta lo spigolo vicino alla zona
cieca, lo slittamento laterale ce lo spinge, la resa toglie la rotazione che servirebbe a
recuperare. Ciascuno da solo vale 3–13 cm, tutti e tre insieme 21 cm. Il banco con il modello
identificato riproduce Gazebo quasi alla perfezione (curva rossa contro i punti di
`decomposizione.png`: 0.37 / 0.47 / 0.51 m a 30° / 60° / 90° contro 0.38 / 0.47 / 0.52).

## 4. Le tre correzioni

Una per effetto, ciascuna con un parametro fisico identificato, nella sezione `robot:` di
`topics_sim.yaml` / `topics_real.yaml` (il passaggio al robot cambia un file, non il codice).

**Resa** (`yaw_yield`, controllore): si comanda

$$
\omega_{cmd} = \frac{\operatorname{sat}(\omega)}{\hat k}
$$

così il robot esegue la rotazione voluta, il feedforward produce davvero la curvatura $1/d$ e
l'anello chiuso ha i guadagni di progetto ($\omega_n$, $\zeta$) anche sulle pareti dritte.
`max_omega` limita la rotazione vera, quindi si satura prima di dividere.

**Punto di controllo nel centro di rotazione** (`icr_x` → `control_point_x`, rilevamento):
distanze e spigoli vengono riferiti al punto $P = (x_{ICR}, 0)$ invece che a `base_link`:

$$
p' = p - (x_{ICR},\,0), \qquad d' = d - n_x\,x_{ICR}
$$

(la retta e il suo angolo non cambiano). $P$ è l'unico punto del robot che **non ha velocità
laterale**: per lui il modello dell'uniciclo vale esattamente, quindi le equazioni della
sezione 2 tornano vere e l'orbita torna esatta. Effetto collaterale utile: $P$ è quasi dove
sta il LiDAR, quindi lo spigolo resta al traverso del sensore, lontano dalla zona cieca.
`base_link` gira su un cerchio di raggio $\sqrt{d_{ref}^2 + x_{ICR}^2} = 0.316$ m.

**Anteprima del feedforward** (`actuator_lag`, controllore + campo `wall_end_ahead` di
`WallInfo`): il rilevamento pubblica quanto manca, lungo la parete, alla fine del segmento
seguito; il controllore accende il feedforward quando

$$
0 \le \texttt{wall\_end\_ahead} \le v\,(\tau + T_1)
$$

così la rotazione vera comincia sullo spigolo e non 5 cm dopo. È il classico *preview* della
curvatura nell'inseguimento di traiettoria.

## 5. Risultati sul banco

Giro completo della stanza di Gazebo, distanza vera di `base_link` dalla parete
(`confronto_giro.csv`):

| modello | v | correzioni | RMS dritti | concavo min | convesso max |
|---|---|---|---|---|---|
| Gazebo | 0.4 | nessuna | 17.1 mm | 0.210 m | **0.514 m** |
| Gazebo | 0.4 | tutte | **3.8 mm** | 0.288 m | **0.328 m** |
| Gazebo | 0.6 | nessuna | 22.6 mm | 0.192 m | 0.568 m |
| Gazebo | 0.6 | tutte | 9.2 mm | 0.271 m | 0.359 m |
| reale | 0.4 | nessuna | 9.3 mm | 0.263 m | 0.464 m |
| reale | 0.4 | tutte | 3.5 mm | 0.292 m | 0.333 m |

(senza correzioni il banco dà 17 mm RMS e 0.51 m sul convesso, Gazebo 21.7 mm e 0.53 m: il
banco è affidabile.)

- **Spigolo convesso**: da 0.51 a 0.33 m, cioè il punto di controllo resta a ~0.30 m.
- **Rettilinei**: RMS da 17 a 4 mm. La coda del transitorio dopo ogni spigolo era quasi
  tutta dovuta allo stesso slittamento.
- **Spigoli concavi**: minimo da 0.21 a 0.29 m (prima la resa del 77% stringeva l'arco).

`decomposizione.png` separa gli effetti; `correzioni.png` le aggiunge una alla volta.

### Robustezza ai parametri sbagliati

Modello reale a 0.4 m/s, un parametro alla volta fuori dal valore vero:

| errore sul parametro | convesso min / max | RMS dritti |
|---|---|---|
| nessuno | 0.270 / 0.323 m | 3.5 mm |
| resa 0.80 invece di 0.89 | 0.249 / 0.315 m | 7.6 mm |
| resa 1.00 (non compensata) | 0.292 / 0.332 m | 5.1 mm |
| $x_{ICR}$ 0.04 invece di 0.085 | 0.294 / 0.386 m | 2.6 mm |
| $x_{ICR}$ 0.13 invece di 0.085 | **0.215** / 0.312 m | 6.0 mm |
| ritardo 0.05 o 0.25 s invece di 0.12 | 0.27 / 0.33 m | ~3 mm |

Degrada con gradualità. L'unico errore pericoloso è **sovrastimare $x_{ICR}$**: il robot taglia
lo spigolo. Nel dubbio, meglio un valore più piccolo.

## 6. Cosa resta

- **Uscita dall'orbita**: con le correzioni il robot esce con 3 cm di sorpasso verso la parete
  nuova (convesso min 0.265 m in Gazebo). È lo specchio del ritardo all'ingresso: il
  feedforward si spegne di colpo e la rotazione vera continua per $\tau + T_1$. Si potrebbe
  anticipare anche lo spegnimento; per ora non vale la complessità.
- **Verifica in Gazebo**: rifare la campagna (`run_wf.sh`, 0.2 / 0.4 / 0.6 m/s) e
  `criterio_uscita.py`. Atteso a 0.4 m/s: convesso max ~0.33 m, RMS dritti ~4–5 mm.
- **Robot reale**: i tre parametri sono stime da due bag non pensate per questo. Prova dedicata
  alla prossima sessione: rotazioni a comando costante (0.5 e 1.0 rad/s, ferme e con
  $v$ = 0.2) registrando `/imu`, `/cmd_vel`, `/scan`, poi `identifica_attuatore.py --reale`.

## 7. Stima in linea della resa (aggiunta il 9/12, pomeriggio)

Con la resa fissa nel file, $\hat k$ va misurato prima e cambia con il pavimento. Il
giroscopio misura la rotazione vera, quindi la resa si può stimare mentre il robot gira.

Il controllore conosce il comando che ha inviato e il ritardo dell'attuatore. Propaga il
comando in un primo ordine di costante di tempo `actuator_lag` e ottiene la rotazione che si
aspetterebbe con $k = 1$, cioè $u$, media sull'ultimo periodo. Il giroscopio, mediato sullo
stesso periodo, dà $\omega_{gyro} \approx k\,u$. A ogni ciclo:

$$
\hat k \leftarrow \hat k + \gamma\,\Delta t\left(\frac{\omega_{gyro}}{u} - \hat k\right)
$$

È un integratore sull'errore di rapporto ($\gamma$ = 2 1/s: in curva si assesta in ~0.5 s).
Si aggiorna solo quando $|u| > 0.3$ rad/s (sui dritti il rapporto non ha senso) e il comando
è quasi a regime (nei transitori il primo ordine non coglie il ritardo puro e il rapporto è
falso). Il comando inviato è $\operatorname{sat}(\omega)/\hat k$; `yaw_yield` nei file dei topic
diventa solo il valore di partenza. La stima è pubblicata su `/yaw_yield_estimate`.

Insieme è cambiato anche l'anticipo del feedforward: oltre al ritardo dell'attuatore conta
l'età della scansione (lo spigolo si vede in media mezzo periodo dopo):
$v\,(\tau + T_1 + \Delta t/2)$. Sul banco l'effetto è piccolo (convesso max 0.334 → 0.331 m).

Risultati sul banco (`stima_resa.py`, giro completo a 0.4 m/s, centro di rotazione corretto):

| caso | RMS dritti | concavo min | convesso max | $\hat k$ a fine prova |
|---|---|---|---|---|
| Gazebo, $k$ fisso e giusto (0.77) | 3.7 mm | 0.288 m | 0.331 m | 0.770 |
| Gazebo, $k$ fisso a 1 (non compensato) | 15.2 mm | 0.224 m | 0.348 m | — |
| Gazebo, **stimato partendo da 1** | 4.1 mm | 0.259 m | 0.317 m | 0.782 |
| cambio di pavimento 0.77 → 0.62, $k$ fisso | 7.9 mm | 0.244 m | 0.342 m | 0.770 |
| cambio di pavimento 0.77 → 0.62, **stimato** | 5.0 mm | 0.264 m | 0.320 m | 0.632 |
| reale, **stimato partendo da 1** | 3.4 mm | 0.290 m | 0.337 m | 0.888 |

- Partendo senza sapere nulla, la stima arriva a 0.83 nella prima curva e a 0.78 dopo qualche
  curva (vera 0.77): il prezzo è solo il primo spigolo concavo, un po' più stretto (0.259 m).
- Dopo un cambio di pavimento la stima segue (0.63 contro 0.62) alla curva successiva.
- Resta un errore sistematico di +1–3%: il modello del ritardo è un primo ordine, il robot ha
  anche un ritardo puro. Dal §5 un errore così sulla resa non si vede nelle prestazioni.
- Il centro di rotazione **non** si stima così: il giroscopio non vede lo scivolamento
  laterale. Resta un parametro di calibrazione (`icr_x`).

## 8. Homing (fase 5): `homing_banco.py`

La logica vera del nodo `homing` (`homing_logic.py` e `pianificatore.py`) in anello chiuso sul
modello cinematico con resa, ritardo e centro di rotazione delle PIANTE identificate, sulla
mappa d'occupazione della stanza di Gazebo. Sequenza: frenata, piano (Dijkstra per il punto P
lontano dalle pareti, fino a una posa di aggancio scelta simulando in anticipo la manovra
finale), inseguimento del percorso (pure pursuit su P), orientamento sul posto, aggancio con la
legge di Aicardi et al. (CDC 1994), rotazione finale.

Nove pose di partenza: quattro vicino alla partenza, cinque lontane con il robot che faceva
wall following a 0.4 m/s quando si preme H. Varianti: modelli Gazebo e reale, rumore di 1 cm
sulla posa, resa non compensata, e guidando base_link invece di P.

- Con il punto P: arrivo in tutti i 36 casi, entro 1.1-2.8 cm e 1.2°, in 10-57 s. Gioco
  minimo vero fra ingombro e pareti sempre positivo (il più piccolo, 1.7 cm, è la posa di
  partenza della prova "fine giro", già vicina al muro).
- Guidando base_link l'aggancio non converge in nessun caso (fallito dopo le ripianificazioni).
- La partenza di Gazebo è in un angolo con la parete alle spalle: un aggancio in avanti
  dovrebbe arrivare dalla parete, quindi il pianificatore sceglie sempre la retromarcia
  (consentita solo da 0.5 m: 45-55 cm di retromarcia per prova).
- Durante l'aggancio la manovra residua si ri-simula ogni 0.5 s con un margine più stretto di
  quello del piano (1.5 contro 4 cm): senza questa isteresi, con 1 cm di rumore sulla posa, il
  ricontrollo faceva ripianificare all'infinito.

`homing_banco.csv`: una riga per prova. `homing_banco.png`: a sinistra le tracce nella stanza
(cerchio = H, croce = posa di aggancio), a destra l'aggancio nell'angolo della partenza.

## Bibliografia

- J. L. Martínez, A. Mandow, J. Morales, S. Pedraza, A. García-Cerezo, *Approximating
  kinematics for tracked mobile robots*, Int. J. Robotics Research 24(10), 2005.
- A. Mandow, J. L. Martínez, J. Morales, J. L. Blanco, A. García-Cerezo, J. González,
  *Experimental kinematics for wheeled skid-steer mobile robots*, IEEE/RSJ IROS 2007.
- M. Aicardi, G. Casalino, A. Balestrino, A. Bicchi, *Closed loop smooth steering of
  unicycle-like vehicles*, 33rd IEEE CDC, 1994.
