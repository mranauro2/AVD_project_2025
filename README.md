# CARLA Autonomous Driving Project


## Come utilizzare start_all.sh e stop_all.sh

Per gestire facilmente l'avvio e l'arresto dell'ambiente simulato tramite Docker, sono forniti due script che devono essere modificati opportunamente in base ai nomi assegnati ai container server e client:

### Avvio dell'ambiente

Il file bash `start_all.sh` permette di avviare in maniera automatica i container per il server e il client e, allo stesso tempo, apre due terminali già collegati al container del client in modo da poter avviare il server http e lo script `run_test.sh` necessari per la simulazione. Affinché lo script `start_all.sh` funzioni correttamente è necessario modificare i nomi assegnati al container del server e del client.

```bash
#!/bin/bash

gnome-terminal -- bash -c "./docker_run_server.sh;"
gnome-terminal -- bash -c "./docker_run_client.sh; exec bash;"
sleep 10
gnome-terminal -- bash -c "docker exec -it <nome_istanza_client> bash; exec bash"
```

### Arresto dell'ambiente
Per fermare l'esecuzione dei container server e client avviati è possibile utilizzare lo script stop_all.sh modificando opportunamente i nomi dei container avviati

```bash
#!/bin/bash

echo "Stopping all Docker containers..."
docker ps

echo "Stopping carla-client-instance-moan..."
docker stop <nome_client_container>

echo "Stopping carla_server_moan..."
docker stop <nome_server_container>

echo "All Docker containers stopped."
docker ps
```

---


## Obiettivo e Scopo del Progetto

Questo progetto è finalizzato alla simulazione, sviluppo e valutazione di agenti di guida autonoma in scenari urbani realistici, mediante l’uso del simulatore CARLA (Car Learning to Act). L’obiettivo principale è testare la robustezza e l’affidabilità dell’agente nel rispetto del codice della strada, nella gestione degli ostacoli e nell’interazione con pedoni, ciclisti, veicoli e segnali stradali. Il lavoro è stato svolto nell’ambito delle attività accademiche del DIEM (Dipartimento di Ingegneria dell’Informazione ed Elettrica e Matematica Applicata) dell’Università di Salerno.

---

## Project Overview

Il progetto implementa un’architettura client-server in cui il server CARLA esegue la simulazione ambientale, mentre il client esegue l’agente di guida autonoma. L’ambiente è gestito interamente tramite contenitori Docker per garantire consistenza e isolamento.

---

## Componenti Principali

1. **CARLA Server**: ospita il mondo simulato.
2. **CARLA Client**: esegue l’agente e raccoglie dati sulle performance.
3. **Leaderboard Evaluator**: valuta le performance secondo metriche e scenari definiti.

---

## Scenari di Test

* Cambi di corsia e sorpassi.
* Interazioni a incroci e rotatorie.
* Rispetto di segnali di stop e semafori.
* Precedenza a veicoli d’emergenza.
* Rilevamento e interazione con pedoni e ciclisti.
* Guida in presenza di traffico urbano complesso.

---

## Struttura del Progetto

* `run_test.sh`: esegue il test dell’agente.
* `clear_setup.sh`: pulizia dell’ambiente.
* `docker_run_server.sh`: avvio del server CARLA.
* `docker_run_client.sh`: avvio del client CARLA.
* `start_all.sh`: avvio simultaneo di server e client.
* `stop_all.sh`: arresta tutti i contenitori Docker.

---

## Metriche di Valutazione

La valutazione delle performance si basa su:

### 1. Global Driving Score (GDS)

$\text{GDS} = \text{Route Completion} \times \text{Infraction Penalty}$

### 2. Route Completion (RC)

Percentuale della distanza percorsa correttamente.

### 3. Infraction Penalty (IP)

Prodotto dei coefficienti associati a ciascuna infrazione:

| Infrazione                               | Penalità               |
| ---------------------------------------- | ---------------------- |
| Collisione con pedone                    | 0.50                   |
| Collisione con altro veicolo             | 0.60                   |
| Collisione con elemento statico          | 0.65                   |
| Passaggio con semaforo rosso             | 0.70                   |
| Stop ignorato                            | 0.80                   |
| Timeout di scenario                      | 0.70                   |
| Velocità inferiore al minimo             | 0.70                   |
| Mancata precedenza a veicolo d’emergenza | 0.70                   |
| Guida fuori strada                       | Nessun contributo a RC |

---

## Shutdown Events

Eventi che causano l’interruzione della simulazione:

* **Route Deviation**: deviazione > 30 metri.
* **Agent Blocked**: nessuna azione per 180 s.
* **Simulation Timeout**: assenza di comunicazione per 60 s.
* **Route Timeout**: tempo massimo percorso superato.

---

## Agente di Guida Autonoma

### BehaviorAgent

L’agente è progettato per:

* Navigare verso una destinazione seguendo il percorso più breve.
* Rispettare limiti di velocità, semafori e segnali.
* Evitare ostacoli e mantenere la distanza di sicurezza.
* Adattare il comportamento da cauto ad aggressivo.

### Parametri di Controllo

**Longitudinale:**

```
K_P = 0.888
K_I = 0.0768
K_D = 0.05
Δt = 0.05
```

**Laterale:**

```
K_V = 4
K_S = 1
Δt = 0.05
```

---

## Come Avviare i Contenitori Docker

1. Avviare server e client:

   ```bash
   ./start_all.sh
   ```
2. Verificare che siano attivi:

   ```bash
   docker ps
   ```

---

## Come Arrestare i Contenitori Docker

1. Arrestare tutti i contenitori:

   ```bash
   ./stop_all.sh
   ```
2. Verificare che siano stati fermati:

   ```bash
   docker ps
   ```

---

## Risultati della Valutazione

I risultati sono salvati in un file JSON con i seguenti indicatori:

* **SCORE\_COMPOSED**: Global Driving Score.
* **SCORE\_ROUTE**: percentuale di completamento.
* **SCORE\_PENALTY**: penalità globale.
* **INFRACTIONS**: lista dettagliata delle infrazioni.
* **STD\_DEV**: deviazioni standard delle metriche.
* **META**: durata e lunghezza delle simulazioni.

---

## Riferimenti

* [CARLA Simulator Documentation](https://carla.readthedocs.io)
* [Baseline Agent - Google Drive](https://drive.google.com/file/d/1-RnXxHVlVUCp1tgZZFk0v99URgvIuQ2Y/view)


---

## Valori usati per la calibrazione PID


|$K_P$   |$K_I$   |$K_D$   | Risultato (a 30 km/h)   |
| ------ | ------ | ------ | ------------ |
|0.888   |0.0768  |0.05    | Impiega troppo tempo a salire + non è perfettamente a regime |
|1.0     |0.0768  |0.05    | Salita totale circa 3s |
|1.5     |0.0768  |0.05    | DIminuisce il tempo di salita ma non di tanto + inizia ad oscillare |
|1.5     |0.0768  |0.15    | Continua ad oscillare |
|1.5     |1.0     |0.15    | Same |
|1.5     |0.7     |0.1     | Same |
|3.0     |0.7     |0.1     | OScilla |
|1.5     |0.7     |0.15    | OScilla |
| ------ | ------ | ------ | ------------ |
|        |        |        | Qualsiasi cosa faccia non cambia quasi per nulla |
|1.7     |0.7     |0.3     | Migliora l'oscillazione |
|1.7     |0.7     |0.6     | Migliora l'oscillazione |

---

## Autori

*   [Pietro Martano](https://github.com/pietroemme)
*   [Angelo Molinario](https://github.com/AngeloMolinario)
*   [Massimiliano Ranauro](https://github.com/mranauro2)
*   [Antonio Sessa](https://github.com/Antuke)