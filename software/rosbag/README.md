# Recorded bags

The bags are not tracked by git, this index is. Record with `rosbag/record_bag.sh`, which names the folder, stores the description and the commit in the bag metadata and adds a row here. Fill in the result afterwards.

| Bag | Commit | What was being tested | Result |
|---|---|---|---|
| 2026-12-27_1559_overlapping-maps | ca8d3fd | First autonomous run with loop closure | Two overlapping maps: wheels slipping on carpets |
| 2026-12-27_1846_wheel-slip-and-relocalization | 4916e77 | Stall detection, gyro fusion, moving the car by hand | Final error 1.4 cm and 0.9 deg, slip ignored, one loop closure |
| 2026-12-27_2040_start-from-standstill | c78a414 | Starting from standstill with every controller | Starts in 0.3-0.9 s, stops 14-28 cm past the goal |
| 2026-12-27_2148_arrival-and-impacts | 7dee6c6 | Arrival, reverse, curves, impact detection | Arrival within 2 cm (median), 7 impacts in autonomous modes |
| 2026-12-27_2343_mpc-reverse | 19aa184 | MPC e PID_MPC con pesi nuovi: curve, retromarcia, arrivo al goal | MPC reverses; PID_MPC steering at the limit 11% of the time (was 72%); 3 impacts; 3 stops short of goals placed within 10 cm of an obstacle |
| 2026-12-28_1758_near-goal | 572f10a | Urti vicino al goal con MPC e PID_MPC, con camera dopo lo spostamento del cavo | Solo per la camera: immagini scure, righe corrotte nel 31% dei fotogrammi, guida a scatti (comando motori a zero 21 volte) |
| 2026-12-28_1802_near-goal | 572f10a | Controllori e planner vicino al goal, MPC e PID_MPC, senza camera | 13 urti. Percorsi troppo stretti per la tolleranza di mezza cella, nessun rallentamento in curva, sterzo in ritardo di circa 0,3 s |
| 2026-12-28_1824_near-goal-2 | 572f10a | Controllori e planner vicino al goal, MPC e PID_MPC, senza camera | 3 urti. Wi-Fi molto degradato e LiDAR muto 11 volte (fino a 2,7 s): senza costmap il local planner non evita gli ostacoli |
| 2026-12-28_2205_delay-comp | 1c5bde3 | Previsione del ritardo 0,25 s, curve rallentate, planner senza tolleranza | |
| 2026-12-28_2222_delay-comp | 1c5bde3 | Previsione del ritardo 0,25 s, curve rallentate, planner senza tolleranza | Problema elettrico allo sterzo (risposta mancata 8 volte, ritardo fino a 0,4 s): non usare per tarare. 10 urti |
| 2026-12-28_2243_delay-comp-2 | 1c5bde3 | Previsione del ritardo 0,25 s, curve rallentate, planner senza tolleranza | 3 urti in 830 s. Errore in velocita ridotto con PID_MPC e Stanley; ritardo dello sterzo misurato 0,14-0,20 s; percorsi locali non guidabili 10%; motori fermi sotto sforzo per 6 s |
| 2026-12-28_2348_no-zigzag | 0b472b3 | Ritardo 0,16 s, planner senza percorsi non guidabili | Nessun urto in autonomo in 170 m (3 in manuale), errore 95% entro 5,5 cm, nessun percorso non guidabile. Restano 12 soste a motori fermi sotto comando e goal senza percorso globale |
| 2026-12-29_1642_relaxed-goal | 40886b7 | Planner globale: goal non persi, ripiego 30 cm e 30 gradi, rinuncia dopo 3 fallimenti | Nessun goal perso, «No path» da 86 a 9. 6 urti in 256 m in autonomo, 4 arrivando veloce in fondo a percorsi che finiscono vicino a un ostacolo. Ferma per percorso bloccato 22% del tempo |
| 2027-01-01_1459_final | b290640 | Giro finale per il video: LiDAR su GPIO, camera e costmap | Ferma per percorso bloccato circa 308 s su 680 (118 in manuale); 336 dei 349 percorsi globali controllati durante i blocchi toccano un ostacolo entro 40 cm dalla partenza |
| 2027-01-01_1549_final | 0379986 | Planner globale con ostacoli LiDAR e tolleranza alla partenza corretta | Meno blocchi, ma 220 ripianificazioni (una ogni 0,5 s) e continui cambi di itinerario |
| 2027-01-01_1603_final | 0379986 | Come sopra, giro breve | 18 ripianificazioni, 12 con cambio drastico di percorso |
