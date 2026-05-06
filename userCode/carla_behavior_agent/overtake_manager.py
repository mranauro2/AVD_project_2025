import carla
import numpy as np
import math
from basic_agent import BasicAgent
from local_planner import RoadOption
import os
from datetime import datetime
import time


class OvertakeManager(BasicAgent):
    """
    OvertakeManager gestisce la logica di sorpasso per un veicolo autonomo.
    Il sorpasso avviene in più fasi e viene controllato ad ogni step.
    Estende BasicAgent per sfruttare i metodi di generazione path e lane change.
    """

    # Stati del sorpasso
    IDLE = 0
    PREPARE = 1
    CHANGE_LANE = 2
    OVERTAKE = 3
    RETURN_LANE = 4
    COMPLETE = 5

    LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'logs')
    LOG_FILE = os.path.join(LOG_DIR, 'Overtaker_log.txt')

    def __init__(self, vehicle, world, map_inst, local_planner=None):
        super().__init__(vehicle, map_inst=map_inst)
        self._vehicle = vehicle
        self._world = world
        self._map = map_inst
        self._local_planner = local_planner or self._local_planner

        self._state = OvertakeManager.IDLE

        self._target_lane = None
        self._original_lane = None

        self._overtake_plan = None
        self._return_plan = None

        self._overtake_start_time = None
        self._overtake_timeout = 185  # seconds, safety timeout for overtake

        self._safe_distance = 150  # meters, minimum distance to check for vehicles in target lane
        self._overtake_distance = 15  # meters, distance to drive in overtake lane
        self._lane_change_distance = 8  # meters, distance over which lane change should occur

        # Obstacle that we're overtaking
        self._obstacle_vehicle = None
        self._obstacle_static = None
        self._obstacle_to_overtake = None

        # Ensure log directory exists
        if not os.path.exists(self.LOG_DIR):
            os.makedirs(self.LOG_DIR)
        else:
            # Clear the log file if it already exists
            with open(self.LOG_FILE, "w") as f:
                f.write("")

        self._log_event("INIT", "OvertakeManager initialized.")

    def _log_event(self, event, message=""):
        """Log an event with timestamp to the log file"""
        now = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")
        log_line = f"[{now}] [{event}] {message}\n"
        with open(self.LOG_FILE, "a") as f:
            f.write(log_line)

    def start_overtake(self, obstacle=None, is_static=False):
        """
        Inizia la procedura di sorpasso.

        Args:
            obstacle: L'ostacolo (veicolo o oggetto statico) da sorpassare
            is_static: True se l'ostacolo è statico, False se è un veicolo

        Returns:
            bool: True se il sorpasso è stato avviato, False altrimenti
        """
        if self._state != OvertakeManager.IDLE:
            self._log_event("ERROR",
                            "Cannot start overtake, already in progress. Current state: {}".format(self._state))
            return False

        # Salva la route originale prima di iniziare il sorpasso

        self._state = OvertakeManager.PREPARE  # Passo allo stato di preparazione in cui genererò il percorso di sorpasso
        self._overtake_start_time = time.time()

        self._obstacle_to_overtake = obstacle
        # Memorizza l'ostacolo da sorpassare
        if is_static:
            self._obstacle_static = obstacle
            self._obstacle_vehicle = None
            self._log_event("START", "Starting overtake of static obstacle")
        else:
            self._obstacle_vehicle = obstacle
            self._obstacle_static = None
            self._log_event("START", "Starting overtake of vehicle {}".format(obstacle.id if obstacle else "unknown"))

        return True

    def _fix_return_path(self, waypoint, return_direction='right', distance=6.0):
        """
        Calcola un punto finale corretto per il percorso del sorpasso.

        Args:
            waypoint (tuple): Una coppia (waypoint, RoadOption) che rappresenta il punto finale del sorpasso.
            return_direction (str): Direzione in cui tornare dopo il sorpasso ('right' o 'left'). Default 'right'.
            - Il primo waypoint sulla corsia parallela nella direzione di ritorno, ad una certa distanza.
            - Il valore di RoadOption associato al waypoint di partenza.
        """

        # prendo il wp  nella corsia opposta all'ultimo wp del path
        parallel_wp = waypoint[0].get_right_lane() if return_direction == 'left' else waypoint[0].get_left_lane()
        # prendo il wp distante 6 metri al wp parallelo
        next_wp = parallel_wp.next(distance)
        # prendo il wp ancora seguente
        next_next_wp = next_wp[0].next(distance)

        roption = RoadOption.CHANGELANELEFT if return_direction == 'left' else RoadOption.CHANGELANERIGHT

        return [(next_wp[0], roption), (next_next_wp[0], roption)]

    def _generate_overtake_path(self, waypoint, direction='left', distance_in_overtake_lane=15, distance_change_lane = 8,distance_to_renter=2):
        """
        Genera il percorso per il sorpasso.

        Args:
            waypoint: Waypoint corrente del veicolo
            direction: Direzione del sorpasso ('left' o 'right')

        Returns:
            list: Lista di coppie (waypoint, RoadOption) per il sorpasso
        """
        # Save original route if using the provided local planner
        if self._local_planner:
            self._original_route = list(self._local_planner.get_plan())
            self._log_event("SAVE", f"Saved original route with {len(self._original_route)} waypoints")

        self._log_event("PLAN", f"Generating overtake path in {direction} direction")

        # Find current and target lane info
        current_wp = waypoint
        self._original_lane = current_wp.lane_id
        if direction == 'left':
            return_direction = 'right'
            target_wp = current_wp.get_left_lane()
            if target_wp:
                self._target_lane = target_wp.lane_id
        else:
            return_direction = 'left'
            target_wp = current_wp.get_right_lane()
            if target_wp:
                self._target_lane = target_wp.lane_id
        vehicle_len = self._vehicle.bounding_box.extent.x * 2
        # Genera il percorso utilizzando il metodo del BasicAgent
        self._log_event(f"\n\nDISTANZA IN OTHER LANE = {distance_in_overtake_lane}\nDISTANZA NELLA STESSA CORSIA = {distance_to_renter}\nDISTANZA IN CHANGE LANE={distance_change_lane}")
        self._log_event(f"Lunghezza del veicolo = {self._vehicle.bounding_box.extent.x * 2}")
        path = self._generate_lane_change_path(
            waypoint,
            direction=direction,
            distance_same_lane=distance_change_lane - max(vehicle_len * 2, 5),  # Breve distanza nella corsia corrente
            distance_other_lane=distance_in_overtake_lane + vehicle_len * 2.5,  # Distanza nella corsia di sorpasso
            lane_change_distance=2,  # Distanza per il cambio corsia
            check=False,
            step_distance=self._sampling_resolution,
            opposite_direction=True
        )

        # Update the local planner with the new path if available
        if self._local_planner and path:
            self._local_planner.set_global_plan(path)

        self._log_event("PLAN", f"Generated final path with {len(path)} waypoints")
        generated_plan_string = "\n****\n".join([
                                                    f"Road ID: {wp[0].road_id},\n\t Lane ID: {wp[0].lane_id},\n\t Lane Type: {wp[0].lane_type},\n\t Lane change: {wp[0].lane_change},\n\tWaypoint: {wp[0]}\n\t"
                                                    for wp in path])
        self._log_event("PLAN", f"Generated final plan:\n{generated_plan_string}")

        return path

    def _get_current_lane_id(self):
        """
        Ottiene l'ID della corsia corrente del veicolo.

        Returns:
            int: ID della corsia corrente
        """
        vehicle_loc = self._vehicle.get_location()
        vehicle_wp = self._map.get_waypoint(vehicle_loc)
        return vehicle_wp.lane_id

    def step(self, waypoint, debug=True):
        """
        Esegue un passo dell'automa a stati finiti.
        Deve essere chiamato ad ogni frame.

        Args:
            waypoint: Waypoint corrente del veicolo

        Returns:
            int: Lo stato corrente del manager dopo l'esecuzione del passo
        """
        # Disegna la route di sorpasso per visualizzare il percorso
        if debug:
            self.draw_overtake_path()

        # Verifica timeout di sicurezza
        if self._state != OvertakeManager.IDLE and self._state != OvertakeManager.COMPLETE:
            if self._overtake_start_time and time.time() - self._overtake_start_time > self._overtake_timeout:
                self._log_event("TIMEOUT", "Overtake timeout reached, resetting to IDLE")
                self._state = OvertakeManager.IDLE
                self._overtake_plan = None
                self._return_plan = None
                self._target_lane = None
                self._original_lane = None
                self._overtake_start_time = None
                return self._state

        # Gestione degli stati
        if self._state == OvertakeManager.IDLE:
            # Nessuna azione in idle, aspetta start_overtake()
            pass

        elif self._state == OvertakeManager.PREPARE:
            # In fase di PREPARE, genera il percorso una sola volta

            left_lane_wp = waypoint.get_left_lane().next(1.0)[0]
            if left_lane_wp is not None:
                distance_change_lane, distance_in_overtake_lane, distance_to_renter = self.compute_distance_to_clear_obstacles(self._obstacle_to_overtake)
                self._log_event(f"DISTANZA DA PERCORRERE NELLA CORSIA OPPOSTA = {distance_in_overtake_lane}")
                self._log_event(f"DISTANZA DAL PRIMO OSTACOLO = {distance_change_lane}")
                self._safe_distance = (distance_change_lane + distance_in_overtake_lane + distance_to_renter)*1.5


                if self.is_lane_clear_improved(left_lane_wp, self._safe_distance, opposite_direction=True):
                    self._state = OvertakeManager.CHANGE_LANE
                    if not self._overtake_plan:
                        self._overtake_plan = self._generate_overtake_path(waypoint,  'left' ,
                                                                   distance_in_overtake_lane=distance_in_overtake_lane,
                                                                   distance_change_lane = distance_change_lane,
                                                                   distance_to_renter = distance_to_renter)
                    self._log_event("CHANGE", "Lane is clear, moving to CHANGE_LANE state")

        elif self._state == OvertakeManager.CHANGE_LANE:
            # Verifica se siamo nella corsia target
            current_lane_id = self._get_current_lane_id()

            if current_lane_id == self._target_lane:
                self._state = OvertakeManager.OVERTAKE
                self._log_event("CHANGE", f"Reached target lane {self._target_lane}, moving to OVERTAKE state")

        elif self._state == OvertakeManager.OVERTAKE:
            if self._get_current_lane_id() == self._original_lane:
                self._state = OvertakeManager.RETURN_LANE
                self._log_event("CHANGE", "Moving to RETURN_LANE state")

        elif self._state == OvertakeManager.RETURN_LANE:
            # Verifica se siamo tornati nella corsia originale
            current_lane_id = self._get_current_lane_id()

            if current_lane_id == self._original_lane:
                self._state = OvertakeManager.COMPLETE
                self._log_event("CHANGE", f"Returned to original lane {self._original_lane}, moving to COMPLETE state")

        elif self._state == OvertakeManager.COMPLETE:
            # Resetta lo stato e torna in IDLE
            self._log_event("COMPLETE", "Overtake completed, resetting to IDLE")
            self._local_planner.set_global_plan(self._original_route)  # Ripristina la route originale
            self._original_route = None
            self._state = OvertakeManager.IDLE
            self._overtake_plan = None
            self._return_plan = None
            self._target_lane = None
            self._original_lane = None
            self._overtake_start_time = None
            self._obstacle_vehicle = None
            self._obstacle_static = None

        return self._state

    def abort(self):
        """Abort the sequence of overtake if still in OvertakeManager.PREPARE state"""
        if self._state == OvertakeManager.PREPARE:
            self._original_route = None
            self._state = OvertakeManager.IDLE
            self._overtake_plan = None
            self._return_plan = None
            self._target_lane = None
            self._original_lane = None
            self._overtake_start_time = None
            self._obstacle_vehicle = None
            self._obstacle_static = None
            return True
        return False

    def _is_lane_clear(self, target_lane_waypoint, check_distance, opposite_direction=False):
        """Checks if the target lane is clear for a certain distance."""
        # Check for other vehicles in the target lane
        ego_forward_vector = self._vehicle.get_transform().get_forward_vector()

        for i in range(1, int(check_distance / 2.0)):  # Check every 2 meters
            wp_check = target_lane_waypoint.previous(2.0 * i)[0] if opposite_direction else \
            target_lane_waypoint.next(2.0 * i)[0]
            if not wp_check:  # No more waypoints in this lane
                break

            # Check for vehicles
            for vehicle in self._world.get_actors().filter('vehicle.*'):
                if vehicle.id == self._vehicle.id:
                    continue
                # A simple location check, could be improved with bounding boxes and orientation
                if vehicle.get_location().distance(wp_check.transform.location) < 5.0:  # 5m proximity threshold
                    # Check if this vehicle is in the same lane approximately
                    vehicle_wp = self._map.get_waypoint(vehicle.get_location(), project_to_road=True,
                                                        lane_type=carla.LaneType.Driving)
                    if vehicle_wp and vehicle_wp.lane_id == wp_check.lane_id and vehicle_wp.road_id == wp_check.road_id:
                        # A vehicle is in the target lane segment. The lane is not clear.
                        other_vehicle_forward_vector = vehicle.get_transform().get_forward_vector()
                        dot_product = ego_forward_vector.x * other_vehicle_forward_vector.x + \
                                      ego_forward_vector.y * other_vehicle_forward_vector.y
                        if dot_product < 0:  # Vehicles are moving in opposite directions 
                            self._log_event(f"[LEFT LANE] Oncoming vehicle detected: {vehicle.id}")

                        #     print(f"[LEFT LANE] Vehicle (ID: {vehicle.id}) detected in path.")

                        return False  # Lane is not clear because a vehicle is in the path
            # Could add pedestrian checks here too if necessary
        return True

    def draw_overtake_path(self, lifetime=0.1):
        """
        Disegna la route di sorpasso nel simulatore con punti arancioni.

        Args:
            lifetime: Durata della visualizzazione in secondi
        """
        if not self._overtake_plan:
            return

        # Colore arancione per il percorso di sorpasso
        orange = carla.Color(255, 165, 0)

        # Disegna ogni waypoint nel percorso di sorpasso
        for i, (wp, _) in enumerate(self._overtake_plan):
            # Disegna un punto per ogni waypoint
            self._world.debug.draw_point(
                wp.transform.location + carla.Location(z=0.5),
                size=0.1,
                color=orange,
                life_time=lifetime
            )

            # Disegna una linea tra i waypoint consecutivi
            if i < len(self._overtake_plan) - 1:
                next_wp, _ = self._overtake_plan[i + 1]
                self._world.debug.draw_line(
                    wp.transform.location + carla.Location(z=0.5),
                    next_wp.transform.location + carla.Location(z=0.5),
                    thickness=0.1,
                    color=orange,
                    life_time=lifetime
                )

        # Se c'è un percorso di ritorno, disegnalo in blu
        if self._return_plan:
            blue = carla.Color(0, 0, 255)
            for i, (wp, _) in enumerate(self._return_plan):
                self._world.debug.draw_point(
                    wp.transform.location + carla.Location(z=0.5),
                    size=0.1,
                    color=blue,
                    life_time=lifetime
                )

                if i < len(self._return_plan) - 1:
                    next_wp, _ = self._return_plan[i + 1]
                    self._world.debug.draw_line(
                        wp.transform.location + carla.Location(z=0.5),
                        next_wp.transform.location + carla.Location(z=0.5),
                        thickness=0.1,
                        color=blue,
                        life_time=lifetime
                    )

    def is_obstacle_overtake(self, obstacle_location=None):
        """
        Determina se un ostacolo è sufficientemente distante alle spalle del veicolo
        per considerare il sorpasso completato.

        Args:
            obstacle_location: La posizione dell'ostacolo da superare.
                Se None, usa l'ostacolo memorizzato o una posizione predefinita

        Returns:
            bool: True se l'ostacolo è a più di 10 metri alle spalle, False altrimenti
        """
        # Se non viene fornita una posizione specifica, cerca di usare l'ostacolo memorizzato
        if obstacle_location is None:
            if self._obstacle_vehicle:
                obstacle_location = self._obstacle_vehicle.get_location()
            elif self._obstacle_static:
                obstacle_location = self._obstacle_static.get_location()
            else:
                # Se non c'è alcun ostacolo da verificare, restituisci False
                self._log_event("INFO", "No obstacle to check for overtake completion")
                return False

        # Ottieni la posizione e la direzione del veicolo ego
        ego_location = self._vehicle.get_location()
        ego_transform = self._vehicle.get_transform()
        ego_forward = ego_transform.get_forward_vector()

        # Calcola il vettore dall'ego all'ostacolo
        to_obstacle = obstacle_location - ego_location

        # Calcola la distanza longitudinale (proiezione del vettore sulla direzione di marcia)
        # Un valore negativo indica che l'ostacolo è alle spalle
        longitudinal_dist = ego_forward.x * to_obstacle.x + ego_forward.y * to_obstacle.y

        # Controlla se l'ostacolo è sufficientemente distante alle spalle (almeno 10 metri)
        if longitudinal_dist < -10.0:
            self._log_event("OVERTAKE", f"Obstacle is {abs(longitudinal_dist):.2f}m behind, overtake complete")
            return True
        else:
            # Se l'ostacolo è ancora davanti o non sufficientemente distante, il sorpasso non è completato
            if longitudinal_dist > 0:
                self._log_event("OVERTAKE", f"Obstacle is still {longitudinal_dist:.2f}m ahead")
            else:
                self._log_event("OVERTAKE", f"Obstacle is only {abs(longitudinal_dist):.2f}m behind, not enough")
            return False

    def compute_distance_to_clear_obstacles(self, obstacle: carla.Actor, max_distance=50):
        """
            Calcola una distanza semplificata. Prima identifica l'ultimo ostacolo
            in una potenziale catena che inizia con 'obstacle'. Poi calcola la distanza
            dal veicolo ego a questo ultimo ostacolo.
            Restituisce:
            1. Distanza dall'ego al primo ostacolo.
            2. Lunghezza stimata della "catena" tra il primo e l'ultimo ostacolo (esclusa lunghezza dell'ultimo).
            3. Lunghezza dell'ultimo ostacolo.
        """

        self._log_event(f"OSTACOLO DA SUPERARE INIZIALE {obstacle}")

        if not obstacle or not hasattr(obstacle, 'id'):
            self._log_event("ERRORE: Ostacolo iniziale non valido.")
            return 0.0, 5.0, 2.0  # Valori di default sensati

        vehicle_loc = self._vehicle.get_location()
        vehicle_len = self._vehicle.bounding_box.extent.x * 2

        last_obstacle = obstacle
        first_obstacle_loc = obstacle.get_location()  # Posizione del primo ostacolo
        first_distance = vehicle_loc.distance(first_obstacle_loc)

        all_nearby_actors = self._get_all_actors_within_distance(distance=max_distance)

        potential_followers = [
            act for act in all_nearby_actors
            if act.id != self._vehicle.id and act.id != obstacle.id
        ]

        current_search_anchor = obstacle  # Rinomino per chiarezza
        processed_follower_ids = set()

        self._log_event(f"Distanza iniziale all'ostacolo {obstacle.id}: {first_distance:.2f}m")

        while True:
            current_anchor_loc = current_search_anchor.get_location()
            self._log_event("\n***************************\n")
            self._log_event(f"ANCORA DI RICERCA CORRENTE = {current_search_anchor} (ID: {current_search_anchor.id})")

            current_anchor_wp = self._map.get_waypoint(
                current_anchor_loc,
                project_to_road=True,
                lane_type=carla.LaneType.Driving
            )
            if not current_anchor_wp:
                self._log_event(
                    f"Ancora di ricerca {current_search_anchor.id} non trovata su una driving lane. Interruzione catena.")
                break

            next_obstacle_candidate = None
            min_s_distance_to_next = float('inf')  # Distanza 's' dal current_anchor al prossimo candidato

            next_possible_obstacles = [p_obs for p_obs in potential_followers if p_obs.id not in processed_follower_ids]

            for obs_follower in next_possible_obstacles:
                obs_follower_loc = obs_follower.get_location()
                obs_follower_wp = self._map.get_waypoint(
                    obs_follower_loc,
                    project_to_road=True,
                    lane_type=carla.LaneType.Driving
                )
                if not obs_follower_wp:
                    continue

                if (obs_follower_wp.road_id == current_anchor_wp.road_id and
                        obs_follower_wp.lane_id == current_anchor_wp.lane_id and
                        self._is_follower(obs_follower, current_search_anchor)):

                    # Calcolo del gap fisico
                    dist_centers_3d = current_anchor_loc.distance(obs_follower_loc)
                    current_anchor_half_len = current_search_anchor.bounding_box.extent.x
                    obs_follower_half_len = obs_follower.bounding_box.extent.x
                    actual_physical_gap = dist_centers_3d - current_anchor_half_len - obs_follower_half_len

                    # Debug drawing
                    self._world.debug.draw_string(
                        obs_follower_wp.transform.location + carla.Location(z=2.5),
                        f"Follower: {obs_follower.id}\nGap: {actual_physical_gap:.1f}m\ns_diff: {obs_follower_wp.s - current_anchor_wp.s:.1f}",
                        color=carla.Color(255, 100, 100),
                        life_time=5.0
                    )
                    self._world.debug.draw_string(
                        current_anchor_wp.transform.location + carla.Location(z=3.0),
                        f"Anchor: {current_search_anchor.id}",
                        color=carla.Color(100, 255, 100),
                        life_time=5.0
                    )

                    self._log_event(
                        f"ANCORA({current_search_anchor.id}) -> FOLLOWER({obs_follower.id}): "
                        f"Gap Fisico = {actual_physical_gap:.2f} Metri"
                    )

                    follow_threshold = 10.0  # metri

                    if actual_physical_gap <= follow_threshold and actual_physical_gap >= -0.5:  # Tolleranza per leggere sovrapposizioni
                        # Calcola la distanza s tra l'ancora corrente e il potenziale follower
                        s_distance_anchor_to_follower = abs(obs_follower_wp.s - current_anchor_wp.s)

                        if s_distance_anchor_to_follower < min_s_distance_to_next:
                            min_s_distance_to_next = s_distance_anchor_to_follower
                            next_obstacle_candidate = obs_follower
                            self._log_event(
                                f'  -> CANDIDATO VALIDO: {next_obstacle_candidate.id} (s_dist: {s_distance_anchor_to_follower:.2f}m)')

            if next_obstacle_candidate:
                last_obstacle = next_obstacle_candidate
                current_search_anchor = next_obstacle_candidate
                processed_follower_ids.add(next_obstacle_candidate.id)
                self._log_event(
                    f"CATENA ESTESA: NUOVO last_obstacle = {last_obstacle.id}, NUOVA ANCORA = {current_search_anchor.id}")
            else:
                self._log_event("Nessun altro ostacolo valido trovato per estendere la catena.")
                break

        last_obstacle_loc = last_obstacle.get_location()
        last_obstacle_len = last_obstacle.bounding_box.extent.x * 2

        self._log_event(f"ULTIMO OSTACOLO FINALE DELLA CATENA: {last_obstacle} (ID: {last_obstacle.id})")

        # Distanza dall'ego (posizione attuale) al centro dell'ultimo ostacolo identificato
        distance_ego_to_center_of_last = vehicle_loc.distance(last_obstacle_loc)
        self._log_event(
            f"DISTANZA EGO A CENTRO ULTIMO OSTACOLO ({last_obstacle.id}) = {distance_ego_to_center_of_last:.2f} metri")


        total_distance_ego_to_last = distance_ego_to_center_of_last


        # Se last_obstacle è lo stesso del primo obstacle, questa sarà 0
        # Altrimenti, sarà la somma dei gap e delle lunghezze degli ostacoli intermedi
        length_of_intermediate_chain = 0.0
        if last_obstacle.id != obstacle.id:  # Se c'è più di un ostacolo
            length_of_intermediate_chain = total_distance_ego_to_last - first_distance - last_obstacle_len/2

        length_of_intermediate_chain = max(length_of_intermediate_chain, 0.0)

        val_1 = first_distance
        val_2 = max(length_of_intermediate_chain, 5.0)  # Minimo 5
        val_3 = max(last_obstacle_len, 2.0)  # Minimo 2

        self._log_event(f"\nValori Restituiti:")
        self._log_event(f"  1. Distanza Ego a Primo Ostacolo ({obstacle.id}): {val_1:.2f}m")
        self._log_event(f"  2. Lunghezza Catena Intermedia (tra primo e retro ultimo, min 5): {val_2:.2f}m")
        self._log_event(f"  3. Lunghezza Ultimo Ostacolo ({last_obstacle.id}, min 2): {val_3:.2f}m")

        return val_1, val_2, val_3

    def _get_all_actors_within_distance(self, filters = ["*vehicle*", "*static.prop.trafficwarning*","*static.prop.constructioncone*"], distance = 50):
        """
        Restituisce una lista di carla.actor che rispettono i filtri forniti e che
        si trovano almeno alla distanza fornita come parametro
        """

        agent_location = self._vehicle.get_location()
        candidate_actors_map = {}


        for filter in filters:
            actors_matching_this_pattern = self._world.get_actors().filter(filter)
            for actor in actors_matching_this_pattern:
                if actor.id != self._vehicle.id:  # Escludi il veicolo agente
                    candidate_actors_map[actor.id] = actor

        actors_within_distance = [
            actor for actor in candidate_actors_map.values()  # Iteriamo sui valori (oggetti actor)
            if agent_location.distance(actor.get_location()) <= distance
        ]


        return actors_within_distance

    def _is_follower(self, follower_actor: carla.Actor, anchor_actor: carla.Actor):
        """
        Determina se il follower_actor è geometricamente davanti e in linea con l'anchor_actor.

        Args:
            follower_actor: L'attore che potrebbe essere un follower.
            anchor_actor: L'attore di riferimento (ancora).

        Returns:
            True se il follower è considerato geometricamente davanti e in linea, False altrimenti.
        """
        if not follower_actor or not anchor_actor:
            return False

        anchor_loc = anchor_actor.get_location()
        follower_loc = follower_actor.get_location()

        # usiamo il forward vector del veicolo perché non è detto che il forward vector dell'ancora
        # sia parallelo e concorde alla direzione del veicolo.
        anchor_forward_vector = self._vehicle.get_transform().get_forward_vector()  # Vettore unitario che punta in avanti per l'ancora

        # Vettore dall'ancora al follower
        vector_anchor_to_follower = follower_loc - anchor_loc

        # Proiezione del vector_anchor_to_follower sul forward_vector dell'ancora
        dot_product = vector_anchor_to_follower.x * anchor_forward_vector.x + \
                      vector_anchor_to_follower.y * anchor_forward_vector.y + \
                      vector_anchor_to_follower.z * anchor_forward_vector.z

        # Per essere "davanti", il dot_product deve essere positivo e superare una soglia.
        min_forward_projection_threshold = anchor_actor.bounding_box.extent.x * 0.6
        if dot_product <= min_forward_projection_threshold:
            # Non è significativamente davanti (potrebbe essere dietro, affiancato, o troppo vicino al fronte dell'ancora)
            return False

        # Il follower è geometricamente "davanti". Ora controlliamo l'offset laterale.
        distance_3d_centers = vector_anchor_to_follower.length()

        # Calcolo dell'offset laterale approssimato
        # offset^2 = distance_3d^2 - dot_product^2
        # dato che forward_vector restituisce un vettore unitario
        # dot_product = |vector_anchor_to_follower| * 1 * cos(θ), che corrisponde alla proiezione lungo il forward vector
        squared_term_for_lateral_offset = distance_3d_centers ** 2 - dot_product ** 2 # pitagora per trovare il cateto corrispondente alla distanza laterale
        if squared_term_for_lateral_offset < 1e-6:  # Piccola tolleranza per evitare sqrt di negativi molto piccoli
            return False
        else:
            lateral_offset = np.sqrt(squared_term_for_lateral_offset)

        if lateral_offset > 4:
            # L'offset laterale è troppo grande, probabilemente non si trovo sulla corsia
            return False

        return True


    def is_lane_clear_improved(self, target_lane_wp, check_distance, opposite_direction=False):
        """
        Check if the target lane is clear of obstacles up to check_distance.
        
        Args:
            target_lane_wp: Waypoint of the target lane to check
            check_distance: Distance to check ahead
            opposite_direction: Whether we are checking a lane with opposite traffic
            
        Returns:
            bool: True if lane is clear, False otherwise
        """
        ego_forward_vector = self._vehicle.get_transform().get_forward_vector()
        ego_location = self._vehicle.get_location()
        ego_transform = self._vehicle.get_transform()
        
        # Identificare tutti i veicoli nella corsia target che si stanno avvicinando
        vehicles_approaching = []
        
        for vehicle in self._world.get_actors().filter('vehicle.*'):
            if vehicle.id == self._vehicle.id:
                continue
                
            vehicle_wp = self._map.get_waypoint(vehicle.get_location(), project_to_road=True,
                                            lane_type=carla.LaneType.Driving)
                                            
            # Verifica se il veicolo è nella corsia target

            current_road_id = self._map.get_waypoint(ego_location).road_id
            ego_wp = self._map.get_waypoint(ego_location, project_to_road=True, lane_type=carla.LaneType.Driving)
            for i in range(1, int(check_distance / 2.0)):
                wp_check = ego_wp.next(2.0 * i)[0]
                if wp_check.road_id != current_road_id:
                    self._log_event("LANE_CHECK", f"We are in proximity of a road change, you cannot overtake")
                    return False

            if vehicle_wp and vehicle_wp.lane_id == target_lane_wp.lane_id and vehicle_wp.road_id == target_lane_wp.road_id:
                vehicle_forward_vector = vehicle.get_transform().get_forward_vector()
                vehicle_location = vehicle.get_location()
                
                # Determina se il veicolo è davanti o dietro di noi rispetto alla direzione di marcia
                relative_position = vehicle_location - ego_location
                forward_projection = relative_position.x * ego_forward_vector.x + relative_position.y * ego_forward_vector.y
                
                # Controlla la direzione del veicolo
                dot_product = ego_forward_vector.x * vehicle_forward_vector.x + \
                            ego_forward_vector.y * vehicle_forward_vector.y
                
                # In caso di corsia con direzione opposta, consideriamo solo i veicoli davanti a noi che vengono contro di noi
                if opposite_direction:
                    if forward_projection > 0 and dot_product < 0:
                        vehicles_approaching.append(vehicle)
                # In caso di corsia con stessa direzione, consideriamo solo i veicoli davanti a noi che vanno nella stessa direzione
                else:
                    if forward_projection > 0 and dot_product > 0:
                        vehicles_approaching.append(vehicle)
        
        # Se non ci sono veicoli che si stanno avvicinando nella corsia, la corsia è libera
        if not vehicles_approaching:
            return True
        
        # Trovare il veicolo più vicino tra quelli che si stanno avvicinando
        nearest_vehicle = None
        min_distance = float('inf')
        
        for vehicle in vehicles_approaching:
            dist = vehicle.get_location().distance(ego_location)
            if dist < min_distance:
                min_distance = dist
                nearest_vehicle = vehicle
        
        # Controllo preliminare: se il veicolo più vicino è a meno di 1.5*check_distance, la corsia è subito considerata occupata
        if min_distance < 1.5 * check_distance:
            self._log_event("LANE_CHECK", f"Vehicle approaching too close: {nearest_vehicle.id} at distance {min_distance:.2f}m")
            return False
        
        # Prendiamo la velocità e la posizione del veicolo più vicino che si sta avvicinando
        vehicle_velocity = nearest_vehicle.get_velocity()
        vehicle_speed = math.sqrt(vehicle_velocity.x ** 2 + vehicle_velocity.y ** 2 + vehicle_velocity.z ** 2)
        vehicle_position = nearest_vehicle.get_location()
        
        # Calcolo del tempo necessario al veicolo per arrivare alla posizione target
        # La distanza target è la distanza tra la posizione attuale del veicolo e check_distance
        distance_to_target = max(0, min_distance - check_distance)
        
        # Evitare divisione per zero
        if vehicle_speed < 0.1:  # Se il veicolo è praticamente fermo
            time_for_vehicle = float('inf')  # Tempo infinito, quindi non è un problema
        else:
            time_for_vehicle = distance_to_target / vehicle_speed  # Tempo in secondi
        
        # Otteniamo il tempo necessario per completare la manovra
        manouvre_time = (check_distance*1.5)/(25.0/3.6)#self.get_manouvre_time()

        # Decisione finale: se abbiamo abbastanza tempo per completare la manovra prima che arrivi il veicolo
        if time_for_vehicle * 1.25 > manouvre_time:
            self._log_event("LANE_CHECK", f"Safe to overtake: Vehicle {nearest_vehicle.id} approaching at {min_distance:.2f}m, "
                f"Time: vehicle={time_for_vehicle:.2f}s, manouvre={manouvre_time:.2f}s")
            return True
        else:
            self._log_event("LANE_CHECK", f"Not safe to overtake: Vehicle {nearest_vehicle.id} approaching at {min_distance:.2f}m, "
                f"Time: vehicle={time_for_vehicle:.2f}s, manouvre={manouvre_time:.2f}s")
            return False
