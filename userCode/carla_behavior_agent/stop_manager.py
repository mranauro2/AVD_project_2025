import carla
import math
from misc import *

class StopManager:
    """
    Gestisce la logica degli stop signs. Mantiene lo stato degli stop 
    e gestisce il comportamento del veicolo in prossimità degli stop.
    """

    def __init__(self, vehicle, world, map_inst, local_planner):
        """Inizializza lo StopManager"""
        self._vehicle = vehicle
        self._world = world
        self._map = map_inst
        self._local_planner = local_planner
        
        # Stop state
        self._last_stop_sign = None
        self._has_stopped = False
        self._stop_timer = 0.0
        self._stops_map = {}
        self._base_tlight_threshold = 5.0
        self._ignore_stop_signs = False
        self._max_distance = 4.0

    def check_stop_sign(self, max_distance=4.0, debug=False):
        """
        Verifica se c'è uno stop sign che influenza il veicolo.
        Returns:
            tuple: (affected, stop_sign, distance)
        """
        actor_list = self._world.get_actors()
        stop_list = actor_list.filter("traffic.stop")
        affected, stop_sign = self._affected_by_stop_sign(stop_list, max_distance=max_distance)

        if affected:
            distance = self._vehicle.get_location().distance(stop_sign.get_location())
            if debug:
                print(f"[STOP_SIGN] Affected by stop sign: {stop_sign.type_id} at distance {distance:.2f}m")
        else:
            distance = -1

        return affected, distance

    def _affected_by_stop_sign(self, stop_list=None, max_distance=6.0):
        """
        Verifica se uno stop sign influenza il veicolo.
        """
        if self._ignore_stop_signs:
            return (False, None)

        if not stop_list:
            stop_list = self._world.get_actors().filter("traffic.stop")

        if not max_distance:
            max_distance = self._base_tlight_threshold

        if self._last_stop_sign:
            if not self._has_stopped:
                return (True, self._last_stop_sign)

        ego_vehicle_location = self._vehicle.get_location()
        ego_vehicle_waypoint = self._map.get_waypoint(ego_vehicle_location)

        for stop_sign in stop_list:
            if stop_sign.id in self._stops_map:
                trigger_wp = self._stops_map[stop_sign.id]
            else:
                trigger_location = get_trigger_location(stop_sign)
                trigger_wp = self._map.get_waypoint(trigger_location)
                self._stops_map[stop_sign.id] = trigger_wp

            if trigger_wp.transform.location.distance(ego_vehicle_location) > max_distance:
                continue

            if trigger_wp.road_id != ego_vehicle_waypoint.road_id:
                continue

            ve_dir = ego_vehicle_waypoint.transform.get_forward_vector()
            wp_dir = trigger_wp.transform.get_forward_vector()
            dot_ve_wp = ve_dir.x * wp_dir.x + ve_dir.y * wp_dir.y + ve_dir.z * wp_dir.z

            if dot_ve_wp < 0:
                continue

            if is_within_distance(trigger_wp.transform, self._vehicle.get_transform(), max_distance, [0, 90]):
                if self._last_stop_sign is None:
                    print("Salvando il primo stop")
                    self._last_stop_sign = stop_sign
                    self._has_stopped = False
                    return (True, stop_sign)
                
                elif stop_sign.id != self._last_stop_sign.id:
                    print("Aggiornando lo stop salvato")
                    self._last_stop_sign = stop_sign
                    self._has_stopped = False
                    return (True, stop_sign)

        return (False, None)

    def handle_stop(self, stop_affected, stop_distance, ego_vehicle_wp):
        """Gestisce il comportamento del veicolo in prossimità dello stop"""
        if not stop_affected:
            return None

        # Se abbiamo già completato lo stop
        if self._has_stopped:
            return None

        # Se siamo fermi, gestiamo il timer
        if get_speed(self._vehicle) < 1.0:
            if self._handle_stop_timer():
                return self._wait_at_stop()
            return None

        # Calcolo velocità in base alla distanza
        target_speed = self._calculate_stop_speed(stop_distance)
        
        # Applica il controllo
        self._local_planner.set_speed(target_speed)
        control = self._local_planner.run_step(debug=False)
        
        if stop_distance < 8.0:
            control.throttle = 0.0
            control.brake = 1.0
        
        return control

    def _handle_stop_timer(self):
        """Gestisce il timer dello stop"""
        if get_speed(self._vehicle) < 1.0:
            if self._stop_timer < 2.0:  # 2 secondi di stop
                self._stop_timer += 0.1  # Incrementa timer
                return True
            else:
                self._has_stopped = True
                self._stop_timer = 0.0
                return False
        return True

    def _calculate_stop_speed(self, distance):
        """Calcola velocità appropriata in base alla distanza dallo stop"""
        if distance < 8.0:
            return 0.0
        elif distance < 15.0:
            return max(15 * (distance - 8.0) / 7.0, 5.0)
        else:
            return self._local_planner._target_speed

    def _wait_at_stop(self):
            """Esegue uno stop di emergenza"""
            control = carla.VehicleControl()
            control.steer = 0.0
            control.throttle = 0.0
            control.brake = 1.0
            control.hand_brake = False
            return control
