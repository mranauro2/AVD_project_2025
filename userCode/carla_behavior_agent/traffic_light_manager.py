import carla
import math
from misc import get_speed, is_within_distance

class TrafficLightManager:
    """
    Gestisce la logica dei semafori. Mantiene lo stato e gestisce il comportamento 
    del veicolo in prossimità dei semafori.
    """

    def __init__(self, vehicle, world, map_inst, local_planner):
        """
        Inizializza il TrafficLightManager
        
        Args:
            vehicle: Il veicolo da controllare
            world: Il mondo CARLA
            map_inst: L'istanza della mappa
            local_planner: Il local planner del veicolo
        """
        self._vehicle = vehicle
        self._world = world
        self._map = map_inst
        self._local_planner = local_planner
        
        # Parametri per la gestione dei semafori
        self._light_state = None
        self._last_traffic_light = None
        self._base_tlight_threshold = 5.0
        self._max_brake = 0.5
        self._ignore_traffic_lights = False

    def _log_event(self, event, message, debug=False):
        """Log an event with timestamp to the log file"""
        if debug:
            print(f"[{event}] {message}")

    def check_traffic_light(self, debug=False):
        """
        Verifica lo stato del semaforo corrente
        
        Returns:
            tuple: (control, traffic_light) oppure (None, None) se non influenzato da semafori
        """
        if self._vehicle.is_at_traffic_light(): # True se il veicolo è a un semaforo
            self._log_event("TRAFFIC_LIGHT", "Vehicle is at traffic light.", debug)
            traffic_light = self._vehicle.get_traffic_light() # Ottiene il semaforo corrente
            
            if traffic_light is not None:
                if traffic_light.get_state() == carla.TrafficLightState.Red: # Se è rosso
                    self._log_event("TRAFFIC_LIGHT", "Traffic light is red.", debug)
                    control = self._apply_traffic_light_stop() # Si ferma
                    return control, traffic_light
                    
        return None, None

    def _apply_traffic_light_stop(self):
        """
        Applica il comportamento di stop al semaforo rosso
        
        Returns:
            carla.VehicleControl: Il controllo da applicare al veicolo
        """
        self._local_planner.set_speed(0.0)
        control = self._local_planner.run_step(debug=False)
        control.throttle = 0.0
        control.brake = 1.0
        return control