from abc import ABC, abstractmethod

class LongitudinalController(ABC):
    @abstractmethod
    def compute(self, current_speed: float, target_speed: float, dt: float) -> float:
        pass

    @abstractmethod
    def reset(self):
        pass

class LateralController(ABC):
    @abstractmethod
    def compute(self, curr_x: float, curr_y: float, curr_yaw: float, curr_speed: float, local_path: list) -> tuple:
        pass

    @abstractmethod
    def reset(self):
        pass

class VehicleBridge(ABC):
    @abstractmethod
    def map_signals(self, u: float, target_speed: float, current_speed: float):
        """Converts control signal 'u' to (gear, brake, throttle)."""
        pass

    @abstractmethod
    def reset(self):
        pass