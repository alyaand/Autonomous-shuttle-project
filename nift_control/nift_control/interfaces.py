from abc import ABC, abstractmethod

class LongitudinalController(ABC):
    @abstractmethod
    def compute(self, current_speed: float, target_speed: float, dt: float) -> float:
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