"""Python binding for the FleetSim environment API over the C library; see docs/api.md."""
from fleetsim._library import Error
from fleetsim.config import Config
from fleetsim.maps import Annotation, Map, Primitive
from fleetsim.observation import Door, Event, Observation, Obstacle, Pedestrians, Robot, Scan, Sensed
from fleetsim.recording import Recorder
from fleetsim.world import World

__version__ = "0.1.0"
__all__ = ["Annotation", "Config", "Door", "Error", "Event", "Map", "Observation", "Obstacle", "Pedestrians",
           "Primitive", "Recorder", "Robot", "Scan", "Sensed", "World"]
