from enum import Enum, auto


class MissionPhase(Enum):
    ASCENDING = auto()
    HOLDING_POSITION = auto()
    APPROACHING = auto()
