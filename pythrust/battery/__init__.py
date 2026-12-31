"""Battery models for propulsion and mission analysis."""

from .chemistry import CHEMISTRIES, BatteryPack, CellChemistry, cell_chemistry
from .fixed import FixedVoltageBattery
from .network import BatteryNetwork, NetworkIntegrationResult, NetworkPoint, NetworkState
from .rate_map import RateMapBattery
from .state import BatteryIntegrationResult, BatteryPoint, BatteryState

Battery = FixedVoltageBattery | RateMapBattery
"""Any battery model accepted by the propulsion solver."""

__all__ = [
    "CHEMISTRIES",
    "Battery",
    "BatteryNetwork",
    "BatteryIntegrationResult",
    "BatteryPack",
    "BatteryPoint",
    "BatteryState",
    "CellChemistry",
    "FixedVoltageBattery",
    "NetworkIntegrationResult",
    "NetworkPoint",
    "NetworkState",
    "RateMapBattery",
    "cell_chemistry",
]
