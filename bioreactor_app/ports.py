import json, os
from dataclasses import dataclass
from typing import List
try:
    from serial.tools import list_ports
except Exception:
    list_ports = None

CONFIG_PATH = os.path.join(os.path.dirname(__file__), "config.json")

@dataclass
class PortInfo:
    device: str
    description: str

def list_serial_ports() -> List[PortInfo]:
    if list_ports is None:
        return []
    return [PortInfo(device=p.device, description=p.description) for p in list_ports.comports()]

def load_config() -> dict:
    if os.path.exists(CONFIG_PATH):
        try:
            with open(CONFIG_PATH, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return {}
    return {}

def save_config(cfg: dict) -> None:
    try:
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
    except Exception:
        pass
