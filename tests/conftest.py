import pytest
from pathlib import Path
from backend.aeirs_engine.engine import AEIRSEngine

ROOT = Path(__file__).resolve().parents[1]

@pytest.fixture(scope="session")
def engine():
    return AEIRSEngine(ROOT / 'data')
