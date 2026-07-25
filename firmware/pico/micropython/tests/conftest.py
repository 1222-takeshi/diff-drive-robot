import sys
from unittest.mock import MagicMock

machine_mock = MagicMock()
sys.modules["machine"] = machine_mock
