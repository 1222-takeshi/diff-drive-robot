import os
from collections.abc import Mapping


def tcp_parameters_from_environment(
    environment: Mapping[str, str] | None = None,
) -> tuple[str, int]:
    values = os.environ if environment is None else environment
    return (
        values.get('PICO_TCP_HOST', ''),
        int(values.get('PICO_TCP_PORT', '0')),
    )
