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


def split_pico_tcp(value: str | None) -> tuple[str, int] | None:
    """Split PICO_TCP ('host:port'). Empty means serial mode (None)."""
    text = (value or '').strip()
    if not text:
        return None
    host, sep, port_text = text.rpartition(':')
    if not sep or not host:
        raise ValueError(f'PICO_TCP must be host:port, got {text!r}')
    if not (port_text.isascii() and port_text.isdigit()):
        raise ValueError(f'PICO_TCP port must be an integer, got {text!r}')
    port = int(port_text)
    if not 1 <= port <= 65535:
        raise ValueError(f'PICO_TCP port must be 1-65535, got {text!r}')
    return host, port


def driver_parameter_overrides(use_sim_time: str, pico_tcp: str | None) -> dict:
    """Parameters that base_driver.launch.py passes after the params file."""
    flag = use_sim_time.strip().lower()
    if flag not in ('true', 'false'):
        raise ValueError(f'use_sim_time must be true or false, got {use_sim_time!r}')
    overrides = {'use_sim_time': flag == 'true'}
    endpoint = split_pico_tcp(pico_tcp)
    if endpoint is not None:
        overrides['tcp_host'], overrides['tcp_port'] = endpoint
    return overrides
