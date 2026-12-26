"""Identify A7, A7 Lite, P7 and H75 arms on existing SocketCAN links."""

from __future__ import annotations

import time

import can
from linkerbot_transport.errors import LinkerbotError

from linkerbot_arm.exceptions import ValidationError

from ._socketcan import ScanTimeout, SocketCANProbe, enumerate_channels
from .contracts import (
    ArmSide,
    DiscoveryCandidate,
    DiscoveryConfig,
    DiscoveryFailure,
    DiscoveryReport,
)


def _identify(
    probe: SocketCANProbe,
    channel: str,
    side: ArmSide,
    *,
    timeout_s: float,
    deadline: float,
) -> DiscoveryCandidate | None:
    hit = probe.identify(side, timeout_s, deadline)
    if hit is None:
        return None
    model, ids, problem = hit
    return DiscoveryCandidate(
        channel, side, model, tuple(ids), (problem,) if problem else ()
    )


def discover_arms(config: DiscoveryConfig | None = None) -> DiscoveryReport:
    """Scan active links with read requests only. Close all probes before return."""
    if config is not None and not isinstance(config, DiscoveryConfig):
        raise ValidationError("config must be a DiscoveryConfig")
    config = config or DiscoveryConfig()
    start = time.monotonic()
    deadline = start + config.total_timeout_s
    try:
        channels, enumeration_failures = enumerate_channels(config.channels)
    except OSError as error:
        return DiscoveryReport(
            (),
            (),
            (DiscoveryFailure(None, "enumeration_failed", str(error)),),
            time.monotonic() - start,
            False,
        )

    failures = list(enumeration_failures)
    complete = not any(item.code == "interface_unavailable" for item in failures)
    candidates = []
    for channel in channels:
        if time.monotonic() >= deadline:
            failures.append(
                DiscoveryFailure(channel, "scan_timeout", "channel was not scanned")
            )
            complete = False
            break
        probe = None
        hits = []
        closed = True
        try:
            probe = SocketCANProbe(channel)
            for side in ("left", "right"):
                candidate = _identify(
                    probe,
                    channel,
                    side,
                    timeout_s=config.response_timeout_s,
                    deadline=deadline,
                )
                if candidate is not None:
                    hits.append(candidate)
        except ScanTimeout as error:
            failures.append(DiscoveryFailure(channel, "scan_timeout", str(error)))
            complete = False
        except (OSError, can.CanError, LinkerbotError) as error:
            failures.append(DiscoveryFailure(channel, "probe_failed", str(error)))
            complete = False
        finally:
            if probe is not None:
                try:
                    probe.close()
                except (OSError, can.CanError, LinkerbotError) as error:
                    failures.append(
                        DiscoveryFailure(channel, "cleanup_failed", str(error))
                    )
                    complete = closed = False
        if closed:
            candidates.extend(hits)
        if time.monotonic() >= deadline and not complete:
            break
    return DiscoveryReport(
        channels, tuple(candidates), tuple(failures), time.monotonic() - start, complete
    )
