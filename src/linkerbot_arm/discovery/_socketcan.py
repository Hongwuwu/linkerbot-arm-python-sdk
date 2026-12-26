"""Use the current SocketCAN namespace and exchange bounded identity requests."""

from __future__ import annotations

import time

import can
from linkerbot_transport import _native
from linkerbot_transport._python_can import ChannelClaim, open_bus
from linkerbot_transport.errors import TimeoutError as TransportTimeout

from linkerbot_arm._transport import protocol

from .contracts import ArmSide, DiscoveryFailure


def _links():
    return _native.socketcan_links()


def enumerate_channels(
    requested: tuple[str, ...] | None,
) -> tuple[tuple[str, ...], tuple[DiscoveryFailure, ...]]:
    links = _links()
    selected = tuple(sorted(links)) if requested is None else requested
    active = []
    failures = []
    for name in selected:
        if name not in links:
            failures.append(
                DiscoveryFailure(name, "interface_unavailable", "interface not found")
            )
            continue
        is_can, up = links[name]
        if not is_can:
            if requested is not None:
                failures.append(
                    DiscoveryFailure(name, "not_can", "not a SocketCAN interface")
                )
            continue
        if not up:
            failures.append(
                DiscoveryFailure(
                    name, "interface_down", "enable this interface before discovery"
                )
            )
            continue
        active.append(name)
    return tuple(active), tuple(failures)


class ScanTimeout(TimeoutError):
    """The scan exhausted its total deadline."""


class SocketCANProbe:
    """Temporary SocketCAN connection with no control or interface writes."""

    def __init__(self, channel: str) -> None:
        self._claim = ChannelClaim("socketcan", channel, ("discovery",))
        try:
            self._bus = open_bus(
                channel=channel,
                interface="socketcan",
                receive_own_messages=False,
                bitrate=1_000_000,
            )
        except BaseException:
            if self._claim is not None:
                self._claim.release()
            raise

    def close(self) -> None:
        try:
            self._bus.shutdown()
        except BaseException:
            # Keep the physical owner and reservation together until a retry
            # succeeds, even if the caller discards the discovery report.
            self._claim.defer_cleanup(self._bus.shutdown)
            raise
        self._claim.release()

    def identify(self, side: ArmSide, timeout_s: float, deadline: float):
        raw = getattr(self._bus, "_raw", None)
        try:
            if raw is not None:
                return protocol.native.identify_raw(
                    side, raw, timeout_s, deadline - time.monotonic()
                )
            return protocol.native.identify_source(
                side, timeout_s, deadline, self._send, self._receive, time.monotonic
            )
        except TransportTimeout as error:
            raise ScanTimeout(str(error)) from error

    def _send(self, tx_id, extended, request, timeout):
        self._bus.send(
            can.Message(arbitration_id=tx_id, data=request, is_extended_id=extended),
            timeout=timeout,
        )

    def _receive(self, timeout):
        reply = self._bus.recv(timeout=timeout)
        if reply is None:
            return None
        if (
            not reply.is_rx
            or reply.bitrate_switch
            or reply.is_error_frame
            or reply.is_remote_frame
            or reply.is_fd
            or reply.dlc != len(reply.data)
            or reply.dlc > 8
        ):
            return 0, False, b""  # Filtered, distinct from a receive timeout.
        return reply.arbitration_id, reply.is_extended_id, bytes(reply.data)
