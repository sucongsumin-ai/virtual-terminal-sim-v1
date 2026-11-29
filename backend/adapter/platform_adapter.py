from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any, Dict

from backend.models import (
    CommandRequest,
    CoopCommandRequest,
    CoopState,
    CoopTaskRequest,
    SimEvent,
    TaskRequest,
    TerminalTelemetry,
)


class PlatformAdapter(ABC):
    """Decoupled interface between external upper management platform and local simulation engine.

    When the real upper platform API schema is finalized, subclass PlatformAdapter
    and implement inbound/outbound field translation without touching engine or frontend.
    """

    @abstractmethod
    def parse_task_request(self, terminal_id: str, payload: Dict[str, Any]) -> TaskRequest:
        raise NotImplementedError

    @abstractmethod
    def parse_command_request(self, terminal_id: str, payload: Dict[str, Any]) -> CommandRequest:
        raise NotImplementedError

    @abstractmethod
    def parse_coop_task_request(self, payload: Dict[str, Any]) -> CoopTaskRequest:
        raise NotImplementedError

    @abstractmethod
    def parse_coop_command_request(self, payload: Dict[str, Any]) -> CoopCommandRequest:
        raise NotImplementedError

    @abstractmethod
    def format_telemetry(self, telemetry: TerminalTelemetry) -> Dict[str, Any]:
        raise NotImplementedError

    @abstractmethod
    def format_coop_state(self, coop_state: CoopState) -> Dict[str, Any]:
        raise NotImplementedError

    @abstractmethod
    def format_event(self, event: SimEvent) -> Dict[str, Any]:
        raise NotImplementedError


class StandardPlatformAdapter(PlatformAdapter):
    """Default V1 adapter implementing Section 4.2 standard JSON contract."""

    def parse_task_request(self, terminal_id: str, payload: Dict[str, Any]) -> TaskRequest:
        return TaskRequest.model_validate(payload)

    def parse_command_request(self, terminal_id: str, payload: Dict[str, Any]) -> CommandRequest:
        return CommandRequest.model_validate(payload)

    def parse_coop_task_request(self, payload: Dict[str, Any]) -> CoopTaskRequest:
        return CoopTaskRequest.model_validate(payload)

    def parse_coop_command_request(self, payload: Dict[str, Any]) -> CoopCommandRequest:
        return CoopCommandRequest.model_validate(payload)

    def format_telemetry(self, telemetry: TerminalTelemetry) -> Dict[str, Any]:
        return telemetry.model_dump()

    def format_coop_state(self, coop_state: CoopState) -> Dict[str, Any]:
        return coop_state.model_dump()

    def format_event(self, event: SimEvent) -> Dict[str, Any]:
        return event.model_dump()
