from __future__ import annotations

from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, StrictBool, StrictInt


Number3 = Annotated[list[FiniteFloat | None], Field(min_length=3, max_length=3)]
Number4 = Annotated[list[FiniteFloat | None], Field(min_length=4, max_length=4)]
NullableInteger4 = Annotated[list[StrictInt | None], Field(min_length=4, max_length=4)]
NullableBoolean4 = Annotated[list[StrictBool | None], Field(min_length=4, max_length=4)]


class StrictModel(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class SystemTelemetry(StrictModel):
    state: Annotated[StrictInt, Field(ge=0, le=4)] | None
    mode: Annotated[StrictInt, Field(ge=0, le=2)] | None
    fault: Annotated[StrictInt, Field(ge=0, le=0xFFFF)] | None


class ImuTelemetry(StrictModel):
    accel_mps2: Number3
    gyro_rads: Number3
    rpy_deg: Number3 | None


class MotorTelemetry(StrictModel):
    duty: Number4
    count: NullableInteger4
    speed_cps: Number4
    target: NullableInteger4
    error: NullableInteger4
    enabled: NullableBoolean4
    limit_active: NullableBoolean4


class TimingTelemetry(StrictModel):
    control_period_us: Annotated[StrictInt, Field(ge=1, le=0xFFFF)] | None
    stm32_tx_drop_count: Annotated[StrictInt, Field(ge=0, le=0xFFFF)] | None


class LinkTelemetry(StrictModel):
    stm32_uart_ok: StrictBool
    stm32_packet_age_ms: Annotated[FiniteFloat, Field(ge=0, le=60_000)] | None
    stm32_packet_loss: Annotated[StrictInt, Field(ge=0)] | None
    wifi_rssi_dbm: Annotated[StrictInt, Field(ge=-150, le=10)] | None


class Telemetry(StrictModel):
    type: Literal["stroller_telemetry"]
    schema_version: Literal[1]
    device_id: Annotated[str, Field(pattern=r"^[A-Za-z0-9_-]{1,64}$")]
    seq: Annotated[StrictInt, Field(ge=0, le=0xFFFFFFFF)]
    arduino_time_us: Annotated[StrictInt, Field(ge=0, le=0xFFFFFFFF)]
    stm32_time_us: Annotated[StrictInt, Field(ge=0, le=0xFFFFFFFF)] | None
    system: SystemTelemetry
    chassis: ImuTelemetry
    seat: ImuTelemetry
    motors: MotorTelemetry
    timing: TimingTelemetry
    links: LinkTelemetry


class RecordingStart(BaseModel):
    device_id: str = "stroller-01"
    notes: str = Field(default="", max_length=500)
    configuration: dict[str, object] = Field(default_factory=dict)


class RecordingStop(BaseModel):
    notes: str | None = Field(default=None, max_length=500)


class ActiveSuspensionRequest(StrictModel):
    device_id: Annotated[str, Field(pattern=r"^[A-Za-z0-9_-]{1,64}$")] = "stroller-01"
    enabled: StrictBool


class LiveEnvelope(BaseModel):
    event: Literal["telemetry"] = "telemetry"
    server_time_ms: int
    data: Telemetry
    metrics: dict[str, int | float | str | None]
