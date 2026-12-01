"""
Wheelchair Digital Interface (Open-Mobility-Hub Wheelchair HID) protocol core.
"""
from __future__ import annotations
import builtins
import typing
__all__: list[str] = ['ControlBit', 'ControlReport', 'FeedbackBit', 'FeedbackReport', 'HostUuid', 'ManufacturerId', 'ReportId', 'kAppKeepaliveIntervalMs', 'kControlSize', 'kFeedbackSize', 'kHostKeepaliveWindowMs', 'kHostMissedWindowsToDisconnect', 'kKeepaliveResponseSize', 'kKeepaliveSize', 'kRequestFeedbackSize', 'kTriggerValue']
class ReportId:
    """
    HID report ids (device-POV direction).
    
    Members:
    
      Control
    
      Feedback
    
      RequestFeedback
    
      Keepalive
    
      KeepaliveResponse
    """
    Control: typing.ClassVar[ReportId]
    Feedback: typing.ClassVar[ReportId]
    Keepalive: typing.ClassVar[ReportId]
    KeepaliveResponse: typing.ClassVar[ReportId]
    RequestFeedback: typing.ClassVar[ReportId]
    __members__: typing.ClassVar[dict[str, ReportId]]
    @typing.overload
    def __eq__(self, other: ReportId) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    def __getstate__(self) -> int:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __ne__(self, other: ReportId) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class ControlBit:
    """
    Bits of the Control report's Standard1 bitfield.
    
    Members:
    
      Modifier
    
      Stop
    
      DriveEnable
    
      CycleProfile
    
      Hazards
    
      CycleMode
    
      SpeedDown
    
      SpeedUp
    
      LeftBlinker
    
      RightBlinker
    
      Menu
    
      ProfileUp
    
      DriveDisable
    
      Headlights
    
      Horn
    
      ProfileDown
    
      Memory1
    
      Memory2
    
      Memory3
    
      Memory4
    
      Memory5
    
      Memory6
    
      MemoryHome
    
      Tilt
    
      Recline
    
      Legs
    
      Elevate
    
      Footplates
    
      Stand
    """
    CycleMode: typing.ClassVar[ControlBit]
    CycleProfile: typing.ClassVar[ControlBit]
    DriveDisable: typing.ClassVar[ControlBit]
    DriveEnable: typing.ClassVar[ControlBit]
    Elevate: typing.ClassVar[ControlBit]
    Footplates: typing.ClassVar[ControlBit]
    Hazards: typing.ClassVar[ControlBit]
    Headlights: typing.ClassVar[ControlBit]
    Horn: typing.ClassVar[ControlBit]
    LeftBlinker: typing.ClassVar[ControlBit]
    Legs: typing.ClassVar[ControlBit]
    Memory1: typing.ClassVar[ControlBit]
    Memory2: typing.ClassVar[ControlBit]
    Memory3: typing.ClassVar[ControlBit]
    Memory4: typing.ClassVar[ControlBit]
    Memory5: typing.ClassVar[ControlBit]
    Memory6: typing.ClassVar[ControlBit]
    MemoryHome: typing.ClassVar[ControlBit]
    Menu: typing.ClassVar[ControlBit]
    Modifier: typing.ClassVar[ControlBit]
    ProfileDown: typing.ClassVar[ControlBit]
    ProfileUp: typing.ClassVar[ControlBit]
    Recline: typing.ClassVar[ControlBit]
    RightBlinker: typing.ClassVar[ControlBit]
    SpeedDown: typing.ClassVar[ControlBit]
    SpeedUp: typing.ClassVar[ControlBit]
    Stand: typing.ClassVar[ControlBit]
    Stop: typing.ClassVar[ControlBit]
    Tilt: typing.ClassVar[ControlBit]
    __members__: typing.ClassVar[dict[str, ControlBit]]
    @typing.overload
    def __eq__(self, other: ControlBit) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    def __getstate__(self) -> int:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __ne__(self, other: ControlBit) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class FeedbackBit:
    """
    Bits of the Feedback report's Standard bitfield.
    
    Members:
    
      DriveDisabled
    
      DriveEnabled
    
      ModeDrive
    
      ModeSeating
    
      LeftBlinkerOff
    
      LeftBlinkerOn
    
      RightBlinkerOff
    
      RightBlinkerOn
    
      HeadlightsOff
    
      HeadlightsOn
    
      HazardsOff
    
      HazardsOn
    
      NoMovementRestriction
    
      LimitedSpeed
    
      NoMovement
    """
    DriveDisabled: typing.ClassVar[FeedbackBit]
    DriveEnabled: typing.ClassVar[FeedbackBit]
    HazardsOff: typing.ClassVar[FeedbackBit]
    HazardsOn: typing.ClassVar[FeedbackBit]
    HeadlightsOff: typing.ClassVar[FeedbackBit]
    HeadlightsOn: typing.ClassVar[FeedbackBit]
    LeftBlinkerOff: typing.ClassVar[FeedbackBit]
    LeftBlinkerOn: typing.ClassVar[FeedbackBit]
    LimitedSpeed: typing.ClassVar[FeedbackBit]
    ModeDrive: typing.ClassVar[FeedbackBit]
    ModeSeating: typing.ClassVar[FeedbackBit]
    NoMovement: typing.ClassVar[FeedbackBit]
    NoMovementRestriction: typing.ClassVar[FeedbackBit]
    RightBlinkerOff: typing.ClassVar[FeedbackBit]
    RightBlinkerOn: typing.ClassVar[FeedbackBit]
    __members__: typing.ClassVar[dict[str, FeedbackBit]]
    @typing.overload
    def __eq__(self, other: FeedbackBit) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    def __getstate__(self) -> int:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __ne__(self, other: FeedbackBit) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class ManufacturerId:
    """
    Registered WDI manufacturer ids.
    
    Members:
    
      Unknown
    
      LuciMobility
    
      LifeDrive
    """
    LifeDrive: typing.ClassVar[ManufacturerId]
    LuciMobility: typing.ClassVar[ManufacturerId]
    Unknown: typing.ClassVar[ManufacturerId]
    __members__: typing.ClassVar[dict[str, ManufacturerId]]
    @typing.overload
    def __eq__(self, other: ManufacturerId) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    def __getstate__(self) -> int:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __ne__(self, other: ManufacturerId) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class ControlReport:
    """
    Control report (0x01): joystick + control flags.
    """
    @staticmethod
    def parse(data: builtins.bytes) -> ControlReport | None:
        ...
    def __init__(self) -> None:
        ...
    def has(self, bit: ControlBit) -> bool:
        ...
    def is_release(self) -> bool:
        ...
    def serialize(self) -> builtins.bytes:
        ...
    def set(self, bit: ControlBit, on: bool = True) -> None:
        ...
    @property
    def standard1(self) -> int:
        ...
    @standard1.setter
    def standard1(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def standard2(self) -> int:
        ...
    @standard2.setter
    def standard2(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def vendor1(self) -> int:
        ...
    @vendor1.setter
    def vendor1(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def vendor2(self) -> int:
        ...
    @vendor2.setter
    def vendor2(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def x(self) -> int:
        ...
    @x.setter
    def x(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def y(self) -> int:
        ...
    @y.setter
    def y(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
class FeedbackReport:
    """
    Feedback report (0x02): status + speed/velocity/odometer.
    """
    @staticmethod
    def parse(data: builtins.bytes) -> FeedbackReport | None:
        ...
    def __init__(self) -> None:
        ...
    def has(self, bit: FeedbackBit) -> bool:
        ...
    def serialize(self) -> builtins.bytes:
        ...
    def set(self, bit: FeedbackBit, on: bool = True) -> None:
        ...
    def velocity_mph(self) -> float:
        ...
    @property
    def odometer(self) -> int:
        ...
    @odometer.setter
    def odometer(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def profile(self) -> int:
        ...
    @profile.setter
    def profile(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def speed(self) -> int:
        ...
    @speed.setter
    def speed(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def standard(self) -> int:
        ...
    @standard.setter
    def standard(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def velocity_tenths(self) -> int:
        ...
    @velocity_tenths.setter
    def velocity_tenths(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def velocity_whole(self) -> int:
        ...
    @velocity_whole.setter
    def velocity_whole(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def vendor1(self) -> int:
        ...
    @vendor1.setter
    def vendor1(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def vendor2(self) -> int:
        ...
    @vendor2.setter
    def vendor2(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
class HostUuid:
    """
    The host's 128-bit identity (Keepalive Response 0x05).
    """
    @staticmethod
    def parse(data: builtins.bytes) -> HostUuid | None:
        ...
    def __init__(self) -> None:
        ...
    def bytes(self) -> builtins.bytes:
        ...
    def manufacturer_id(self) -> int:
        ...
    def serialize(self) -> builtins.bytes:
        ...
kAppKeepaliveIntervalMs: int = 233
kControlSize: int = 18
kFeedbackSize: int = 19
kHostKeepaliveWindowMs: int = 257
kHostMissedWindowsToDisconnect: int = 3
kKeepaliveResponseSize: int = 16
kKeepaliveSize: int = 1
kRequestFeedbackSize: int = 1
kTriggerValue: int = 1
