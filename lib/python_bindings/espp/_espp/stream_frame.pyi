"""
Dependency-free CRC-32 frame codec (magic/flags/module/type/len/payload/crc)
"""
from __future__ import annotations
import typing
__all__: list[str] = ['CORRELATION_SIZE', 'CRC_SIZE', 'FLAG_CORRELATION', 'FLAG_REPLY', 'Frame', 'HEADER_SIZE', 'MAGIC', 'MAX_FRAME_SIZE', 'MAX_HEADER_SIZE', 'MAX_PAYLOAD_SIZE', 'StreamParser', 'Transaction', 'VERSION', 'build_frame', 'crc32', 'flags_is_reply', 'flags_version', 'make_flags']
class Transaction:
    """
    Recommended standard `type` values (a protocol may define its own)
    
    Members:
    
      Write
    
      Read
    
      WriteRead
    
      Custom
    """
    Custom: typing.ClassVar[Transaction]
    Read: typing.ClassVar[Transaction]
    Write: typing.ClassVar[Transaction]
    WriteRead: typing.ClassVar[Transaction]
    __members__: typing.ClassVar[dict[str, Transaction]]
    @typing.overload
    def __eq__(self, other: Transaction) -> bool:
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
    def __ne__(self, other: Transaction) -> bool:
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
class Frame:
    """
    A decoded, CRC-verified frame.
    """
    def __init__(self) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def has_correlation(self) -> bool:
        ...
    def is_reply(self) -> bool:
        ...
    def transaction(self) -> Transaction:
        ...
    def version(self) -> int:
        ...
    @property
    def correlation(self) -> int | None:
        """
        Optional[int]: correlation / sequence id (None if absent)
        """
    @correlation.setter
    def correlation(self, arg0: typing.SupportsInt | typing.SupportsIndex | None) -> None:
        ...
    @property
    def flags(self) -> int:
        ...
    @flags.setter
    def flags(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def module(self) -> int:
        ...
    @module.setter
    def module(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    @property
    def payload(self) -> bytes:
        ...
    @payload.setter
    def payload(self, arg1: str | bytes) -> None:
        ...
    @property
    def type(self) -> int:
        ...
    @type.setter
    def type(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
class StreamParser:
    """
    Incremental, resynchronizing frame parser (yields every CRC-verified frame; it does not filter).
    """
    def __init__(self) -> None:
        ...
    def buffered(self) -> int:
        ...
    def dropped_bytes(self) -> int:
        ...
    def feed(self, data: str | bytes) -> list[Frame]:
        """
        Feed received bytes; returns the list of complete frames.
        """
    def reset(self) -> None:
        ...
def build_frame(module: typing.SupportsInt | typing.SupportsIndex, type: typing.SupportsInt | typing.SupportsIndex, payload: str | bytes = '', reply: bool = False, correlation: typing.SupportsInt | typing.SupportsIndex | None = None) -> bytes:
    """
    Encode a frame (optional u16 correlation id). Returns empty bytes if the payload exceeds MAX_PAYLOAD_SIZE.
    """
def crc32(data: str | bytes, crc: typing.SupportsInt | typing.SupportsIndex = 0) -> int:
    """
    Standard zlib CRC-32 (chainable via the `crc` seed).
    """
def flags_is_reply(flags: typing.SupportsInt | typing.SupportsIndex) -> bool:
    ...
def flags_version(flags: typing.SupportsInt | typing.SupportsIndex) -> int:
    ...
def make_flags(reply: bool, version: typing.SupportsInt | typing.SupportsIndex = 1) -> int:
    """
    Compose a flags byte from a reply bit and version.
    """
CORRELATION_SIZE: int = 2
CRC_SIZE: int = 4
FLAG_CORRELATION: int = 2
FLAG_REPLY: int = 1
HEADER_SIZE: int = 9
MAGIC: int = 20308
MAX_FRAME_SIZE: int = 4111
MAX_HEADER_SIZE: int = 11
MAX_PAYLOAD_SIZE: int = 4096
VERSION: int = 1
