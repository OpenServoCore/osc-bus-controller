//! The bus command vocabulary. It names the commands a bus controller runs
//! on the servo bus and the outcomes that end them (adapter-protocol sec 6
//! to 8).
//!
//! A host hands the bus controller a [`Command`] and reads the [`Outcome`]
//! that ends it. Through a USB adapter, a client sends the command as its
//! request and reads the outcome from the exchange result that answers it
//! (`osc_adapter_protocol::result::Exchange`).

use osc_protocol::wire::{Id, Inst};

/// One bus command. Exactly one DONE or ERROR answers it.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Command<'a> {
    /// One OSC protocol instruction, any opcode, management included
    /// (OSC_EXCHANGE, adapter-protocol sec 7.1). The bus controller
    /// derives the instruction's shape from `id`, `inst` and `payload`
    /// before anything touches the wire, and collects the replies the shape
    /// owes.
    /// A MGMT CAL paces its break train after the announce, and a broadcast
    /// ENUM collects until the bus goes quiet.
    Exchange {
        /// The addressed servo, or a broadcast id.
        id: Id,
        /// The instruction byte.
        inst: Inst,
        /// The raw instruction payload.
        payload: &'a [u8],
    },
    /// An exchange whose committed effect arms a servo telemetry burst
    /// (OSC_STREAM, adapter-protocol sec 7.2). After the arm's own
    /// reply, if any, the bus controller keeps collecting status frames
    /// until one is marked last ([`osc_protocol::tel::stream_last`]).
    ExchangeStream {
        /// The addressed servo, or a broadcast id.
        id: Id,
        /// The instruction byte.
        inst: Inst,
        /// The raw instruction payload.
        payload: &'a [u8],
        /// The whole burst's allowance, one window that nothing re-arms per
        /// frame. Expiry before the last frame is [`Outcome::Timeout`].
        window_us: u32,
    },
    /// The rescue pulse, a low of at least 1 ms (protocol sec 8.1), then
    /// the bus at the rescue rate of 500000 in the same command
    /// (OSC_RESCUE, adapter-protocol sec 7.4). Every servo that saw the
    /// pulse is at that rate.
    Rescue,
    /// The bus controller's own rate in osc mode (SET_BUS,
    /// adapter-protocol sec 6). The engine applies any rate from
    /// [`MIN_BPS`](crate::engine::MIN_BPS) up that the
    /// [`UsartBaud`](crate::traits::UsartBaud) provider can make; keeping to
    /// the rates a bus mode defines is the caller's part. The servos' own
    /// rate is the host's to change first.
    BusBaud {
        /// The rate in bits per second.
        bps: u32,
    },
    /// The response deadline the bus controller sizes its reply windows
    /// from (OSC_DEADLINE, adapter-protocol sec 7.5), and the flash stall a
    /// SAVE or FACTORY reply waits for on top of it (protocol sec 8.4). Both
    /// are what the servos on the bus state.
    SetResponseDeadline {
        /// The deadline in microseconds. It matches the servos'
        /// RESPONSE_DEADLINE register.
        us: u16,
        /// The longest SAVE or FACTORY stall in microseconds,
        /// [`DEFAULT_FLASH_STALL_US`](crate::engine::DEFAULT_FLASH_STALL_US)
        /// for the OSC servo.
        flash_stall_us: u32,
    },
    /// One tinyboot frame, sent with no break (TB_EXCHANGE,
    /// adapter-protocol sec 8.1). The bus controller adds the sync word,
    /// the request status, the length and the CRC, and never reads `cmd`.
    TbExchange {
        /// The tinyboot command byte.
        cmd: u8,
        /// The address. Only the low 24 bits are sent.
        addr: u32,
        /// The tinyboot flags byte.
        flags: u8,
        /// The frame's data, at most INFO `max_tb_payload` bytes.
        data: &'a [u8],
        /// The replies the command draws, and the window they come in.
        expect: TbExpect,
    },
}

/// The replies a [`Command::TbExchange`] draws (adapter-protocol sec 8.1).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum TbExpect {
    /// [`Outcome::Sent`] once the frame has left the wire.
    None,
    /// [`Outcome::Complete`] at the first clean reply, else
    /// [`Outcome::Timeout`] at the window end.
    One {
        /// The whole reply allowance, one fixed window that nothing
        /// re-arms.
        window_us: u32,
    },
    /// Every clean reply until the window ends, then [`Outcome::Complete`].
    Collect {
        /// The whole reply allowance, one fixed window that nothing
        /// re-arms.
        window_us: u32,
    },
}

impl TbExpect {
    /// The reply window, 0 for [`TbExpect::None`].
    pub const fn window_us(self) -> u32 {
        match self {
            TbExpect::None => 0,
            TbExpect::One { window_us } | TbExpect::Collect { window_us } => window_us,
        }
    }
}

/// How an exchange ended (adapter-protocol sec 7.3).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Outcome {
    /// No reply was owed. The exchange completed when the wire was done
    /// (NOREPLY, a silent broadcast, a group write, a CAL train, a rescue
    /// pulse).
    Sent,
    /// Every owed reply arrived, a collect window ended, or a stream's last
    /// frame arrived.
    Complete,
    /// A reply never came within its window.
    Timeout {
        /// The position of the reply that never came.
        slot: u8,
    },
}
