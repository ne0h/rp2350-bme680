use embassy_rp::flash::{Blocking, Flash, ERASE_SIZE};
use embassy_rp::peripherals::FLASH;

pub const FLASH_SIZE: usize = 2 * 1024 * 1024;

// Last 4 KB sector of the 2 MB flash region.
const STATE_OFFSET: u32 = (FLASH_SIZE - ERASE_SIZE) as u32;

// Layout: [magic: u32][len: u32][data: up to 155 bytes]
const MAGIC: u32 = 0x42534543; // "BSEC"
const HEADER_SIZE: u32 = 8;
const MAX_STATE: usize = 155;

pub struct BsecStateFlash {
    flash: Flash<'static, FLASH, Blocking, FLASH_SIZE>,
}

impl BsecStateFlash {
    pub fn new(flash: Flash<'static, FLASH, Blocking, FLASH_SIZE>) -> Self {
        Self { flash }
    }

    /// Read previously saved state. Returns the filled slice on success.
    pub fn load<'a>(&mut self, buf: &'a mut [u8; MAX_STATE]) -> Option<&'a [u8]> {
        let mut header = [0u8; HEADER_SIZE as usize];
        self.flash.blocking_read(STATE_OFFSET, &mut header).ok()?;

        let magic = u32::from_le_bytes(header[0..4].try_into().unwrap());
        let len = u32::from_le_bytes(header[4..8].try_into().unwrap()) as usize;

        if magic != MAGIC || len == 0 || len > MAX_STATE {
            return None;
        }

        self.flash
            .blocking_read(STATE_OFFSET + HEADER_SIZE, &mut buf[..len])
            .ok()?;

        Some(&buf[..len])
    }

    /// Erase the sector and write the state blob.
    pub fn save(&mut self, state: &[u8]) -> bool {
        if state.is_empty() || state.len() > MAX_STATE {
            return false;
        }
        if self
            .flash
            .blocking_erase(STATE_OFFSET, STATE_OFFSET + ERASE_SIZE as u32)
            .is_err()
        {
            return false;
        }
        let mut header = [0u8; HEADER_SIZE as usize];
        header[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        header[4..8].copy_from_slice(&(state.len() as u32).to_le_bytes());
        if self.flash.blocking_write(STATE_OFFSET, &header).is_err() {
            return false;
        }
        self.flash
            .blocking_write(STATE_OFFSET + HEADER_SIZE, state)
            .is_ok()
    }
}
