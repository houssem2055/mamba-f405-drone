#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkTransport {
    Lte4G = 0,
    Satellite = 1,
    LoRa = 2,
    Disconnected = 3,
}

#[derive(Debug, Clone, Copy)]
pub struct LinkHealth {
    pub lte_4g_ok: bool,
    pub lte_rssi_dbm: i16,
    pub sat_ok: bool,
    pub sat_latency_ms: u16,
    pub lora_ok: bool,
    pub lora_rssi_dbm: i16,
}

pub struct GlobalLinkManager {
    pub active_transport: LinkTransport,
    pub failover_count: u32,
    pub last_heartbeat_ms: u32,
    pub link_timeout_ms: u32,
}

impl Default for GlobalLinkManager {
    fn default() -> Self {
        Self::new(1500)
    }
}

impl GlobalLinkManager {
    pub const fn new(link_timeout_ms: u32) -> Self {
        Self {
            active_transport: LinkTransport::Lte4G,
            failover_count: 0,
            last_heartbeat_ms: 0,
            link_timeout_ms,
        }
    }

    /// Selects the best available global link: 4G LTE -> Satellite -> LoRa -> Disconnected
    pub fn select_best_link(&mut self, health: &LinkHealth, now_ms: u32) -> LinkTransport {
        let next = if health.lte_4g_ok && health.lte_rssi_dbm > -110 {
            self.last_heartbeat_ms = now_ms;
            LinkTransport::Lte4G
        } else if health.sat_ok {
            self.last_heartbeat_ms = now_ms;
            LinkTransport::Satellite
        } else if health.lora_ok && health.lora_rssi_dbm > -115 {
            self.last_heartbeat_ms = now_ms;
            LinkTransport::LoRa
        } else if now_ms.saturating_sub(self.last_heartbeat_ms) > self.link_timeout_ms {
            LinkTransport::Disconnected
        } else {
            self.active_transport
        };

        if next != self.active_transport {
            self.failover_count += 1;
            self.active_transport = next;
        }
        self.active_transport
    }
}
