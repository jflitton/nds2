// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
/***************************************************************************

    Intel iSBC 550 Ethernet Communications Controller

    Processor board: 5 MHz 8088 running the Data Link Layer (DLL) firmware
    (ROMs 104671-001 at FE000, 104670-001 at FF000), 8237-2 DMA, 8253,
    8255A, 8259A, 8202A DRAM controller, 8289 bus arbiter.  SerDes board:
    Manchester encode/decode, framing, CRC, station-address PROM.  No
    cable: the two boards are connected through the backplane.

    Everything below is from the iSBC 550 Hardware Reference Manual
    (121746-001, Jul 1981) unless marked otherwise.

    Memory (para 4-9)
      00000-007FF  local DRAM (SYS/LOC = 0) or system memory (SYS/LOC = 1)
      00800-EFFFF  system bus (Multibus) memory
      F0000-F3FFF  DRAM (16 KB); interrupt vectors live in its first 2 KB
      F4000-F5FFF  a memory write here routes I/O cycles to the Multibus
      F6000-F7FFF  a memory write here routes I/O cycles to the onboard ports
      F8000-F9FFF  SRAM (8 KB): packet buffers; the 8237 addresses only this
      FE000-FFFFF  EPROM

    Onboard I/O (Table 4-1; the firmware decodes on A0-A7, see self-test 8)
      00/01  set/clear TXSRT (transmit start; TXC clears it)
      02-04  set RXAV1-3 (DMA channel 1-3 ready to receive)
      05     reset error (receive length and CRC error flip-flops)
      06     clear channel counter (next receive uses DMA channel 1)
      07     test point
      80/90  set/clear system interrupt (Multibus level from switch S1)
      A0/B0  set/clear SYS/LOC
      C0-CF  8237-2      D0-D3  8253 (alarm, real-time clock, backoff)
      E0-E3  8255A       F0/F1  8259A

    8255A (Table 4-2)
      A in:   0 MBINT  1 HLDA  2 carrier sense  3 ENABLETXD  4 LEN ERR
              5 CRC ERR  6 TX timeout  7 TX collision
      B out:  0 CLR SER  1 READ ADD/  2 FRC CRC  3 PROMISCUOUS RCV/
              4 NORMAL MODE  5 VERIFY ON BRD/  6 RXEN/  7 TXEN/
      C out:  0 VERIFY XCVR/  1 LED (1 = test failed)  2 CRQ LCK/
      C in:   4-6 command-block jumpers  7 confidence-test loop jumper

    8259A (para 4-27): IR0-IR2 receive complete on DMA channels 1-3, IR3
    transmit complete (channel 0), IR4 wakeup, IR5-IR7 timers 0-2.

    Wakeup port (para 4-14): a host write with data bit 0 set resets the
    board, bit 1 raises the command interrupt (IR4), bit 2 clears the
    system-interrupt latch.

    The cable (not Intel's; added for nds2): with NRM_ETH_UDP=[HOST:]PORT the
    board binds a UDP socket (HOST defaults to 127.0.0.1).  Every datagram
    is one Ethernet frame, destination address through data, without the
    FCS.  Frames the board transmits go to every peer that has sent it a
    datagram; a datagram shorter than 14 bytes only registers its sender.
    NRM_ETH_PEER=[HOST:]PORT joins another board's cable: that peer gets
    every frame, and an empty datagram once a second so that it knows we're
    there whichever started first.  NRM_ETH_PCAP=FILE also writes the wire
    to a pcap file, stamped with emulated time.  Without NRM_ETH_UDP nothing
    is ever received and transmitted frames are only logged.

    Receive (para 3-13, and the firmware: F000:F0D2, F15C, F31C): the
    firmware points a receive channel one byte before its buffer's frame,
    with a count of 1521 = the largest frame plus 3, and takes the frame
    length as the bytes transferred - 7.  So the SerDes delivers a startup
    byte, the frame, the FCS and two shutdown bytes.  Frames shorter than
    60 bytes are padded on arrival, as a sender would have.

    The station-address PROM was not read; m_station is set by the machine
    (the NRM's sysgened address), with the CRC the firmware checks.

***************************************************************************/

#include "emu.h"
#include "isbc550.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#define LOG_SERDES  (1U << 1)
#define LOG_HOST    (1U << 2)
#define LOG_FRAMES  (1U << 3)
#define LOG_UNMAP   (1U << 4)

#define VERBOSE (LOG_GENERAL | LOG_SERDES | LOG_HOST | LOG_FRAMES | LOG_UNMAP)
#include "logmacro.h"

#define LOGSERDES(...) LOGMASKED(LOG_SERDES, __VA_ARGS__)
#define LOGHOST(...)   LOGMASKED(LOG_HOST, __VA_ARGS__)
#define LOGFRAMES(...) LOGMASKED(LOG_FRAMES, __VA_ARGS__)
#define LOGUNMAP(...)  LOGMASKED(LOG_UNMAP, __VA_ARGS__)

DEFINE_DEVICE_TYPE(ISBC550, isbc550_device, "isbc550", "Intel iSBC 550 Ethernet Communications Controller")

namespace {

ROM_START( isbc550 )
	ROM_REGION( 0x2000, "firmware", 0 )
	ROM_LOAD( "104671-001.bin", 0x0000, 0x1000, CRC(d0ec2850) SHA1(afc825340b93d597ad3711b41fd074fd61b1d1bf) )
	ROM_LOAD( "104670-001.bin", 0x1000, 0x1000, CRC(799e6c94) SHA1(b0b32e852468117900ba33f3e0b61eba46b78aea) )
ROM_END

// the CRC the self-test (FF8F4, test 10h) checks over the address-PROM bytes:
// CRC-CCITT, polynomial 1021h, initial FFFFh, MSB first
uint16_t crc_ccitt(const uint8_t *p, size_t n)
{
	uint16_t crc = 0xffff;
	while (n--)
	{
		uint8_t b = *p++;
		for (int i = 0; i < 8; i++, b <<= 1)
			crc = ((crc ^ (b << 8)) & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
	}
	return crc;
}

// Ethernet FCS: CRC-32, reflected, polynomial EDB88320h.  A frame with a
// good FCS leaves 2144DF1Ch (the complemented residue).
uint32_t crc32_ethernet(const uint8_t *p, size_t n)
{
	uint32_t crc = 0xffffffff;
	while (n--)
	{
		crc ^= *p++;
		for (int i = 0; i < 8; i++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
	}
	return ~crc;
}

} // anonymous namespace


isbc550_device::isbc550_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	device_t(mconfig, ISBC550, tag, owner, clock),
	m_cpu(*this, "cpu"),
	m_pic(*this, "pic"),
	m_pit(*this, "pit"),
	m_ppi(*this, "ppi"),
	m_dma(*this, "dma"),
	m_rom(*this, "firmware"),
	m_mb_mem_r(*this, 0xff),
	m_mb_mem_w(*this),
	m_mb_io_r(*this, 0xff),
	m_mb_io_w(*this),
	m_mb_int(*this)
{
}

const tiny_rom_entry *isbc550_device::device_rom_region() const
{
	return ROM_NAME( isbc550 );
}


//**************************************************************************
//  Processor board
//**************************************************************************

void isbc550_device::cpu_mem(address_map &map)
{
	map(0x00000, 0xfffff).lrw8(
			NAME([this] (offs_t offset) { return m_mb_mem_r(offset); }),
			NAME([this] (offs_t offset, uint8_t data) { m_mb_mem_w(offset, data); }));
	map(0x00000, 0x007ff).rw(FUNC(isbc550_device::low_r), FUNC(isbc550_device::low_w));
	map(0xf0000, 0xf3fff).lrw8(
			NAME([this] (offs_t offset) { return m_dram[offset]; }),
			NAME([this] (offs_t offset, uint8_t data) { m_dram[offset] = data; }));
	map(0xf4000, 0xf7fff).lrw8(
			NAME([] (offs_t offset) { return uint8_t(0xff); }),
			NAME([this] (offs_t offset, uint8_t data) { m_sysio = offset < 0x2000; }));
	map(0xf8000, 0xf9fff).lrw8(
			NAME([this] (offs_t offset) { return m_sram[offset]; }),
			NAME([this] (offs_t offset, uint8_t data) { m_sram[offset] = data; }));
	map(0xfa000, 0xfdfff).noprw();
	map(0xfe000, 0xfffff).rom().region("firmware", 0);
}

void isbc550_device::cpu_io(address_map &map)
{
	map(0x0000, 0xffff).rw(FUNC(isbc550_device::io_r), FUNC(isbc550_device::io_w));
}

uint8_t isbc550_device::low_r(offs_t offset)
{
	return m_sysloc ? m_mb_mem_r(offset) : m_dram[offset];
}

void isbc550_device::low_w(offs_t offset, uint8_t data)
{
	if (m_sysloc)
		m_mb_mem_w(offset, data);
	else
		m_dram[offset] = data;
}

uint8_t isbc550_device::io_r(offs_t offset)
{
	return m_sysio ? m_mb_io_r(offset) : local_io_r(offset & 0xff);
}

void isbc550_device::io_w(offs_t offset, uint8_t data)
{
	if (m_sysio)
	{
		LOGHOST("%s: Multibus I/O write %04X <- %02X\n", machine().describe_context(), offset, data);
		m_mb_io_w(offset, data);
	}
	else
		local_io_w(offset & 0xff, data);
}

uint8_t isbc550_device::local_io_r(uint8_t port)
{
	switch (port >> 4)
	{
	case 0xc: return m_dma->read(port & 0x0f);
	case 0xd: return m_pit->read(port & 3);
	case 0xe: return m_ppi->read(port & 3);
	case 0xf: return pic_r(port & 1);
	default:
		if (!machine().side_effects_disabled())
			LOGUNMAP("%s: onboard I/O read %02X\n", machine().describe_context(), port);
		return 0xff;
	}
}

void isbc550_device::local_io_w(uint8_t port, uint8_t data)
{
	switch (port >> 4)
	{
	case 0x0:
		switch (port & 7)
		{
		case 0: LOGSERDES("TXSRT set\n"); start_transmit(); break;
		case 1: m_txsrt = false; break;
		case 2: case 3: case 4: m_rxav[(port & 7) - 2] = true; net_deliver(); break;
		case 5: m_lenerr = m_crcerr = false; break;
		case 6: m_chan = 0; break;
		case 7: break;   // test point
		}
		break;
	case 0x8:
		LOGHOST("%s: system interrupt set\n", machine().describe_context());
		m_mbint = true;
		m_mb_int(1);
		break;
	case 0x9:
		m_mbint = false;
		m_mb_int(0);
		break;
	case 0xa: m_sysloc = true; break;
	case 0xb: m_sysloc = false; break;
	case 0xc: m_dma->write(port & 0x0f, data); break;
	case 0xd: m_pit->write(port & 3, data); break;
	case 0xe: m_ppi->write(port & 3, data); break;
	case 0xf: pic_w(port & 1, data); break;
	default:
		LOGUNMAP("%s: onboard I/O write %02X <- %02X\n", machine().describe_context(), port, data);
		break;
	}
}

// Where the firmware looks for the host's command block (F000:E094): a
// segment from the table at FE2BC, by board ID (ID 2: 2041:0000).
uint32_t isbc550_device::command_block() const
{
	return uint32_t(m_rom[0x2bc + 2 * m_board_id] | (m_rom[0x2bd + 2 * m_board_id] << 8)) << 4;
}

void isbc550_device::wakeup_w(uint8_t data)
{
	// Once downloaded code is started (command 02/04) the firmware marks
	// F3FFE = FFh and a wakeup means "look at the MIP queues" (F000:E10D).
	bool const mip = m_dram[0x3ffe] == 0xff;
	if (BIT(data, 1) && !BIT(data, 0) && mip)
		LOGHOST("%s: wakeup <- %02X (MIP)\n", machine().describe_context(), data);
	else if (BIT(data, 1) && !BIT(data, 0) && (VERBOSE & LOG_HOST))
	{
		uint32_t const cb = command_block();
		std::string bytes;
		for (int i = 0; i < 32; i++)
			bytes += util::string_format(" %02X", m_mb_mem_r(cb + i));
		LOGHOST("%s: wakeup <- %02X, command block %05X:%s\n", machine().describe_context(), data, cb, bytes);
	}
	else
		LOGHOST("%s: wakeup <- %02X\n", machine().describe_context(), data);
	if (BIT(data, 0))
	{
		reset();
		return;
	}
	if (BIT(data, 2))
	{
		m_mbint = false;
		m_mb_int(0);
	}
	if (BIT(data, 1))
		irq_set(4);
}


//**************************************************************************
//  Interrupts.  The 8259A is edge-triggered; the sources behind IR0-IR4 hold
//  their request until it is acknowledged, by INTA or by a poll.
//**************************************************************************

void isbc550_device::irq_line(int level, int state)
{
	switch (level)
	{
	case 0: m_pic->ir0_w(state); break;
	case 1: m_pic->ir1_w(state); break;
	case 2: m_pic->ir2_w(state); break;
	case 3: m_pic->ir3_w(state); break;
	case 4: m_pic->ir4_w(state); break;
	}
}

void isbc550_device::irq_set(int level)
{
	m_irq_latch |= 1 << level;
	irq_line(level, 1);
}

void isbc550_device::irq_ack(int level)
{
	if (level < 5 && BIT(m_irq_latch, level))
	{
		m_irq_latch &= ~(1 << level);
		irq_line(level, 0);
	}
}

IRQ_CALLBACK_MEMBER(isbc550_device::inta_cb)
{
	uint8_t const vector = m_pic->acknowledge();
	irq_ack(vector & 7);
	return vector;
}

uint8_t isbc550_device::pic_r(offs_t offset)
{
	uint8_t const data = m_pic->read(offset);
	if (offset == 0 && m_poll && !machine().side_effects_disabled())
	{
		m_poll = false;
		if (BIT(data, 7))
			irq_ack(data & 7);
	}
	return data;
}

void isbc550_device::pic_w(offs_t offset, uint8_t data)
{
	if (offset == 0 && (data & 0x18) == 0x08)   // OCW3
		m_poll = BIT(data, 2);
	m_pic->write(offset, data);
}


//**************************************************************************
//  SerDes board
//**************************************************************************

uint8_t isbc550_device::status_r()
{
	return (m_mbint ? 0x01 : 0) | (m_tx_active ? 0x08 : 0) | (m_lenerr ? 0x10 : 0) |
			(m_crcerr ? 0x20 : 0) | (m_txto ? 0x40 : 0) | (m_clsn ? 0x80 : 0);
}

void isbc550_device::control_w(uint8_t data)
{
	uint8_t const old = m_portb;
	m_portb = data;
	if (BIT(data, 0) && !BIT(old, 0))
		serdes_reset();
	// READ ADD/ falling: the station-address PROM is received through the
	// current DMA channel as if it were a frame (para 3-14): 2 invalid bytes,
	// the 6-byte address, 8 zeros, the 2-byte CRC.  Then LEN ERR and RXCMP.
	if (!BIT(data, 1) && BIT(old, 1))
	{
		if (m_lenerr || !m_rxav[m_chan])
			LOGSERDES("read address ignored (LEN ERR %d, RXAV%d %d)\n", m_lenerr, m_chan + 1, m_rxav[m_chan]);
		else
		{
			std::vector<uint8_t> frame(2, 0x00);
			frame.insert(frame.end(), m_station, m_station + 6);
			frame.insert(frame.end(), 8, 0x00);
			uint16_t const crc = crc_ccitt(&frame[2], 14);
			frame.push_back(crc >> 8);
			frame.push_back(crc & 0xff);
			start_receive(std::move(frame), true);
		}
	}
}

// CLR SER.  It doesn't touch the error flip-flops: self-test 12h asserts it
// before reading CRC ERR.
void isbc550_device::serdes_reset()
{
	LOGSERDES("CLR SER\n");
	m_rx_timer->adjust(attotime::never);
	m_tx_timer->adjust(attotime::never);
	for (int ch = 0; ch < 4; ch++)
		dreq(ch, 0);
	m_rx_ch = -1;
	m_rxq.clear();
	m_tx_active = false;
	m_txbuf.clear();
}

void isbc550_device::dreq(int ch, int state)
{
	switch (ch)
	{
	case 0: m_dma->dreq0_w(state); break;
	case 1: m_dma->dreq1_w(state); break;
	case 2: m_dma->dreq2_w(state); break;
	case 3: m_dma->dreq3_w(state); break;
	}
}

void isbc550_device::start_receive(std::vector<uint8_t> &&data, bool address)
{
	m_rx_ch = m_chan + 1;
	m_rx_address = address;
	m_rxq = std::move(data);
	m_rxpos = 0;
	LOGSERDES("receive %u bytes on DMA channel %d%s\n", unsigned(m_rxq.size()), m_rx_ch, address ? " (station address)" : "");
	dreq(m_rx_ch, 1);
}

uint8_t isbc550_device::dma_rx_r(int ch)
{
	if (ch != m_rx_ch || m_rxpos >= m_rxq.size())
		return 0xff;
	uint8_t const data = m_rxq[m_rxpos++];
	if (m_rxpos == m_rxq.size())
	{
		dreq(ch, 0);
		m_rx_timer->adjust(attotime::zero, ch);
	}
	return data;
}

TIMER_CALLBACK_MEMBER(isbc550_device::rx_complete)
{
	if (param != m_rx_ch)
		return;
	if (m_rx_address)
		m_lenerr = true;
	m_rxav[m_chan] = false;
	m_chan = (m_chan + 1) % 3;
	m_rx_ch = -1;
	irq_set(param - 1);   // IR0-IR2: receive complete on channel 1-3
	net_deliver();
}

void isbc550_device::start_transmit()
{
	m_txsrt = true;
	bool const verify = !BIT(m_portb, 5) || !BIT(m_portc, 0);
	if (BIT(m_portb, 7) && !verify)
		return;   // TXEN/ false: nothing gated to the transceiver
	m_txbuf.clear();
	m_tx_active = true;
	dreq(0, 1);   // TXRQ: the link is always quiet here
}

void isbc550_device::dma_eop_w(int state)
{
	if (state == ASSERT_LINE && m_tx_active)
	{
		dreq(0, 0);
		m_tx_timer->adjust(attotime::zero);
	}
}

TIMER_CALLBACK_MEMBER(isbc550_device::tx_complete)
{
	if (!m_tx_active)
		return;
	m_tx_active = false;
	m_txsrt = false;
	auto const &f = m_txbuf;
	bool const verify = !BIT(m_portb, 5) || !BIT(m_portc, 0);

	if (verify)
	{
		// Loopback (para 3-15): the frame is received at the same time, but
		// not stored; its FCS is part of the test frame.  The self-test
		// expects LEN ERR when the destination isn't one we receive (test
		// 14h) and CRC ERR for a bad FCS or FRC CRC (tests 11h, 12h).
		bool const promiscuous = !BIT(m_portb, 3);
		bool const recognized = f.size() >= 6 && (BIT(f[0], 0) || promiscuous || std::equal(m_station, m_station + 6, f.begin()));
		if (!recognized)
			m_lenerr = true;
		else if (BIT(m_portb, 2) || f.size() < 4 || crc32_ethernet(f.data(), f.size()) != 0x2144df1c)
			m_crcerr = true;
		LOGSERDES("verify %s: %u bytes, %s, CRC ERR %d LEN ERR %d\n", BIT(m_portb, 5) ? "transceiver" : "onboard",
				unsigned(f.size()), recognized ? "received" : "not for us", m_crcerr, m_lenerr);
	}
	else if (f.size() >= 14)
	{
		LOGFRAMES("Ethernet TX %u bytes  dst %02X-%02X-%02X-%02X-%02X-%02X  src %02X-%02X-%02X-%02X-%02X-%02X  type %02X%02X\n",
				unsigned(f.size()), f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9], f[10], f[11], f[12], f[13]);
		net_send(f);
	}
	else
		LOGFRAMES("Ethernet TX %u bytes (runt)\n", unsigned(f.size()));

	irq_set(3);   // TXC
}


//**************************************************************************
//  The cable: a UDP socket
//**************************************************************************

// "[HOST:]PORT", HOST defaulting to 127.0.0.1
static bool parse_udp(const char *spec, sockaddr_in &sa)
{
	std::string host = "127.0.0.1";
	std::string port = spec;
	if (auto const colon = port.rfind(':'); colon != std::string::npos)
	{
		host = port.substr(0, colon);
		port = port.substr(colon + 1);
	}
	sa = sockaddr_in{};
	sa.sin_family = AF_INET;
	sa.sin_port = htons(uint16_t(std::atoi(port.c_str())));
	return inet_pton(AF_INET, host.c_str(), &sa.sin_addr) == 1;
}

void isbc550_device::net_open()
{
	char const *const spec = std::getenv("NRM_ETH_UDP");
	if (spec && *spec)
	{
		sockaddr_in sa;
		int const fd = socket(AF_INET, SOCK_DGRAM, 0);
		if (fd < 0 || !parse_udp(spec, sa) || bind(fd, reinterpret_cast<sockaddr *>(&sa), sizeof(sa)) < 0)
		{
			osd_printf_error("iSBC 550: can't bind UDP %s: %s\n", spec, std::strerror(errno));
			if (fd >= 0)
				close(fd);
		}
		else
		{
			fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
			m_net_fd = fd;
			osd_printf_info("iSBC 550: Ethernet on UDP %s\n", spec);
			m_net_timer->adjust(attotime::from_usec(500), 0, attotime::from_usec(500));

			char const *const peer = std::getenv("NRM_ETH_PEER");
			if (peer && *peer)
			{
				if (!parse_udp(peer, sa))
					osd_printf_error("iSBC 550: bad NRM_ETH_PEER %s\n", peer);
				else
				{
					m_static_peer = std::make_pair(uint32_t(sa.sin_addr.s_addr), uint16_t(sa.sin_port));
					osd_printf_info("iSBC 550: cable joined to UDP %s\n", peer);
				}
			}
		}
	}

	char const *const pcap = std::getenv("NRM_ETH_PCAP");
	if (pcap && *pcap)
	{
		m_pcap = std::fopen(pcap, "wb");
		if (!m_pcap)
			osd_printf_error("iSBC 550: can't create %s: %s\n", pcap, std::strerror(errno));
		else
		{
			// pcap global header: microsecond timestamps, v2.4, snaplen 65535, Ethernet
			uint32_t const hdr[6] = { 0xa1b2c3d4, 0x00040002, 0, 0, 65535, 1 };
			std::fwrite(hdr, sizeof(hdr), 1, m_pcap);
			std::fflush(m_pcap);
		}
	}
}

void isbc550_device::pcap_write(const uint8_t *data, size_t len)
{
	if (!m_pcap)
		return;
	attotime const t = machine().time();
	uint32_t const rec[4] = { uint32_t(t.seconds()), uint32_t(t.attoseconds() / ATTOSECONDS_PER_MICROSECOND),
			uint32_t(len), uint32_t(len) };
	std::fwrite(rec, sizeof(rec), 1, m_pcap);
	std::fwrite(data, 1, len, m_pcap);
	std::fflush(m_pcap);
}

void isbc550_device::net_send(const std::vector<uint8_t> &frame)
{
	pcap_write(frame.data(), frame.size());
	for (auto const &peer : m_peers)
		send_to(peer, frame.data(), frame.size());
	if (m_static_peer.second && std::find(m_peers.begin(), m_peers.end(), m_static_peer) == m_peers.end())
		send_to(m_static_peer, frame.data(), frame.size());
}

void isbc550_device::send_to(const std::pair<uint32_t, uint16_t> &peer, const uint8_t *data, size_t len)
{
	if (m_net_fd < 0)
		return;
	sockaddr_in sa{};
	sa.sin_family = AF_INET;
	sa.sin_addr.s_addr = peer.first;
	sa.sin_port = peer.second;
	sendto(m_net_fd, data, len, 0, reinterpret_cast<sockaddr *>(&sa), sizeof(sa));
}

TIMER_CALLBACK_MEMBER(isbc550_device::net_poll)
{
	if (m_static_peer.second && m_net_ticks++ % 2000 == 0)
		send_to(m_static_peer, nullptr, 0);   // "I'm here", once a second

	uint8_t buf[2048];
	for (;;)
	{
		sockaddr_in sa{};
		socklen_t salen = sizeof(sa);
		ssize_t const n = recvfrom(m_net_fd, buf, sizeof(buf), 0, reinterpret_cast<sockaddr *>(&sa), &salen);
		if (n < 0)
			break;

		auto const peer = std::make_pair(uint32_t(sa.sin_addr.s_addr), uint16_t(sa.sin_port));
		if (std::find(m_peers.begin(), m_peers.end(), peer) == m_peers.end())
		{
			if (m_peers.size() == 4)
				m_peers.erase(m_peers.begin());
			m_peers.push_back(peer);
			char name[INET_ADDRSTRLEN];
			inet_ntop(AF_INET, &sa.sin_addr, name, sizeof(name));
			LOGFRAMES("Ethernet peer %s:%u\n", name, ntohs(sa.sin_port));
		}
		if (n < 14 || n > 1514)
			continue;   // a registration (or a frame no Ethernet could carry)

		std::vector<uint8_t> frame(buf, buf + n);
		if (frame.size() < 60)
			frame.resize(60, 0x00);
		pcap_write(frame.data(), frame.size());
		if (m_netq.size() == 64)
			m_netq.pop_front();
		m_netq.push_back(std::move(frame));
	}
	net_deliver();
}

// Start the next frame off the cable if the SerDes would take it.  It waits
// in the queue while the board is busy or has no receive channel armed (a
// kinder network than the real one, which would lose it), and is dropped if
// receive is off or the destination isn't for this station.
void isbc550_device::net_deliver()
{
	while (!m_netq.empty())
	{
		if (m_rx_ch >= 0 || m_lenerr)
			return;
		bool const verify = !BIT(m_portb, 5) || !BIT(m_portc, 0);
		auto &f = m_netq.front();
		if (BIT(m_portb, 0) || BIT(m_portb, 6) || verify)
		{
			LOGFRAMES("Ethernet RX dropped: receiver off (port B %02X)\n", m_portb);
			m_netq.pop_front();
			continue;
		}
		bool const promiscuous = !BIT(m_portb, 3);
		if (!promiscuous && !BIT(f[0], 0) && !std::equal(m_station, m_station + 6, f.begin()))
		{
			LOGFRAMES("Ethernet RX ignored: dst %02X-%02X-%02X-%02X-%02X-%02X\n", f[0], f[1], f[2], f[3], f[4], f[5]);
			m_netq.pop_front();
			continue;
		}
		if (!m_rxav[m_chan])
			return;

		LOGFRAMES("Ethernet RX %u bytes  dst %02X-%02X-%02X-%02X-%02X-%02X  src %02X-%02X-%02X-%02X-%02X-%02X  type %02X%02X\n",
				unsigned(f.size()), f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9], f[10], f[11], f[12], f[13]);
		uint32_t const fcs = crc32_ethernet(f.data(), f.size());
		std::vector<uint8_t> data;
		data.reserve(f.size() + 7);
		data.push_back(0x00);   // startup byte
		data.insert(data.end(), f.begin(), f.end());
		for (int i = 0; i < 4; i++)
			data.push_back(uint8_t(fcs >> (8 * i)));
		data.push_back(0x00);   // shutdown bytes
		data.push_back(0x00);
		m_netq.pop_front();
		start_receive(std::move(data), false);
		return;
	}
}


//**************************************************************************
//  Configuration
//**************************************************************************

void isbc550_device::device_add_mconfig(machine_config &config)
{
	I8088(config, m_cpu, 15_MHz_XTAL / 3);
	m_cpu->set_addrmap(AS_PROGRAM, &isbc550_device::cpu_mem);
	m_cpu->set_addrmap(AS_IO, &isbc550_device::cpu_io);
	m_cpu->set_irq_acknowledge_callback(FUNC(isbc550_device::inta_cb));

	PIC8259(config, m_pic);
	m_pic->out_int_callback().set_inputline(m_cpu, 0);

	PIT8253(config, m_pit);   // all three clocked at PCLK / 2 = 1.25 MHz (para 4-24)
	m_pit->set_clk<0>(15_MHz_XTAL / 12);
	m_pit->set_clk<1>(15_MHz_XTAL / 12);
	m_pit->set_clk<2>(15_MHz_XTAL / 12);
	m_pit->out_handler<0>().set(m_pic, FUNC(pic8259_device::ir5_w));
	m_pit->out_handler<1>().set(m_pic, FUNC(pic8259_device::ir6_w));
	m_pit->out_handler<2>().set(m_pic, FUNC(pic8259_device::ir7_w));

	I8255(config, m_ppi);
	m_ppi->in_pa_callback().set(FUNC(isbc550_device::status_r));
	m_ppi->out_pb_callback().set(FUNC(isbc550_device::control_w));
	m_ppi->out_pc_callback().set([this] (uint8_t data) { m_portc = data; });
	m_ppi->in_pc_callback().set([this] () { return uint8_t(0x80 | (m_board_id << 4) | 0x0f); });

	AM9517A(config, m_dma, 15_MHz_XTAL / 3);   // on its own DMA bus: SRAM only
	m_dma->out_hreq_callback().set(m_dma, FUNC(am9517a_device::hack_w));
	m_dma->in_memr_callback().set([this] (offs_t offset) { return m_sram[offset & 0x1fff]; });
	m_dma->out_memw_callback().set([this] (offs_t offset, uint8_t data) { m_sram[offset & 0x1fff] = data; });
	m_dma->out_iow_callback<0>().set([this] (uint8_t data) { m_txbuf.push_back(data); });
	m_dma->in_ior_callback<1>().set([this] () { return dma_rx_r(1); });
	m_dma->in_ior_callback<2>().set([this] () { return dma_rx_r(2); });
	m_dma->in_ior_callback<3>().set([this] () { return dma_rx_r(3); });
	m_dma->out_eop_callback().set(FUNC(isbc550_device::dma_eop_w));
}

void isbc550_device::device_start()
{
	m_rx_timer = timer_alloc(FUNC(isbc550_device::rx_complete), this);
	m_tx_timer = timer_alloc(FUNC(isbc550_device::tx_complete), this);
	m_net_timer = timer_alloc(FUNC(isbc550_device::net_poll), this);
	net_open();

	std::fill(std::begin(m_dram), std::end(m_dram), 0);
	std::fill(std::begin(m_sram), std::end(m_sram), 0);

	save_item(NAME(m_dram));
	save_item(NAME(m_sram));
	save_item(NAME(m_sysloc));
	save_item(NAME(m_sysio));
	save_item(NAME(m_mbint));
	save_item(NAME(m_irq_latch));
	save_item(NAME(m_poll));
	save_item(NAME(m_portb));
	save_item(NAME(m_portc));
	save_item(NAME(m_txsrt));
	save_item(NAME(m_rxav));
	save_item(NAME(m_chan));
	save_item(NAME(m_lenerr));
	save_item(NAME(m_crcerr));
	save_item(NAME(m_txto));
	save_item(NAME(m_clsn));
}

void isbc550_device::device_stop()
{
	if (m_net_fd >= 0)
		close(m_net_fd);
	m_net_fd = -1;
	if (m_pcap)
		std::fclose(m_pcap);
	m_pcap = nullptr;
}

void isbc550_device::device_reset()
{
	m_sysloc = false;
	m_sysio = false;
	m_mbint = false;
	m_mb_int(0);
	for (int level = 0; level < 5; level++)
		irq_ack(level);
	m_irq_latch = 0;
	m_poll = false;
	m_txsrt = false;
	std::fill(std::begin(m_rxav), std::end(m_rxav), false);
	m_chan = 0;
	m_lenerr = m_crcerr = m_txto = m_clsn = false;
	serdes_reset();
}
