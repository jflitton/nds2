// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
/***************************************************************************

    NDS-II workstation comm board, without the workstation

    An NDS-II workstation (a Series IV, whose CPIO is the NRM's) has its own
    iSBC 550.  Its ROM boots over the network from the NRM: boot type 1
    brings the workstation TCL (COMM3.X03) and its tables.  The workstation
    OS that drives that TCL isn't on the NRM's disk (/WORKSTATION.OS is 0
    bytes), so this machine has no host processor.  The host is a program
    outside MAME, talking to the board through a UDP "host bridge".

    Multibus
      20000-3FFFF  host RAM (128 KB).  2000:F000 is the CPIO mailbox the
                   board checks in at (it waits for 99h there), 2041:0000
                   its command block (board ID 2), as on a Series IV.
      Elsewhere    nothing: reads 00h, like the NRM's empty Multibus.
      I/O 00A4     the board's wakeup port.  Every other Multibus I/O write
                   the board makes (a host doorbell) goes to the bridge.

    The bridge (NDSWS_HOST=[HOST:]PORT, a UDP socket; the last sender is
    the host).  Little-endian throughout:
      host -> MAME   'W' addr:u32 data...         write host RAM
                     'R' tag:u16 addr:u32 len:u16 read host RAM (len <= 4096)
                     'O' port:u16 value:u8        I/O write to the Multibus
                     'D' tag:u16 addr:u32 len:u16 debug: read the board's own
                                                  address space (no side effects)
      MAME -> host   'r' tag:u16 addr:u32 data... read reply
                     'd' tag:u16 addr:u32 cs:u16 ip:u16 data...  debug reply
                     'o' time:f64 port:u16 value:u8   the board wrote a port
                     'i' time:f64 state:u8        system interrupt line
    Any datagram from the host, even an empty one, registers it.

    NDSWS_STATION=00-AA-00-00-04-51 sets the board's station address (the
    default: the workstation sysgened on the NRM, "SHOP").  The cable is the
    iSBC 550's own (NRM_ETH_UDP, NRM_ETH_PEER, NRM_ETH_PCAP).

***************************************************************************/

#include "emu.h"

#include "isbc550.h"

#include "cpu/i86/i86.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>


#define LOG_BRIDGE (1U << 1)

#define VERBOSE (LOG_GENERAL | LOG_BRIDGE)
#include "logmacro.h"

#define LOGBRIDGE(...) LOGMASKED(LOG_BRIDGE, __VA_ARGS__)


namespace {

class ndsws_state : public driver_device
{
public:
	ndsws_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_comm(*this, "comm")
	{
	}

	void ndsws(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	static constexpr offs_t RAM_BASE = 0x20000;
	static constexpr offs_t RAM_SIZE = 0x20000;

	uint8_t mb_r(offs_t offset);
	void mb_w(offs_t offset, uint8_t data);
	uint8_t mb_io_r(offs_t offset);
	void mb_io_w(offs_t offset, uint8_t data);
	void io_out(uint16_t port, uint8_t data);

	TIMER_CALLBACK_MEMBER(bridge_poll);
	void bridge_send(const std::vector<uint8_t> &msg);
	void bridge_event(char kind, const uint8_t *data, size_t len);

	required_device<isbc550_device> m_comm;

	std::unique_ptr<uint8_t[]> m_ram;
	int m_fd = -1;
	sockaddr_in m_host{};
	bool m_have_host = false;
	emu_timer *m_bridge_timer = nullptr;
};


uint8_t ndsws_state::mb_r(offs_t offset)
{
	if (offset >= RAM_BASE && offset < RAM_BASE + RAM_SIZE)
		return m_ram[offset - RAM_BASE];
	return 0x00;
}

void ndsws_state::mb_w(offs_t offset, uint8_t data)
{
	if (offset >= RAM_BASE && offset < RAM_BASE + RAM_SIZE)
		m_ram[offset - RAM_BASE] = data;
}

uint8_t ndsws_state::mb_io_r(offs_t offset)
{
	return 0xff;
}

// I/O writes on the Multibus, from the board or from the host
void ndsws_state::io_out(uint16_t port, uint8_t data)
{
	if (port == 0x00a4)
		m_comm->wakeup_w(data);
}

void ndsws_state::mb_io_w(offs_t offset, uint8_t data)
{
	if (offset == 0x00a4)
	{
		io_out(offset, data);
		return;
	}
	LOGBRIDGE("%s: board writes Multibus I/O %04X <- %02X\n", machine().describe_context(), offset, data);
	uint8_t const ev[3] = { uint8_t(offset), uint8_t(offset >> 8), data };
	bridge_event('o', ev, 3);
}


//**************************************************************************
//  The host bridge
//**************************************************************************

void ndsws_state::bridge_send(const std::vector<uint8_t> &msg)
{
	if (m_fd >= 0 && m_have_host)
		sendto(m_fd, msg.data(), msg.size(), 0, reinterpret_cast<const sockaddr *>(&m_host), sizeof(m_host));
}

void ndsws_state::bridge_event(char kind, const uint8_t *data, size_t len)
{
	double const t = machine().time().as_double();
	std::vector<uint8_t> msg(1 + 8);
	msg[0] = uint8_t(kind);
	std::memcpy(&msg[1], &t, 8);   // little-endian host
	msg.insert(msg.end(), data, data + len);
	bridge_send(msg);
}

TIMER_CALLBACK_MEMBER(ndsws_state::bridge_poll)
{
	uint8_t buf[2048];
	for (;;)
	{
		sockaddr_in sa{};
		socklen_t salen = sizeof(sa);
		ssize_t const n = recvfrom(m_fd, buf, sizeof(buf), 0, reinterpret_cast<sockaddr *>(&sa), &salen);
		if (n < 0)
			break;
		if (!m_have_host || sa.sin_addr.s_addr != m_host.sin_addr.s_addr || sa.sin_port != m_host.sin_port)
		{
			char name[INET_ADDRSTRLEN];
			inet_ntop(AF_INET, &sa.sin_addr, name, sizeof(name));
			LOGBRIDGE("host is %s:%u\n", name, ntohs(sa.sin_port));
		}
		m_host = sa;
		m_have_host = true;
		if (n < 1)
			continue;

		auto const u16 = [&buf] (int i) { return uint16_t(buf[i] | (buf[i + 1] << 8)); };
		auto const u32 = [&buf] (int i) { return uint32_t(buf[i] | (buf[i + 1] << 8) | (buf[i + 2] << 16) | (buf[i + 3] << 24)); };
		switch (buf[0])
		{
		case 'W':
			if (n >= 5)
				for (ssize_t i = 5; i < n; i++)
					mb_w(u32(1) + (i - 5), buf[i]);
			break;
		case 'R':
			if (n >= 9)
			{
				uint16_t const len = std::min<uint16_t>(u16(7), 4096);
				uint32_t const addr = u32(3);
				std::vector<uint8_t> msg(buf, buf + 7);
				msg[0] = 'r';
				for (unsigned i = 0; i < len; i++)
					msg.push_back(mb_r(addr + i));
				bridge_send(msg);
			}
			break;
		case 'D':
			if (n >= 9)
			{
				auto dis = machine().disable_side_effects();
				uint16_t const len = std::min<uint16_t>(u16(7), 4096);
				uint32_t const addr = u32(3);
				auto &cpu = *m_comm->subdevice<cpu_device>("cpu");
				auto &space = cpu.space(AS_PROGRAM);
				std::vector<uint8_t> msg(buf, buf + 7);
				msg[0] = 'd';
				uint16_t const cs = cpu.state_int(I8086_CS), ip = cpu.state_int(I8086_IP);
				msg.insert(msg.end(), { uint8_t(cs), uint8_t(cs >> 8), uint8_t(ip), uint8_t(ip >> 8) });
				for (unsigned i = 0; i < len; i++)
					msg.push_back(space.read_byte((addr + i) & 0xfffff));
				bridge_send(msg);
			}
			break;
		case 'O':
			if (n >= 4)
			{
				LOGBRIDGE("host writes Multibus I/O %04X <- %02X\n", u16(1), buf[3]);
				io_out(u16(1), buf[3]);
			}
			break;
		default:
			LOGBRIDGE("bridge: unknown message %02X (%d bytes)\n", buf[0], int(n));
			break;
		}
	}
}


//**************************************************************************
//  Machine
//**************************************************************************

void ndsws_state::machine_start()
{
	m_ram = std::make_unique<uint8_t[]>(RAM_SIZE);
	std::fill_n(m_ram.get(), RAM_SIZE, 0);
	save_pointer(NAME(m_ram), RAM_SIZE);

	m_bridge_timer = timer_alloc(FUNC(ndsws_state::bridge_poll), this);
	char const *const spec = std::getenv("NDSWS_HOST");
	if (spec && *spec)
	{
		std::string host = "127.0.0.1";
		std::string port = spec;
		if (auto const colon = port.rfind(':'); colon != std::string::npos)
		{
			host = port.substr(0, colon);
			port = port.substr(colon + 1);
		}
		sockaddr_in sa{};
		sa.sin_family = AF_INET;
		sa.sin_port = htons(uint16_t(std::atoi(port.c_str())));
		int const fd = socket(AF_INET, SOCK_DGRAM, 0);
		if (fd < 0 || inet_pton(AF_INET, host.c_str(), &sa.sin_addr) != 1 ||
				bind(fd, reinterpret_cast<sockaddr *>(&sa), sizeof(sa)) < 0)
		{
			osd_printf_error("ndsws: can't bind the host bridge to UDP %s: %s\n", spec, std::strerror(errno));
			if (fd >= 0)
				close(fd);
		}
		else
		{
			fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
			m_fd = fd;
			osd_printf_info("ndsws: host bridge on UDP %s\n", spec);
			m_bridge_timer->adjust(attotime::from_usec(100), 0, attotime::from_usec(100));
		}
	}
	else
		osd_printf_warning("ndsws: no NDSWS_HOST, so no host: the board will wait at its check-in\n");
}

void ndsws_state::machine_reset()
{
}

void ndsws_state::ndsws(machine_config &config)
{
	ISBC550(config, m_comm);
	m_comm->set_board_id(2);

	// 00-AA-00-00-04-51 ("SHOP" in /SYSTEM/COMM3.X01), or NDSWS_STATION
	uint8_t station[6] = { 0x00, 0xaa, 0x00, 0x00, 0x04, 0x51 };
	if (char const *const s = std::getenv("NDSWS_STATION"); s && *s)
	{
		unsigned b[6];
		if (std::sscanf(s, "%x-%x-%x-%x-%x-%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6 ||
				std::sscanf(s, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6)
			for (int i = 0; i < 6; i++)
				station[i] = uint8_t(b[i]);
	}
	m_comm->set_station_address(station);
	m_comm->mb_mem_r().set(FUNC(ndsws_state::mb_r));
	m_comm->mb_mem_w().set(FUNC(ndsws_state::mb_w));
	m_comm->mb_io_r().set(FUNC(ndsws_state::mb_io_r));
	m_comm->mb_io_w().set(FUNC(ndsws_state::mb_io_w));
	m_comm->mb_int().set([this] (int state) {
		uint8_t const s = state ? 1 : 0;
		bridge_event('i', &s, 1);
	});
}


ROM_START( ndsws )
ROM_END

} // anonymous namespace


//    YEAR  NAME   PARENT  COMPAT  MACHINE  INPUT  CLASS        INIT        COMPANY  FULLNAME                                     FLAGS
COMP( 1982, ndsws, 0,      0,      ndsws,   0,     ndsws_state, empty_init, "Intel", "NDS-II workstation comm board (no host)", MACHINE_NOT_WORKING | MACHINE_NO_SOUND_HW )
