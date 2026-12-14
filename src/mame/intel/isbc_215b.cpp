// license:BSD-3-Clause
// copyright-holders:Carl, Jeff Flitton
/***************************************************************************

    Intel iSBC 215B Winchester disk controller, closed-loop firmware,
    with a Priam 3450 on its control cable.

    Derived from MAME's isbc_215g device (Carl), which models the same board
    family: an 8089 IOP with ROM at 0000-1FFF, RAM at 4000-47FF, disk
    control ports at 8000-8038 and iSBX ports at C070-C0EF of its local
    space (iSBC 215 HRM 121593-002, Fig 4-8 and Table 4-3).

    The firmware is two 2732s (U87 even, U88 odd) at 0000-1FFF.  The dump of
    the NRM's board matches the image Eric Smith's commented disassembly
    (github.com/brouhaha/isbc215fw, 14458x.asm) reassembles to, byte for
    byte (sha256 50e994d9...).  Closed-loop drives are commanded over the 8-bit
    "general purpose data bus" with bus-address lines BA0/BA1 instead of
    step pulses; on a Priam those reach the drive's command / target-address
    registers (write) and status / current-address registers (read).

    Priam bus protocol, from the firmware (routines x16B7 write, x17FA read):
      - 8002 drive control latch: bit 3 = drive the bus (BUS0/-BUS7/),
          bit 9 = RD strobe, bits 7,8 = BA0/, BA1/ (inverted: 1,1 selects
          Priam register 0), bits 5,4,10 = head select 0,1,2, bit 6 always
          set (SAFE).
      - 8000 gate latch: bits 0-2 = write gate, read gate, address-mark
          search.  The firmware writes the head to 8002 and then the gates to
          8000, so these are separate latches.
      - 8010 = bus data, also inverted: the firmware writes FE for command
        01 (Sequence Up) and NOTs every byte it reads.
      - 8018 bit 0 = WR strobe; bits 3-4 = unit select.
      - 8008 bit 5 = vendor select: 0 Priam, 1 Pertec.
    After Sequence Up the firmware waits for status = 0Bh (READY, SEEK
    COMPLETE, CYLINDER ZERO), as the Priam manual specifies.

***************************************************************************/

#include "emu.h"
#include "isbc_215b.h"

#include "multibyte.h"

#define LOG_PORTS   (1U << 1)
#define LOG_PRIAM   (1U << 2)
#define LOG_HOST    (1U << 3)

#define VERBOSE (LOG_GENERAL | LOG_PORTS | LOG_PRIAM | LOG_HOST)
#include "logmacro.h"

#define LOGPRIAM(...) LOGMASKED(LOG_PRIAM, __VA_ARGS__)
#define LOGHOST(...)  LOGMASKED(LOG_HOST, __VA_ARGS__)

DEFINE_DEVICE_TYPE(ISBC_215B, isbc_215b_device, "isbc_215b", "iSBC 215B Winchester Disk Controller (closed loop)")

// Priam status register (Priam 3450 manual Table 3-19)
static constexpr uint8_t PST_READY      = 0x01;
static constexpr uint8_t PST_SEEK_DONE  = 0x02;
static constexpr uint8_t PST_SEEK_FAULT = 0x04;
static constexpr uint8_t PST_CYL0       = 0x08;
static constexpr uint8_t PST_BUSY       = 0x10;
static constexpr uint8_t PST_DRV_FAULT  = 0x20;
static constexpr uint8_t PST_WPROT      = 0x40;
static constexpr uint8_t PST_REJECT     = 0x80;

static constexpr uint16_t PRIAM_CYLS = 525;


isbc_215b_device::isbc_215b_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	device_t(mconfig, ISBC_215B, tag, owner, clock),
	m_maincpu(*this, finder_base::DUMMY_TAG),
	m_dmac(*this, "u84"),
	m_hdd(*this, "drive%u", 0U),
	m_sbx1(*this, "sbx1"),
	m_sbx2(*this, "sbx2"),
	m_jumpers(*this, "JUMPERS"),
	m_out_irq_func(*this)
{
}


//**************************************************************************
//  Port logging: every access, with runs of identical accesses collapsed
//**************************************************************************

void isbc_215b_device::logport(bool wr, offs_t offset, uint16_t data)
{
	// log the first few occurrences of each distinct (pc, direction, port, value)
	if (!(VERBOSE & LOG_PORTS) || machine().side_effects_disabled())
		return;
	offs_t const pc = m_dmac->pc();
	uint64_t const key = (uint64_t(pc) << 40) | (uint64_t(wr) << 32) | (uint64_t(offset) << 16) | data;
	uint32_t const n = ++m_log_seen[key];
	if (n <= 3 && m_log_count++ < 100000)
		logerror("215 pc=%04X %s %04X %s %04X%s\n", pc, wr ? "W" : "R", 0x8000 + offset * 2, wr ? "<-" : "->", data,
				n == 3 ? "  (further repeats not logged)" : "");
}


//**************************************************************************
//  Priam register bus
//**************************************************************************

void isbc_215b_device::priam_update_status(priam_drive &d)
{
	uint8_t st = d.status & (PST_REJECT | PST_SEEK_FAULT | PST_DRV_FAULT);
	if (d.sequenced)
	{
		st |= PST_READY | PST_SEEK_DONE;
		if (d.cyl == 0)
			st |= PST_CYL0;
	}
	else
		st |= PST_WPROT;    // the 3450 reports write-protect until sequenced up
	d.status = st;
}

void isbc_215b_device::priam_command(priam_drive &d, uint8_t cmd)
{
	d.status &= ~PST_REJECT;
	switch (cmd)
	{
	case 0x01: // sequence up: spin up and restore
		d.sequenced = true;
		d.cyl = 0;
		break;
	case 0x02: // sequence down
		d.sequenced = false;
		break;
	case 0x03: // restore
		if (!d.sequenced) { d.status |= PST_REJECT; break; }
		d.cyl = 0;
		break;
	case 0x04: // seek to target
		if (!d.sequenced || d.target >= PRIAM_CYLS) { d.status |= PST_REJECT; break; }
		d.cyl = d.target;
		break;
	case 0x05: // fault reset
		d.status &= ~(PST_SEEK_FAULT | PST_DRV_FAULT);
		break;
	case 0x10: // read drive ID into current-address lower byte (value not known; 3450 = ?)
		d.cur_hi = 0; d.cur_lo = 0x00;
		LOGPRIAM("priam: read drive ID\n");
		priam_update_status(d);
		return;
	case 0x11: // read bytes per sector into current-address registers
		d.cur_hi = 0x02; d.cur_lo = 0x00;
		priam_update_status(d);
		return;
	default:
		d.status |= PST_REJECT;
		break;
	}
	d.cur_hi = d.cyl >> 8;
	d.cur_lo = d.cyl & 0xff;
	priam_update_status(d);
	LOGPRIAM("priam: unit %u command %02X -> status %02X cyl %u\n", m_unit, cmd, d.status, d.cyl);
}

void isbc_215b_device::priam_strobe(bool wr, unsigned reg)
{
	priam_drive *d = selected();
	if (!d)
	{
		// The power-up test polls an empty unit for seconds: log its first few
		if (m_unit < 4 && m_nodrive_logged[m_unit]++ < 4)
			LOGPRIAM("priam: %s reg %u, no drive on unit %u%s\n", wr ? "WR" : "RD", reg, m_unit,
					(m_nodrive_logged[m_unit] == 4) ? " (further not logged)" : "");
		return;
	}
	uint8_t const bus = ~m_dctl & 0xff;      // BUS0/-BUS7/ are active low; the Priam's DBUS is active high
	if (wr)
	{
		LOGPRIAM("priam: unit %u WR reg %u <- %02X\n", m_unit, reg, bus);
		switch (reg)
		{
		case 0: priam_command(*d, bus); break;
		case 1: d->target = (d->target & 0x00ff) | ((bus & 7) << 8); break;
		case 2: d->target = (d->target & 0xff00) | bus; break;
		default: break;
		}
	}
	else
	{
		priam_update_status(*d);
		switch (reg)
		{
		case 0: d->reg_read = d->status; break;
		case 1: d->reg_read = d->cur_hi; break;
		case 2: d->reg_read = d->cur_lo; break;
		default: d->reg_read = 0xff; break;
		}
		LOGPRIAM("priam: unit %u RD reg %u -> %02X\n", m_unit, reg, d->reg_read);
	}
}


//**************************************************************************
//  Data path (as in isbc_215g)
//**************************************************************************

void isbc_215b_device::find_sector()
{
	// ID: 0/6-7 type, 0/4-5 size (128<<n), 0/0-3 cyl high, 1 cyl low, 2 sector, 3 head
	priam_drive *d = selected();
	if (!d)
		return;
	uint16_t const cyl = get_u16be(&m_idcompare[0]) & 0xfff;
	uint16_t const bps = 128 << ((m_idcompare[0] >> 4) & 3);
	auto const &geom = d->image->get_info();
	bool const ok = d->sequenced && d->cyl == cyl && m_idcompare[3] == m_head && m_head < geom.heads
			&& m_idcompare[2] < geom.sectors && bps == geom.sectorbytes && !(m_idcompare[0] >> 6);
	LOGPRIAM("find_sector: want C%u H%u S%u (%u B) at drive C%u H%u -> %s\n",
			cyl, m_idcompare[3], m_idcompare[2], bps, d->cyl, m_head, ok ? "found" : "NOT FOUND");
	if (!ok)
		return;
	m_idfound = true;
	m_lba = (cyl * geom.heads + m_head) * geom.sectors + m_idcompare[2];
	m_secoffset = 0;
}

uint16_t isbc_215b_device::read_sector()
{
	priam_drive *d = selected();
	uint16_t const wps = 64 << ((m_idcompare[0] >> 4) & 3);
	if (!d)
		return 0;
	if (!m_secoffset)
		d->image->read(m_lba, m_sector);
	if (m_secoffset >= wps)
		return 0;
	return m_sector[m_secoffset++];
}

bool isbc_215b_device::write_sector(uint16_t data)
{
	priam_drive *d = selected();
	uint16_t const wps = 64 << ((m_idcompare[0] >> 4) & 3);
	if (!d || m_secoffset >= wps)
		return true;
	m_sector[m_secoffset++] = data;
	if (m_secoffset == wps)
	{
		d->image->write(m_lba, m_sector);
		return true;
	}
	return false;
}


//**************************************************************************
//  8089 local I/O ports (HRM Table 4-3).  Bit names in comments are from
//  isbc_215g, which covers the same board family; the Priam meanings are
//  first guesses, checked against the port log.
//**************************************************************************

uint16_t isbc_215b_device::io_r(offs_t offset)
{
	uint16_t data = 0;
	priam_drive *d = selected();
	switch (offset)
	{
	case 0x00: // 8000 disk status
		// Drive lines read as their raw (active-low) level, so 1 = inactive:
		// 1 not ready (READY/), 2 seek not complete (SK COM/), 3 sector found, 4 fault, 5 bus ack,
		// 6 ID not found, 7 timeout, 8 sbx1 absent, 9-c sbx1, d vendor 2, e drive req, f index latch.
		// The Priam path flags SELECTED UNIT NOT READY when bit 1 is set (firmware x16F7).
		if (!d || !d->sequenced) data |= 0x0006;
		if (BIT(m_ctrl, 3)) data |= 0x0020;             // bus ack while the bus cycle is enabled
		data |= (!m_idfound) << 6;
		data |= (m_sbx1->get_card_device() ? 0 : 1) << 8;
		data |= m_isbx_irq[0] << 9;
		data |= m_isbx_irq[1] << 10;
		data |= BIT(m_jumpers->read(), 2) << 13;
		data |= ((m_index--) <= 0) ? 0x8000 : 0;        // fake an index pulse
		break;
	case 0x04: // 8008 status 2: 0 sbx2 absent, 1-4 sbx2, 5 vendor 0, 6 track 0/busy, 7 write protect
		data |= m_sbx2->get_card_device() ? 0 : 1;
		data |= m_isbx_irq[2] << 1;
		data |= m_isbx_irq[3] << 2;
		data |= BIT(m_jumpers->read(), 0) << 5;
		if (d && d->cyl) data |= 0x40;
		break;
	case 0x08: // 8010 drive bus data (inverted by the cable; nothing driving reads as 00)
		data = (d && BIT(m_ctrl, 9)) ? uint8_t(~d->reg_read) : 0x00;
		break;
	case 0x0c: // 8018 read: raise 8089 channel 2 CA
		if (machine().side_effects_disabled())
			break;
		m_dmac->sel_w(1);
		m_dmac->ca_w(1);
		m_dmac->ca_w(0);
		m_dmac->sel_w(0);
		break;
	case 0x10: case 0x11: case 0x12: // 8020-8024 8253 counters (not modelled)
		break;
	case 0x14: // 8028 read buffer
		if (BIT(m_gates, 1) && !BIT(m_gates, 2))
			data = read_sector();
		break;
	case 0x18: // 8030 vendor bits 1, 3-4
		data = (m_jumpers->read() >> 4) & 0x3a;
		break;
	default:
		break;
	}
	if (offset != 0x14)
		logport(false, offset, data);
	return data;
}

void isbc_215b_device::io_w(offs_t offset, uint16_t data)
{
	if (offset != 0x14)
		logport(true, offset, data);
	switch (offset)
	{
	case 0x00: // 8000 gates: 0 wr gate, 1 rd gate, 2 AM search
		m_gates = data & 7;
		if (BIT(data, 1) && BIT(data, 2))
			find_sector();
		break;
	case 0x01: // 8002 drive control: 3 drive the bus, 4 head sel 1, 5 head sel 0, 6 safe,
	           // 7 BA0/, 8 BA1/, 9 RD strobe, a head sel 2
	{
		uint16_t const old = m_ctrl;
		m_ctrl = data;
		m_head = BIT(data, 5) | (BIT(data, 4) << 1) | (BIT(data, 10) << 2);
		if (BIT(data, 9) && !BIT(old, 9))
			priam_strobe(false, ~data >> 7 & 3);
		break;
	}
	case 0x04: // 8008 clear index and ID-not-compare latches
		m_index = 10;
		m_idfound = false;
		break;
	case 0x08: // 8010: drive bus data (low byte, inverted), bit 8 = host interrupt
		m_dctl = data;
		m_out_irq_func(BIT(data, 8));
		break;
	case 0x0c: // 8018 unit select and control: 0 WR strobe, 3-4 unit
	{
		uint16_t const old = m_usel;
		m_usel = data;
		m_unit = (data >> 3) & 3;
		if (BIT(data, 0) && !BIT(old, 0) && BIT(m_ctrl, 3))
			priam_strobe(true, ~m_ctrl >> 7 & 3);
		break;
	}
	case 0x10: case 0x11: case 0x12: case 0x13: // 8253
		break;
	case 0x14: // 8028 write buffer
		if (BIT(m_gates, 0) && write_sector(data))
		{
			m_dmac->ext1_w(1);
			m_dmac->ext1_w(0);
		}
		break;
	case 0x18: // 8030 sector ID high comparator
		put_u16be(&m_idcompare[0], data);
		break;
	case 0x1c: // 8038 sector ID low comparator
		put_u16be(&m_idcompare[2], data);
		break;
	default:
		break;
	}
}


//**************************************************************************
//  Host side
//**************************************************************************

uint16_t isbc_215b_device::mem_r(offs_t offset, uint16_t mem_mask)
{
	// the 8089 reads its system configuration pointer at FFFF6: SYSBUS, SCB = wakeup:0000
	switch (offset)
	{
	case 0x7fffb: return 1;
	case 0x7fffc: return 0;
	case 0x7fffd: return m_wakeup;
	default:      return m_maincpu_mem->read_word_unaligned(offset * 2, mem_mask);
	}
}

void isbc_215b_device::mem_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	m_maincpu_mem->write_word_unaligned(offset * 2, data, mem_mask);
}

void isbc_215b_device::write(offs_t offset, uint8_t data)
{
	if (offset)
		return;
	LOGHOST("%s: wake-up <- %02X\n", machine().describe_context(), data);
	data &= 3;
	if (!data && m_reset == 2)
		m_dmac->reset();
	m_out_irq_func(0);
	m_dmac->ca_w(data == 1);
	m_dmac->ca_w(0);
	m_reset = data;
}

void isbc_215b_device::isbc_215b_mem(address_map &map)
{
	map(0x00000, 0xfffff).rw(FUNC(isbc_215b_device::mem_r), FUNC(isbc_215b_device::mem_w));
}

void isbc_215b_device::isbc_215b_io(address_map &map)
{
	map(0x0000, 0x1fff).mirror(0x2000).rom().region("i8089", 0);
	map(0x4000, 0x47ff).mirror(0x3800).ram();
	map(0x8000, 0x8039).mirror(0x3fc0).rw(FUNC(isbc_215b_device::io_r), FUNC(isbc_215b_device::io_w));
	map(0xc070, 0xc08f).rw("sbx1", FUNC(isbx_slot_device::mcs0_r), FUNC(isbx_slot_device::mcs0_w)).umask16(0x00ff);
	map(0xc0b0, 0xc0bf).rw("sbx1", FUNC(isbx_slot_device::mcs1_r), FUNC(isbx_slot_device::mcs1_w)).umask16(0x00ff);
	map(0xc0d0, 0xc0df).rw("sbx2", FUNC(isbx_slot_device::mcs0_r), FUNC(isbx_slot_device::mcs0_w)).umask16(0x00ff);
	map(0xc0e0, 0xc0ef).rw("sbx2", FUNC(isbx_slot_device::mcs1_r), FUNC(isbx_slot_device::mcs1_w)).umask16(0x00ff);
}


//**************************************************************************
//  Configuration
//**************************************************************************

static INPUT_PORTS_START( isbc_215b )
	// The vendor-select/sectoring jumpers (W1, W2, W13-W17, W22; HRM Table 2-6) are
	// sensed through these bits.  Which value means "Priam" is not known yet.
	PORT_START("JUMPERS")
	PORT_DIPNAME( 0x01, 0x00, "Vendor bit 0 (8008.5)" )
	PORT_DIPSETTING(    0x00, "0" )
	PORT_DIPSETTING(    0x01, "1" )
	PORT_DIPNAME( 0x04, 0x00, "Vendor bit 2 (8000.D)" )
	PORT_DIPSETTING(    0x00, "0" )
	PORT_DIPSETTING(    0x04, "1" )
	PORT_DIPNAME( 0x3a0, 0x320, "Vendor bits 1,3,4 (8030.1,3,4)" )
	PORT_DIPSETTING(    0x000, "00" )
	PORT_DIPSETTING(    0x020, "02" )
	PORT_DIPSETTING(    0x080, "08" )
	PORT_DIPSETTING(    0x0a0, "0A" )
	PORT_DIPSETTING(    0x100, "10" )
	PORT_DIPSETTING(    0x120, "12" )
	PORT_DIPSETTING(    0x180, "18" )
	PORT_DIPSETTING(    0x1a0, "1A" )
	PORT_DIPSETTING(    0x200, "20" )
	PORT_DIPSETTING(    0x220, "22" )
	PORT_DIPSETTING(    0x280, "28" )
	PORT_DIPSETTING(    0x2a0, "2A" )
	PORT_DIPSETTING(    0x300, "30" )
	PORT_DIPSETTING(    0x320, "32 (isbc_215g default)" )
	PORT_DIPSETTING(    0x380, "38" )
	PORT_DIPSETTING(    0x3a0, "3A" )
INPUT_PORTS_END

ioport_constructor isbc_215b_device::device_input_ports() const
{
	return INPUT_PORTS_NAME( isbc_215b );
}

void isbc_215b_device::device_add_mconfig(machine_config &config)
{
	I8089(config, m_dmac, XTAL(15'000'000) / 3);
	m_dmac->set_addrmap(AS_PROGRAM, &isbc_215b_device::isbc_215b_mem);
	m_dmac->set_addrmap(AS_IO, &isbc_215b_device::isbc_215b_io);
	m_dmac->set_data_width(16);

	for (auto &hdd : m_hdd)
		HARDDISK(config, hdd, 0);

	ISBX_SLOT(config, m_sbx1, 0, isbx_cards, nullptr);
	m_sbx1->mintr0().set(FUNC(isbc_215b_device::isbx_irq_00_w));
	m_sbx1->mintr1().set(FUNC(isbc_215b_device::isbx_irq_01_w));
	ISBX_SLOT(config, m_sbx2, 0, isbx_cards, nullptr);
	m_sbx2->mintr0().set(FUNC(isbc_215b_device::isbx_irq_10_w));
	m_sbx2->mintr1().set(FUNC(isbc_215b_device::isbx_irq_11_w));
}

ROM_START( isbc_215b )
	ROM_REGION16_LE( 0x2000, "i8089", 0 )
	ROM_LOAD16_BYTE( "144580-001.bin", 0x0000, 0x1000, CRC(f8b94d7e) SHA1(0338b708b1c7ca0ba06dd54ed87593394cc3f192) )   // U87 (2732)
	ROM_LOAD16_BYTE( "144581-001.bin", 0x0001, 0x1000, CRC(37b527c9) SHA1(4cd93aba1578a252953f8af1923dfc138174399d) )   // U88 (2732)
ROM_END

const tiny_rom_entry *isbc_215b_device::device_rom_region() const
{
	return ROM_NAME( isbc_215b );
}

void isbc_215b_device::device_start()
{
	m_maincpu_mem = &m_maincpu->space(AS_PROGRAM);
	for (int i = 0; i < 4; i++)
		m_drive[i].image = m_hdd[i].target();

	save_item(NAME(m_reset));
	save_item(NAME(m_ctrl));
	save_item(NAME(m_gates));
	save_item(NAME(m_dctl));
	save_item(NAME(m_usel));
	save_item(NAME(m_unit));
	save_item(NAME(m_head));
	save_item(NAME(m_idfound));
	save_item(NAME(m_idcompare));
	save_item(NAME(m_lba));
	save_item(NAME(m_secoffset));
	save_item(NAME(m_sector));
}

void isbc_215b_device::device_reset()
{
	m_reset = 0;
	for (auto &d : m_drive)
	{
		d.sequenced = false;
		d.status = 0;
		priam_update_status(d);
	}
	m_isbx_irq[0] = m_isbx_irq[1] = m_isbx_irq[2] = m_isbx_irq[3] = false;
}
