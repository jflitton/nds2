// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
/***************************************************************************

    Intel iSBC 215 Winchester controller at the command level: no 8089 and
    no firmware, only what the host sees.  It is the model for the
    solid-state 215 on the Multibus-FPGA card, and it answers the way the
    NRM's 215B does: as logged on the real machine (its power-up test) and
    from isbc_215b.cpp running the board's own firmware (the boot ROM and
    iNDX), both on 2026-12-02.

    Wake-up port (port x 16 is the Wake-Up Block, WUB):
      02  holds the board in reset; 00 lets it go and clears the interrupt;
      01  channel attention: the first after a reset initializes (reads the
          WUB's CCB pointer, clears the CCB's busy flag), each later one
          starts an operation.  Any write clears the interrupt.
    Blocks:
      WUB  +0 bus width (01), +2 CCB pointer (offset, segment)
      CCB  +0 channel 1 command (01), +1 busy (FF while an operation runs),
           +2 pointer to the CIB's CSA field (CIB+4), +8 channel 2's
           command, +9 its busy flag (FF from one completion to the next
           channel attention)
      CIB  +1 operation status, +3 status semaphore (FF when a status is
           posted; the host clears it, and the board waits for that before
           posting the next), +8 IOPB pointer
      IOPB +4 actual count (32 bits), +8 device code (0 Winchester), +A unit,
           +B function, +C modifier (bit 0: no interrupt), +E cylinder,
           +10 head, +11 sector, +12 buffer pointer, +16 requested count
    Status: bit 0 complete, bits 4-5 unit, bit 6 hard error, bit 7 summary
    error; every error here is hard: C1 | unit, as the firmware posts it.
    Error codes, statuses and the Transfer Status layout are checked against
    the 215B firmware (144580/144581, disassembled) and the 215
    manual (121593-002, Tables 3-1 and 3-2).  Units 1-3 have no drive.  An
    Initialize whose table has cylinders looks for the drive and fails a
    missing one as not ready (023C, 0297): the power-up test's first round,
    which then prints NOT INSTALLED.  A table of zeros passes any unit
    without looking: the power-up test's second round, and units 1-3 from
    the boot ROM and iNDX.

    What a good boot uses: Initialize, Read, Write and Diagnostic (the boot
    ROM and iNDX), plus Buffer I/O (the power-up test).  Every operation
    without modifier bit 0 interrupts when it completes (INT2 in the NRM).
    The other functions fail with a hard error and a log line, so a gap
    shows.  Sectors are numbered from 0; LBA = (cyl * heads + head) *
    sectors + sector over the disk image's geometry, as in isbc_215b.cpp,
    so both use the same CHD.  A transfer runs on across tracks and
    cylinders.  Durations follow the firmware model's.

***************************************************************************/

#include "emu.h"
#include "isbc215_cmd.h"

#define LOG_OPS     (1U << 1)

#define VERBOSE (LOG_GENERAL | LOG_OPS)
#include "logmacro.h"

#define LOGOPS(...) LOGMASKED(LOG_OPS, __VA_ARGS__)

DEFINE_DEVICE_TYPE(ISBC215_CMD, isbc215_cmd_device, "isbc215_cmd", "iSBC 215 Winchester Disk Controller (command level)")

namespace {

enum : uint8_t
{
	F_INITIALIZE = 0x00, F_STATUS = 0x01, F_FORMAT = 0x02, F_READ_ID = 0x03, F_READ = 0x04, F_READ_TO_BUFFER = 0x05,
	F_WRITE = 0x06, F_WRITE_FROM_BUFFER = 0x07, F_SEEK = 0x08, F_BUFFER_IO = 0x0e, F_DIAGNOSTIC = 0x0f
};

const char *const FUNCS[16] = { "Initialize", "Transfer Status", "Format", "Read Sector ID", "Read", "Read to Buffer",
		"Write", "Write from Buffer", "Seek", "09?", "0A?", "0B?", "0C?", "0D?", "Buffer I/O", "Diagnostic" };

constexpr uint8_t ST_COMPLETE = 0x01;
constexpr uint8_t ST_HARD = 0xc0;      // summary (80) and hard (40) error, as the firmware posts it (00E4)
constexpr uint8_t ST_NOT_READY = ST_HARD | ST_COMPLETE;

// Hard error bits for Transfer Status (manual Table 3-2): B invalid command
// (the firmware's 00B9), C sector not found, D invalid address, E selected
// unit not ready.  A unit byte with bits outside 13h gets D and E (0059).
constexpr uint16_t HE_INVALID = 0x0800;
constexpr uint16_t HE_IMAGE = 0x1000;
constexpr uint16_t HE_ADDRESS = 0x2000;
constexpr uint16_t HE_NOT_READY = 0x4000;
constexpr uint16_t HE_UNIT = 0x6000;

// The actual count the firmware writes for Initialize: always CFCE7B45 for
// unit 0, 8 for the others, with or without a drive.  Why is not known.
constexpr uint32_t INIT_COUNT_UNIT0 = 0xcfce7b45;
constexpr uint32_t INIT_COUNT = 8;

constexpr offs_t RAM_SIZE = 0x800;

// from a channel attention to the board reading the CCB
const attotime ATTENTION = attotime::from_usec(5);

} // anonymous namespace


isbc215_cmd_device::isbc215_cmd_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	device_t(mconfig, ISBC215_CMD, tag, owner, clock),
	m_bus(*this, finder_base::DUMMY_TAG, -1),
	m_hdd(*this, "drive%u", 0U),
	m_irq(*this)
{
}

void isbc215_cmd_device::device_add_mconfig(machine_config &config)
{
	for (auto &hdd : m_hdd)
		HARDDISK(config, hdd, 0);
}

void isbc215_cmd_device::device_start()
{
	m_attn_timer = timer_alloc(FUNC(isbc215_cmd_device::attention), this);
	m_done_timer = timer_alloc(FUNC(isbc215_cmd_device::complete), this);
	m_ram = std::make_unique<uint8_t[]>(RAM_SIZE);

	save_item(NAME(m_state));
	save_item(NAME(m_pending));
	save_item(NAME(m_ch2));
	save_item(NAME(m_performed));
	save_item(NAME(m_waited));
	save_item(NAME(m_ccb));
	save_item(NAME(m_cib));
	save_item(NAME(m_iopb));
	save_item(NAME(m_device));
	save_item(NAME(m_unit));
	save_item(NAME(m_func));
	save_item(NAME(m_mod));
	save_item(NAME(m_cyl));
	save_item(NAME(m_head));
	save_item(NAME(m_sector));
	save_item(NAME(m_buf));
	save_item(NAME(m_count));
	save_item(NAME(m_started));
	save_item(NAME(m_status));
	save_item(NAME(m_actual));
	save_item(NAME(m_hard));
	save_item(NAME(m_err_cyl));
	save_item(NAME(m_err_head));
	save_item(NAME(m_err_sector));
	save_pointer(NAME(m_ram), RAM_SIZE);
}

void isbc215_cmd_device::device_reset()
{
	m_attn_timer->enable(false);
	m_done_timer->enable(false);
	m_state = NEED_INIT;
	m_pending = m_ch2 = false;
	m_hard = 0;
	for (auto &t : m_table)
		t = drive_table();
	m_irq(0);
}

harddisk_image_device *isbc215_cmd_device::drive(unsigned unit) const
{
	return m_hdd[unit & 3]->exists() ? m_hdd[unit & 3].target() : nullptr;
}


//**************************************************************************
//  The wake-up port and the control blocks
//**************************************************************************

void isbc215_cmd_device::write(uint8_t data)
{
	m_irq(0);
	switch (data & 3)
	{
	case 2:
		m_state = HELD;
		m_pending = m_ch2 = false;
		m_attn_timer->enable(false);
		m_done_timer->enable(false);
		break;
	case 0:
		if (m_state == HELD)
			m_state = NEED_INIT;
		break;
	case 1:
		if (m_state == HELD)
			LOG("channel attention while held in reset: ignored\n");
		else if (m_state == BUSY || m_attn_timer->enabled())
		{
			LOG("channel attention while busy: queued\n");
			m_pending = true;
		}
		else
			m_attn_timer->adjust(ATTENTION);
		break;
	default:
		LOG("wake-up port <- %02X: ignored\n", data);
		break;
	}
}

TIMER_CALLBACK_MEMBER(isbc215_cmd_device::attention)
{
	if (m_state == NEED_INIT)
	{
		// what the 8089 does at its first channel attention
		offs_t const wub = offs_t(m_wakeup) << 4;
		rb(wub);
		m_ccb = rp(wub + 2);
		rb(m_ccb);
		wb(m_ccb + 1, 0x00);
		m_ch2 = false;
		m_state = IDLE;
		LOG("initialized: WUB %05X, CCB %05X\n", wub, m_ccb);
		return;
	}
	start_operation();
}

void isbc215_cmd_device::start_operation()
{
	offs_t const wub = offs_t(m_wakeup) << 4;
	m_ccb = rp(wub + 2);     // the firmware reads the WUB again for every operation
	uint8_t const ccw = rb(m_ccb);
	wb(m_ccb + 1, 0xff);
	if (m_ch2)
	{
		wb(m_ccb + 9, 0x00);
		m_ch2 = false;
	}
	if (ccw != 0x01)
		LOG("CCB %05X channel 1 command %02X, expected 01\n", m_ccb, ccw);
	m_cib = rp(m_ccb + 2) - 4;
	m_iopb = rp(m_cib + 8);

	m_device = rw(m_iopb + 0x08);
	m_unit = rb(m_iopb + 0x0a);
	m_func = rb(m_iopb + 0x0b);
	m_mod = rw(m_iopb + 0x0c);
	m_cyl = rw(m_iopb + 0x0e);
	m_head = rb(m_iopb + 0x10);
	m_sector = rb(m_iopb + 0x11);
	m_buf = rp(m_iopb + 0x12);
	m_count = rd(m_iopb + 0x16);

	m_state = BUSY;
	m_performed = m_waited = false;
	m_started = machine().time();
	m_done_timer->adjust(duration());
}

// From the channel attention to the status, as the firmware takes (with a
// drive, in isbc_215b.cpp).  This matters: iNDX polls briefly for the status
// of an Initialize, and if it hasn't come within somewhere between 50 and
// 210 us it waits 1.74 s instead.
attotime isbc215_cmd_device::duration() const
{
	uint32_t const sectors = std::max<uint32_t>((m_count + 511) / 512, 1);
	if (m_device != 0 || (m_unit & 0xec))
		return attotime::from_usec(45);
	switch (m_func)
	{
	case F_INITIALIZE:
		if (m_unit)
			return attotime::from_usec(45);
		return drive(0) ? attotime::from_msec(20) : attotime::from_msec(5750);   // with no drive the firmware gives up after 5.75 s
	case F_READ:
		return attotime::from_usec(70 + 652 * sectors);
	case F_WRITE:
		return attotime::from_usec(530 * sectors);
	case F_BUFFER_IO:
		return attotime::from_usec(100 + m_count * 17 / 10);   // the real board: 2.7 ms for 1,536 bytes
	case F_FORMAT:
		return attotime::from_msec(17);                          // a revolution of the Priam
	default:
		return attotime::from_usec(45);
	}
}

TIMER_CALLBACK_MEMBER(isbc215_cmd_device::complete)
{
	if (!m_performed)
	{
		perform();
		ww(m_iopb + 4, m_actual);
		ww(m_iopb + 6, m_actual >> 16);
		m_performed = true;
	}

	// the host must have taken the last status
	if (rb(m_cib + 3))
	{
		if (!m_waited)
			LOG("waiting for the host to clear the status semaphore at %05X\n", m_cib + 3);
		m_waited = true;
		m_done_timer->adjust(attotime::from_usec(100));
		return;
	}

	wb(m_cib + 1, m_status);
	wb(m_cib + 3, 0xff);
	wb(m_ccb + 1, 0x00);
	rb(m_ccb + 8);
	wb(m_ccb + 9, 0xff);
	m_ch2 = true;
	m_state = IDLE;
	bool const irq = !BIT(m_mod, 0);

	LOGOPS("%.6f device %u unit %u %-15s mod %04X C%u H%u S%u buf %05X count %u -> status %02X actual %u in %.1f ms%s\n",
			machine().time().as_double(), m_device, m_unit, FUNCS[m_func & 15], m_mod, m_cyl, m_head, m_sector, m_buf,
			m_count, m_status, m_actual, (machine().time() - m_started).as_double() * 1e3, irq ? ", interrupt" : "");

	if (irq)
		m_irq(1);
	if (m_pending)
	{
		m_pending = false;
		m_attn_timer->adjust(ATTENTION);
	}
}


//**************************************************************************
//  The functions
//**************************************************************************

void isbc215_cmd_device::fail(uint8_t status, uint16_t hard, const char *why)
{
	m_status = status | (m_unit & 3) << 4;
	m_hard = hard;
	m_err_cyl = m_cyl;
	m_err_head = m_head;
	m_err_sector = m_sector;
	LOG("unit %u %s: %s\n", m_unit, FUNCS[m_func & 15], why);
}

void isbc215_cmd_device::perform()
{
	m_actual = 0;
	m_status = ST_COMPLETE | (m_unit & 3) << 4;
	if (m_device != 0)
		return fail(ST_HARD | ST_COMPLETE, HE_INVALID, "not a Winchester (device code)");
	if (m_unit & 0xec)   // as the firmware checks the unit byte (0059)
		return fail(ST_HARD | ST_COMPLETE, HE_UNIT, "no such unit");

	switch (m_func)
	{
	case F_INITIALIZE:  initialize(); break;
	case F_STATUS:      transfer_status(); break;
	case F_READ:
	case F_WRITE:       transfer(); break;
	case F_BUFFER_IO:   buffer_io(); break;
	case F_FORMAT:      format(); break;
	case F_DIAGNOSTIC:  break;
	default:
		fail(ST_HARD | ST_COMPLETE, HE_INVALID, "function not implemented");
		break;
	}
	if (!(m_status & ST_HARD))
		m_hard = 0;
}

// The drive table: cylinders (16 bits), fixed heads, removable heads, sectors
// per track, bytes per sector (16 bits), alternate cylinders.  The firmware
// reads its 8 bytes whatever the requested count.
void isbc215_cmd_device::initialize()
{
	drive_table &t = m_table[m_unit];
	t.cyls = rw(m_buf);
	t.heads = rb(m_buf + 2) + rb(m_buf + 3);
	t.sectors = rb(m_buf + 4);
	t.bps = rw(m_buf + 5);
	t.alternates = rb(m_buf + 7);
	m_actual = m_unit ? INIT_COUNT : INIT_COUNT_UNIT0;

	harddisk_image_device *const hd = drive(m_unit);
	// The firmware looks for the drive only when the table has cylinders (0297): a table of zeros, as the boot ROM
	// and iNDX send units 1-3, passes any unit.  Its check fails a missing drive as not ready (02AF), and the
	// actual count is written anyway.
	if (!hd)
	{
		if (t.cyls)
			fail(ST_NOT_READY, HE_NOT_READY, "no drive");
		return;
	}
	auto const &g = hd->get_info();
	if (t.cyls && (t.cyls != g.cylinders || t.heads != g.heads || t.sectors != g.sectors || t.bps != g.sectorbytes))
		LOG("unit %u drive table %u/%u/%u/%u differs from the image's %u/%u/%u/%u; the image's is used\n", m_unit,
				t.cyls, t.heads, t.sectors, t.bps, g.cylinders, g.heads, g.sectors, g.sectorbytes);
}

// Format Track (03FD): the buffer's 6 bytes are the track type, a 4-byte user pattern and the interleave.  The
// firmware fills its sector buffer with the pattern repeated (0474) and writes every sector of the track.  An image
// has only the data fields, so each sector of the track gets the pattern; alternate and defective tracks (types 40h
// and 80h) aren't redirected.  iNDX's FORMAT then reads every track back and checks the pattern.
void isbc215_cmd_device::format()
{
	harddisk_image_device *const hd = drive(m_unit);
	if (!hd)
		return fail(ST_NOT_READY, HE_NOT_READY, "no drive");
	auto const &g = hd->get_info();
	if (m_cyl >= g.cylinders || m_head >= g.heads)
		return fail(ST_HARD | ST_COMPLETE, HE_ADDRESS, "cylinder or head out of range");

	uint8_t pattern[4];
	for (unsigned i = 0; i < 4; i++)
		pattern[i] = rb(m_buf + 1 + i);
	m_sector_buf.resize(g.sectorbytes);
	for (uint32_t i = 0; i < g.sectorbytes; i++)
		m_sector_buf[i] = pattern[i & 3];
	uint32_t const lba = (m_cyl * g.heads + m_head) * g.sectors;
	for (uint32_t s = 0; s < g.sectors; s++)
		if (!hd->write(lba + s, m_sector_buf.data()))
			return fail(ST_HARD | ST_COMPLETE, HE_IMAGE, "image write failed");
}

void isbc215_cmd_device::transfer()
{
	harddisk_image_device *const hd = drive(m_unit);
	if (!hd)
		return fail(ST_NOT_READY, HE_NOT_READY, "no drive");
	auto const &g = hd->get_info();
	if (m_cyl >= g.cylinders || m_head >= g.heads || m_sector >= g.sectors)
		return fail(ST_HARD | ST_COMPLETE, HE_ADDRESS, "cylinder, head or sector out of range");

	bool const rd = m_func == F_READ;
	uint32_t const bps = g.sectorbytes;
	uint32_t const total = g.cylinders * g.heads * g.sectors;
	uint32_t lba = (m_cyl * g.heads + m_head) * g.sectors + m_sector;
	m_sector_buf.resize(bps);
	offs_t a = m_buf;
	for (uint32_t left = m_count; left; lba++)
	{
		if (lba >= total)
			return fail(ST_HARD | ST_COMPLETE, HE_ADDRESS, "ran off the end of the disk");
		uint32_t const n = std::min(left, bps);
		if (rd)
		{
			if (!hd->read(lba, m_sector_buf.data()))
				return fail(ST_HARD | ST_COMPLETE, HE_IMAGE, "image read failed");
			for (uint32_t i = 0; i < n; i++)
				wb(a++, m_sector_buf[i]);
		}
		else
		{
			std::fill(m_sector_buf.begin(), m_sector_buf.end(), 0);   // a short last sector is padded with zeros
			for (uint32_t i = 0; i < n; i++)
				m_sector_buf[i] = rb(a++);
			if (!hd->write(lba, m_sector_buf.data()))
				return fail(ST_HARD | ST_COMPLETE, HE_IMAGE, "image write failed");
		}
		left -= n;
		m_actual += n;
	}
}

// The power-up test fills the board's buffer and reads it back: the
// cylinder field is the board address (4000), the head byte the direction
// (FF into the board, 00 out to the host).
void isbc215_cmd_device::buffer_io()
{
	offs_t const local = m_cyl;
	bool const in = m_head != 0;
	if ((local & 0xc000) != 0x4000)
		return fail(ST_HARD | ST_COMPLETE, HE_ADDRESS, "board address outside its RAM");
	for (uint32_t i = 0; i < m_count; i++)
	{
		offs_t const r = (local + i) & (RAM_SIZE - 1);
		if (in)
			m_ram[r] = rb(m_buf + i);
		else
			wb(m_buf + i, m_ram[r]);
	}
	m_actual = m_count;
}

// 12 bytes about the last error.  The layout here (hard error word, soft
// error byte, then the operation's cylinder, head and sector twice) is a
// guess; nothing in a good boot asks for it.
void isbc215_cmd_device::transfer_status()
{
	// manual Table 3-1: hard error word, soft error byte, desired cylinder, head and sector, actual ones, retries
	uint8_t const b[12] = { uint8_t(m_hard), uint8_t(m_hard >> 8), 0, uint8_t(m_err_cyl), uint8_t(m_err_cyl >> 8),
			m_err_head, m_err_sector, uint8_t(m_err_cyl), uint8_t(m_err_cyl >> 8), m_err_head, m_err_sector, 0 };
	for (unsigned i = 0; i < 12; i++)
		wb(m_buf + i, b[i]);
	m_actual = 12;
}
