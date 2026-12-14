// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
#ifndef MAME_NRM_ISBC215_CMD_H
#define MAME_NRM_ISBC215_CMD_H

#pragma once

#include "imagedev/harddriv.h"


// iSBC 215 Winchester controller at the command level: no 8089 and no
// firmware, only what the host sees of the board (isbc215_cmd.cpp).
class isbc215_cmd_device : public device_t
{
public:
	template <typename T>
	isbc215_cmd_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock, uint16_t wakeup,
			T &&bus_tag, int bus_space)
		: isbc215_cmd_device(mconfig, tag, owner, clock)
	{
		m_wakeup = wakeup;
		m_bus.set_tag(std::forward<T>(bus_tag), bus_space);
	}

	isbc215_cmd_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	auto irq_callback() { return m_irq.bind(); }

	void write(uint8_t data);    // the wake-up port

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;

private:
	enum : uint8_t { HELD, NEED_INIT, IDLE, BUSY };

	struct drive_table
	{
		uint16_t cyls = 0;
		uint8_t heads = 0, sectors = 0;
		uint16_t bps = 0;
		uint8_t alternates = 0;
	};

	TIMER_CALLBACK_MEMBER(attention);
	TIMER_CALLBACK_MEMBER(complete);

	uint8_t rb(offs_t a) { return m_bus->read_byte(a & 0xfffff); }
	uint16_t rw(offs_t a) { return rb(a) | (rb(a + 1) << 8); }
	uint32_t rd(offs_t a) { return rw(a) | (uint32_t(rw(a + 2)) << 16); }
	offs_t rp(offs_t a) { return ((offs_t(rw(a + 2)) << 4) + rw(a)) & 0xfffff; }    // segment:offset
	void wb(offs_t a, uint8_t d) { m_bus->write_byte(a & 0xfffff, d); }
	void ww(offs_t a, uint16_t d) { wb(a, d); wb(a + 1, d >> 8); }

	harddisk_image_device *drive(unsigned unit) const;
	void start_operation();
	attotime duration() const;
	void perform();
	void initialize();
	void transfer();
	void format();
	void buffer_io();
	void transfer_status();
	void fail(uint8_t status, uint16_t hard, const char *why);

	required_address_space m_bus;
	required_device_array<harddisk_image_device, 4> m_hdd;
	devcb_write_line m_irq;
	emu_timer *m_attn_timer = nullptr;
	emu_timer *m_done_timer = nullptr;

	uint16_t m_wakeup = 0x2063;
	uint8_t m_state = NEED_INIT;
	bool m_pending = false;     // a channel attention came while an operation ran
	bool m_ch2 = false;         // channel 2's busy flag was set at the last completion
	bool m_performed = false;   // this operation's work is done; waiting to post its status
	bool m_waited = false;      // logged that the host hasn't cleared the status semaphore
	offs_t m_ccb = 0, m_cib = 0, m_iopb = 0;

	// the operation, from the IOPB
	uint16_t m_device = 0;
	uint8_t m_unit = 0, m_func = 0;
	uint16_t m_mod = 0, m_cyl = 0;
	uint8_t m_head = 0, m_sector = 0;
	offs_t m_buf = 0;
	uint32_t m_count = 0;
	attotime m_started;

	// its result
	uint8_t m_status = 0;
	uint32_t m_actual = 0;
	uint16_t m_hard = 0;        // hard error bits, for Transfer Status
	uint16_t m_err_cyl = 0;     // the failed operation's address, for Transfer Status
	uint8_t m_err_head = 0, m_err_sector = 0;

	drive_table m_table[4];
	std::unique_ptr<uint8_t[]> m_ram;       // the board's 2 KB buffer RAM, 4000-47FF of its own space
	std::vector<uint8_t> m_sector_buf;
};

DECLARE_DEVICE_TYPE(ISBC215_CMD, isbc215_cmd_device)

#endif // MAME_NRM_ISBC215_CMD_H
