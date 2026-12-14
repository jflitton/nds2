// license:BSD-3-Clause
// copyright-holders:Carl, Jeff Flitton
#ifndef MAME_NRM_ISBC_215B_H
#define MAME_NRM_ISBC_215B_H

#pragma once

#include "bus/isbx/isbx.h"
#include "cpu/i8089/i8089.h"
#include "imagedev/harddriv.h"

#include <unordered_map>


// iSBC 215B Winchester controller with closed-loop firmware, driving a
// Priam 3450 over the 215's "general purpose data bus".
class isbc_215b_device : public device_t
{
public:
	template <typename T>
	isbc_215b_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock, uint16_t wakeup, T &&cpu_tag)
		: isbc_215b_device(mconfig, tag, owner, clock)
	{
		m_wakeup = wakeup;
		m_maincpu.set_tag(std::forward<T>(cpu_tag));
	}

	isbc_215b_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	auto irq_callback() { return m_out_irq_func.bind(); }

	void write(offs_t offset, uint8_t data);    // host wake-up port

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

private:
	// a Priam 3450 on the 215's control cable
	struct priam_drive
	{
		harddisk_image_device *image = nullptr;
		bool sequenced = false;     // spun up (Sequence Up received)
		uint16_t cyl = 0;           // current cylinder
		uint16_t target = 0;        // target address registers
		uint8_t status = 0;
		uint8_t reg_read = 0;       // value presented by the last RD strobe
		uint8_t cur_hi = 0, cur_lo = 0;
	};

	uint16_t io_r(offs_t offset);
	void io_w(offs_t offset, uint16_t data);
	uint16_t mem_r(offs_t offset, uint16_t mem_mask = ~0);
	void mem_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0);
	void isbc_215b_io(address_map &map) ATTR_COLD;
	void isbc_215b_mem(address_map &map) ATTR_COLD;

	void isbx_irq_00_w(int state) { m_isbx_irq[0] = state; }
	void isbx_irq_01_w(int state) { m_isbx_irq[1] = state; }
	void isbx_irq_10_w(int state) { m_isbx_irq[2] = state; }
	void isbx_irq_11_w(int state) { m_isbx_irq[3] = state; }

	priam_drive *selected() { return (m_unit < 4 && m_drive[m_unit].image && m_drive[m_unit].image->exists()) ? &m_drive[m_unit] : nullptr; }
	void priam_strobe(bool wr, unsigned reg);
	void priam_command(priam_drive &d, uint8_t cmd);
	void priam_update_status(priam_drive &d);

	void find_sector();
	uint16_t read_sector();
	bool write_sector(uint16_t data);

	void logport(bool wr, offs_t offset, uint16_t data);

	required_device<cpu_device> m_maincpu;
	required_device<i8089_device> m_dmac;
	required_device_array<harddisk_image_device, 4> m_hdd;
	required_device<isbx_slot_device> m_sbx1;
	required_device<isbx_slot_device> m_sbx2;
	required_ioport m_jumpers;

	devcb_write_line m_out_irq_func;

	priam_drive m_drive[4];
	address_space *m_maincpu_mem = nullptr;

	int m_reset = 0;
	uint16_t m_wakeup = 0;
	uint16_t m_ctrl = 0;        // drive control latch (8002)
	uint8_t m_gates = 0;        // gate latch (8000)
	uint16_t m_dctl = 0;        // last write to 8010
	uint16_t m_usel = 0;        // last write to 8018
	uint8_t m_unit = 0;
	uint32_t m_nodrive_logged[4] = { 0, 0, 0, 0 };   // log only, not saved
	uint8_t m_head = 0;
	uint8_t m_index = 10;
	bool m_idfound = false;
	uint8_t m_idcompare[4] = { 0, 0, 0, 0 };
	uint32_t m_lba = 0;
	uint16_t m_secoffset = 0;
	uint16_t m_sector[512];
	bool m_isbx_irq[4] = { false, false, false, false };

	// port log: count of each distinct (pc, direction, port, value)
	uint32_t m_log_count = 0;
	std::unordered_map<uint64_t, uint32_t> m_log_seen;
};

DECLARE_DEVICE_TYPE(ISBC_215B, isbc_215b_device)

#endif // MAME_NRM_ISBC_215B_H
