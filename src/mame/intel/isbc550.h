// license:BSD-3-Clause
// copyright-holders:Jeff Flitton
#ifndef MAME_NRM_ISBC550_H
#define MAME_NRM_ISBC550_H

#pragma once

#include "cpu/i86/i86.h"
#include "machine/am9517a.h"
#include "machine/i8255.h"
#include "machine/pic8259.h"
#include "machine/pit8253.h"

#include <cstdio>
#include <deque>
#include <utility>
#include <vector>


// Intel iSBC 550 Ethernet Communications Controller: the processor board
// (8088 running the DLL firmware) and the SerDes board.
//
// The cable is a UDP socket when NRM_ETH_UDP is set ("PORT" or "HOST:PORT"):
// each datagram is one Ethernet frame, destination address through data, no
// FCS.  NRM_ETH_PEER joins another board's cable ("[HOST:]PORT").
// NRM_ETH_PCAP names a capture file for everything on that wire.
class isbc550_device : public device_t
{
public:
	isbc550_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock = 0);

	// the Multibus, for addresses and ports that aren't on the board
	auto mb_mem_r() { return m_mb_mem_r.bind(); }
	auto mb_mem_w() { return m_mb_mem_w.bind(); }
	auto mb_io_r() { return m_mb_io_r.bind(); }
	auto mb_io_w() { return m_mb_io_w.bind(); }
	auto mb_int() { return m_mb_int.bind(); }   // system interrupt (level chosen by switch S1)

	void set_board_id(uint8_t id) { m_board_id = id & 7; }   // command-block jumpers (PC4-PC6)
	void set_station_address(const uint8_t (&addr)[6]) { std::copy_n(addr, 6, m_station); }

	void wakeup_w(uint8_t data);   // host write to the controller wakeup port
	uint32_t command_block() const;   // Multibus address of the host's command block

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_stop() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;

private:
	void cpu_mem(address_map &map) ATTR_COLD;
	void cpu_io(address_map &map) ATTR_COLD;

	uint8_t low_r(offs_t offset);
	void low_w(offs_t offset, uint8_t data);
	uint8_t io_r(offs_t offset);
	void io_w(offs_t offset, uint8_t data);
	uint8_t local_io_r(uint8_t port);
	void local_io_w(uint8_t port, uint8_t data);

	// IR0-IR4 are latched until the 8259A acknowledges them (INTA or poll)
	void irq_set(int level);
	void irq_ack(int level);
	void irq_line(int level, int state);
	IRQ_CALLBACK_MEMBER(inta_cb);
	uint8_t pic_r(offs_t offset);
	void pic_w(offs_t offset, uint8_t data);

	// SerDes board
	uint8_t status_r();             // 8255 port A
	void control_w(uint8_t data);   // 8255 port B
	void dreq(int ch, int state);
	void start_receive(std::vector<uint8_t> &&data, bool address);
	TIMER_CALLBACK_MEMBER(rx_complete);
	void start_transmit();
	TIMER_CALLBACK_MEMBER(tx_complete);
	void serdes_reset();
	uint8_t dma_rx_r(int ch);
	void dma_eop_w(int state);

	// the cable: a UDP socket standing in for the transceiver
	void net_open();
	TIMER_CALLBACK_MEMBER(net_poll);
	void net_deliver();
	void net_send(const std::vector<uint8_t> &frame);
	void send_to(const std::pair<uint32_t, uint16_t> &peer, const uint8_t *data, size_t len);
	void pcap_write(const uint8_t *data, size_t len);

	required_device<i8088_cpu_device> m_cpu;
	required_device<pic8259_device> m_pic;
	required_device<pit8253_device> m_pit;
	required_device<i8255_device> m_ppi;
	required_device<am9517a_device> m_dma;
	required_region_ptr<uint8_t> m_rom;

	devcb_read8 m_mb_mem_r;
	devcb_write8 m_mb_mem_w;
	devcb_read8 m_mb_io_r;
	devcb_write8 m_mb_io_w;
	devcb_write_line m_mb_int;

	emu_timer *m_rx_timer = nullptr;
	emu_timer *m_tx_timer = nullptr;

	uint8_t m_dram[0x4000];   // F0000-F3FFF; its first 2K also at 00000 when SYS/LOC = 0
	uint8_t m_sram[0x2000];   // F8000-F9FFF, and the whole of the DMA bus
	uint8_t m_board_id = 2;
	uint8_t m_station[6] = { 0x00, 0xaa, 0x00, 0x01, 0x91, 0x30 };

	bool m_sysloc = false;    // ports A0/B0: low 2K = system memory / local DRAM
	bool m_sysio = false;     // memory write to F4000-F5FFF / F6000-F7FFF: I/O cycles to the Multibus / onboard
	bool m_mbint = false;     // ports 80/90
	uint8_t m_irq_latch = 0;
	bool m_poll = false;

	uint8_t m_portb = 0xff;
	uint8_t m_portc = 0xff;
	bool m_txsrt = false;
	bool m_rxav[3] = { false, false, false };
	uint8_t m_chan = 0;       // channel counter: next receive uses DMA channel m_chan + 1
	bool m_lenerr = false;
	bool m_crcerr = false;
	bool m_txto = false;
	bool m_clsn = false;
	int m_rx_ch = -1;         // DMA channel of the receive in progress
	bool m_rx_address = false;
	std::vector<uint8_t> m_rxq;
	size_t m_rxpos = 0;
	bool m_tx_active = false;
	std::vector<uint8_t> m_txbuf;

	int m_net_fd = -1;
	emu_timer *m_net_timer = nullptr;
	std::vector<std::pair<uint32_t, uint16_t>> m_peers;   // IPv4 address and port, network order
	std::pair<uint32_t, uint16_t> m_static_peer{ 0, 0 };   // NRM_ETH_PEER
	uint32_t m_net_ticks = 0;
	std::deque<std::vector<uint8_t>> m_netq;               // frames off the cable, waiting for the SerDes
	FILE *m_pcap = nullptr;
};

DECLARE_DEVICE_TYPE(ISBC550, isbc550_device)

#endif // MAME_NRM_ISBC550_H
